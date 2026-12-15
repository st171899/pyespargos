"""Pulse-matched range profiles and timestamped slow-time Doppler processing.

All acquired chunks are used within the bounded observation history. Range
matching runs once per pulse; velocity uses only pulse-to-pulse complex phase.
Capture gaps stay on the source time grid. Firmware averaging losses remain.
"""

from collections import OrderedDict
from dataclasses import dataclass
from functools import lru_cache
import numpy as np
import time

from doppler import C
from radar_batch import THREE_OF_EIGHT, coverage_fingerprint, source_group


@dataclass
class RadarResult:
    velocities: np.ndarray
    power: np.ndarray  # velocity x requested delay, beamformed voltage squared
    aperture_s: float
    coherent_s: float
    samples: int
    groups: int
    period_samples: int
    minimum_response: float
    partial_accumulations: int
    pulses: int = 0
    averaging_aligned: bool = True


def accumulation_response(frequency_hz, count, step_seconds):
    """Complex response of an M-term normalized boxcar, stable at comb peaks."""
    cycles = np.remainder(np.asarray(frequency_hz) * step_seconds + 0.5, 1.0) - 0.5
    return np.exp(1j * np.pi * (count - 1) * cycles) * np.sinc(count * cycles) / np.sinc(cycles)


def _pattern(skip):
    return (8, (0, 2, 5)) if skip == THREE_OF_EIGHT else (skip, range(skip - 1))


@lru_cache(maxsize=128)
def accumulation_center(count, step, skip):
    if not skip:
        return (count - 1) * step / 2
    period, offsets = _pattern(skip)
    groups, tail = divmod(count, len(offsets))
    total = groups * sum(offsets) + len(offsets) * period * groups * (groups - 1) // 2
    return (total + tail * groups * period + sum(offsets[:tail])) * step / count


def _accumulation_response(frequencies, count, step_seconds, skip):
    if not skip:
        return accumulation_response(frequencies, count, step_seconds)
    period, offsets = _pattern(skip)
    groups, tail = divmod(count, len(offsets))
    phase = 2j * np.pi * frequencies * step_seconds
    response = np.zeros_like(frequencies, dtype=np.complex128)
    if groups:
        response += groups * accumulation_response(frequencies, groups, period * step_seconds) * sum(np.exp(phase * k) for k in offsets)
    for k in offsets[:tail]:
        response += np.exp(phase * (groups * period + k))
    return response / count


def minimal_replay(reference):
    """Find an exactly repeating divisor of the submitted RX-grid replay."""
    reference = np.asarray(reference, np.complex64).reshape(-1)
    if not reference.size or not np.isfinite(reference).all() or not np.any(abs(reference) > 0):
        raise ValueError("Doppler processing needs a nonzero finite transmit reference")
    for period in range(1, reference.size + 1):
        if reference.size % period == 0 and np.allclose(reference, np.resize(reference[:period], reference.size), rtol=1e-5, atol=1e-7):
            return reference[:period].copy()
    return reference.copy()


@lru_cache(maxsize=128)
def accumulation_layout(source_start, source_end, vector, nominal, lane, coverage_hash):
    """Recover a regular source grid using the firmware coverage fingerprint.

    Some firmware accumulates a decimated source stream: nominal is then
    smaller than window/vector even for a complete window. Verify candidate
    source sequences with the wire FNV-1a word hash before assigning timestamps.
    Unknown/missing coverage must never be presented as consecutive samples.
    Returns (first offset in chunks, repetition step in chunks), or None.
    """
    span = (int(source_end) - int(source_start)) & 0xFFFFFFFF
    vector, nominal, lane = int(vector), int(nominal), int(lane)
    if span <= 0 or nominal <= 0 or not 0 <= lane < vector:
        return None
    if nominal * vector == span:
        return lane, vector  # Full coverage has no missing source positions.
    steps = {vector * stride for stride in range(1, 129) if (span // vector + stride - 1) // stride == nominal}
    steps.add(vector)
    if span % nominal == 0:
        steps.add(span // nominal)
    for step in sorted(steps):
        # Current firmware fingerprints vector starts, so every section
        # shares the hash although its samples start lane chunks later.
        # Also accept verified section-specific fingerprints from older data.
        candidates = [(0, lane), (lane, lane)]
        if step % vector == 0:
            offset = lane * (step // vector)
            candidates.append((offset, offset))
        for hash_offset, source_offset in dict.fromkeys(candidates):
            if source_offset + (nominal - 1) * step >= span:
                continue
            fingerprint = 2166136261
            for q in range(nominal):
                index = (int(source_start) + hash_offset + q * step) & 0xFFFFFFFF
                fingerprint = ((fingerprint ^ index) * 16777619) & 0xFFFFFFFF
            if fingerprint == int(coverage_hash):
                return source_offset, step
    return None


def unbatched_accumulation_skip(start, end, vector, count, fingerprint, rate):
    """Recognize nonuniform single-lane schedules only on an exact wire hash."""
    span = (int(end) - int(start)) & 0xFFFFFFFF
    if vector == 1 and count > 0:
        skip = THREE_OF_EIGHT if rate == 40e6 else 4 if rate == 20e6 and span >= 256 else 0
        if skip and source_group(count, skip) >= span and coverage_fingerprint(int(start), span, count, 1, skip) == fingerprint:
            return skip
    return 0


@lru_cache(maxsize=32)
def _slow_time_transform(size, bins, step, dt, first_frequency):
    from scipy.signal import CZT

    return CZT(size, m=bins, w=np.exp(-2j * np.pi * step * dt), a=np.exp(2j * np.pi * first_frequency * dt))


def slow_time_spectrum(profiles, times, frequencies, sample_rate, period, cancelled=None):
    """Timestamped pulse-phase transform, using short regular burst lattices.

    A CZT evaluates the requested uniform frequency grid without allocating
    the huge zero-filled pulse lattice across inter-burst gaps. Missing slots
    in each small burst-phase lattice have zero weight, not synthetic data.
    Irregular schedules/nonuniform frequency grids use an exact tiled DFT.
    """
    profiles = np.asarray(profiles, np.complex64)
    frequencies = np.asarray(frequencies, np.float64)
    times = np.asarray(times, np.float64)
    result = np.zeros((len(frequencies), *profiles.shape[1:]), np.complex128)
    if not len(frequencies):
        return result
    ticks = np.rint(times * sample_rate * 2).astype(np.int64)
    unique = np.unique(ticks)
    lattice = None
    uniform = len(frequencies) > 1 and np.allclose(np.diff(frequencies), frequencies[1] - frequencies[0], rtol=1e-8, atol=1e-10)
    exact_ticks = np.allclose(times * sample_rate * 2, ticks, rtol=0, atol=1e-4)
    if len(unique) >= 8 and len(frequencies) >= 16 and uniform and exact_ticks:
        gaps = np.diff(unique)
        starts = unique[np.r_[True, gaps > 3 * period]]
        cadence = int(np.gcd.reduce(np.diff(starts if len(starts) > 1 else unique)))
        if cadence > 0:
            phases = np.unique(ticks % cadence)
            if len(phases) <= 32:
                candidates = []
                for phase in phases:
                    ids = np.flatnonzero(ticks % cadence == phase)
                    first = ticks[ids].min()
                    slots = (ticks[ids] - first) // cadence
                    candidates.append((ids, slots, int(slots.max()) + 1, first / (2 * sample_rate)))
                if max(c[2] for c in candidates) <= 4096 and sum(c[2] for c in candidates) <= 4 * len(times):
                    lattice = candidates, cadence / (2 * sample_rate)
    if lattice is not None:
        groups, dt = lattice
        step = frequencies[1] - frequencies[0]
        transforms = {}
        for ids, slots, size, first in groups:
            if size not in transforms:
                transforms[size] = _slow_time_transform(size, len(frequencies), float(step), float(dt), float(frequencies[0]))
            transform = transforms[size]
            rotation = np.exp(-2j * np.pi * frequencies * first)
            for begin in range(0, profiles.shape[-1], 64):
                if cancelled is not None and cancelled():
                    return None
                time.sleep(0)
                end = min(begin + 64, profiles.shape[-1])
                grid = np.zeros((size, profiles.shape[1], end - begin), np.complex64)
                if len(np.unique(slots)) == len(slots):
                    grid[slots] = profiles[ids, :, begin:end]
                else:
                    np.add.at(grid, slots, profiles[ids, :, begin:end])
                result[:, :, begin:end] += transform(grid, axis=0) * rotation[:, None, None]
        return result
    for begin in range(0, len(frequencies), 16):
        if cancelled is not None and cancelled():
            return None
        time.sleep(0)
        phase = np.exp(-2j * np.pi * frequencies[begin : begin + 16, None] * times[None]).astype(np.complex64)
        result[begin : begin + 16] = np.einsum("vp,pad->vad", phase, profiles, optimize=False)
    return result


class SampleRadar:
    """Bounded raw/averaged chunk history with exact source sample positions."""

    def __init__(self, size=64, offload=False):
        self.size = int(size)
        self._worker = None
        if offload:
            from radar_worker import RadarMapWorker

            self._worker = RadarMapWorker()
        self.records = OrderedDict()
        self.channels = 8

    def close(self):
        if self._worker is not None:
            self._worker.close()

    def clear(self):
        self.records.clear()
        self.channels = 8

    def append(self, index, traces, *, count=1, step=0, capture=None, partial=False, skip=0):
        if self.records and index < next(iter(self.records)) and len(self.records) >= self.size:
            return False
        channels = max([self.channels] + [int(a) + 1 for a in traces])
        if channels != self.channels:
            for key, record in list(self.records.items()):
                data, valid, *meta = record
                pad = ((0, channels - self.channels), (0, 0))
                self.records[key] = (np.pad(data, pad), np.pad(valid, pad), *meta)
            self.channels = channels
        data = np.zeros((self.channels, 256), np.complex64)
        valid = np.zeros((self.channels, 256), bool)
        for antenna, trace in traces.items():
            values = np.asarray(trace, np.complex64).reshape(-1)[:256]
            finite = np.isfinite(values)
            data[int(antenna), : len(values)] = np.where(finite, values, 0)
            valid[int(antenna), : len(values)] = finite
        if not valid.any():
            return False
        if index in self.records:
            old_data, old_valid, old_count, old_step, old_capture, old_skip, old_partial = self.records[index]
            if (count, step, capture, skip) != (old_count, old_step, old_capture, old_skip):
                return False
            added = valid & ~old_valid
            if not added.any():
                return False
            data = np.where(added, data, old_data)
            valid = valid | old_valid
            partial = partial or old_partial
        reorder = bool(self.records) and index < next(reversed(self.records))
        self.records[int(index)] = (data, valid, max(1, int(count)), int(step), capture, int(skip), bool(partial))
        if reorder:
            self.records = OrderedDict(sorted(self.records.items()))
        while len(self.records) > self.size:
            self.records.popitem(last=False)
        return True

    def aperture_seconds(self, sample_rate, max_age=0):
        """Span between the actual centers of retained capture observations."""
        records = list(self.records.items())
        if not records:
            return 0.0
        latest = records[-1][0] * 256
        centers = [i * 256 + accumulation_center(r[2], r[3], r[5]) for i, r in records if max_age <= 0 or latest - i * 256 <= max_age * sample_rate]
        return (max(centers) - min(centers) + 256) / sample_rate

    def alias_spacing(self, sample_rate, frequency, max_age=0):
        """Observed burst/window cadence, not a guaranteed unambiguous band.

        Infer it from source indices rather than requested firmware settings;
        adjacent chunks inside a burst do not define its repetition interval.
        """
        records = list(self.records.items())
        if max_age > 0 and records:
            latest = records[-1][0]
            records = [(i, r) for i, r in records if (latest - i) * 256 <= max_age * sample_rate]
        if len(records) < 2:
            return None
        if any(r[2] > 1 for i, r in records):
            starts = sorted(set(r[4] if r[4] is not None else i for i, r in records))
        else:
            indices = np.asarray([i for i, r in records], dtype=np.int64)
            gaps = np.diff(indices)
            if not np.any(gaps > 1):
                return None
            starts = indices[np.r_[True, gaps > 1]]
        if len(starts) < 2:
            return None
        # Missed complete windows can be integer multiples of the cadence.
        cadence = int(np.gcd.reduce(np.diff(starts)))
        return C * sample_rate / (2 * frequency * cadence * 256) if cadence > 1 else None

    def _rows(self, reference, sample_rate, mode, max_age):
        records = list(self.records.items())
        if not records:
            return None
        if max_age > 0:
            latest = records[-1][0] * 256
            records = [(i, r) for i, r in records if latest - i * 256 <= max_age * sample_rate]
        period = len(reference)
        # Merge partial pieces of the same pulse, retaining validity per sample.
        rows = {}
        run, previous, previous_capture = 0, None, None
        first = records[0][0] * 256
        end = first
        for index, (data, valid, count, step, capture, skip, partial) in records:
            if previous is not None and (index != previous + 1 or capture != previous_capture):
                run += 1
            group = run if mode == "bursts" else 0
            previous, previous_capture = index, capture
            start = index * 256
            end = max(end, start + 256 + source_group(count - 1, skip) * step)
            offset = 0
            # Keep all sections of an actual multi-chunk acquisition in its
            # own slow-time row. A capture can start part-way through the TX
            # replay, so place its samples circularly on the global phase grid.
            origin = capture * 256 if period > 256 and capture is not None else 0
            while offset < 256:
                pulse, capture_phase = divmod(start + offset - origin, period)
                phase = (origin + capture_phase) % period
                length = min(period - capture_phase, period - phase, 256 - offset)
                key = (group, count, step, origin + pulse * period, skip)
                if key not in rows:
                    if (len(rows) + 1) * self.channels * period > 8_388_608:
                        raise ValueError("Replay/history combination is too large; reduce history chunks/lanes or replay length.")
                    rows[key] = (np.zeros((self.channels, period), np.complex64), np.zeros((self.channels, period), bool))
                values, mask = rows[key]
                values[:, phase : phase + length] = data[:, offset : offset + length]
                mask[:, phase : phase + length] = valid[:, offset : offset + length]
                offset += length
        keys = list(rows)
        data = np.asarray([rows[k][0] for k in keys])
        valid = np.asarray([rows[k][1] for k in keys])
        times = np.asarray([k[3] - first for k in keys], np.float64)
        centers = times + np.asarray([accumulation_center(k[1], k[2], k[4]) for k in keys])
        weight = valid.astype(np.float32)
        coherent = 0.0
        for group in sorted(set(k[0] for k in keys)):
            members = np.asarray([k[0] == group for k in keys])
            row, phase = np.nonzero(valid[members].any(axis=1))
            observed = centers[members][row] + phase
            coherent = max(coherent, (observed.max() - observed.min() + 1) / sample_rate)
        partial = sum(int(r[-1]) for _, r in records)
        return keys, data, weight, times / sample_rate, (end - first) / sample_rate, coherent, int(sum(r[1].sum() for _, r in records)), partial

    def maps(self, reference, sample_rate, frequency, velocities, delays, *, mode="coherent", window="hann", suppress=False, max_age=0, cancelled=None):
        """Transform slow time per antenna and sum linear power across antennas.

        Every acquired chunk/verified averaged lane contributes. Pulses split
        across chunks are joined; multiple pulses per chunk stay separate.
        No trial-velocity phase correction is applied within a pulse.
        """
        if self._worker is not None:
            return self._worker.maps(self, (reference, sample_rate, frequency, velocities, delays), dict(mode=mode, window=window, suppress=suppress, max_age=max_age), cancelled)
        if mode not in ("coherent", "bursts") or window not in ("hann", "rectangular"):
            raise ValueError("Unknown Doppler strategy or time window")
        if sample_rate <= 0 or frequency <= 0:
            raise ValueError("Sample rate and RF frequency must be positive")
        reference = minimal_replay(reference)
        # Slow-time taper/suppression operate on range-matched pulses below.
        prepared = self._rows(reference, sample_rate, mode, max_age)
        if prepared is None:
            return None
        keys, data, valid, times, aperture, coherent, samples, partial = prepared
        if cancelled is not None and cancelled():
            return None
        period = len(reference)
        velocities = np.asarray(velocities, np.float64)
        frequencies = -2 * frequency * velocities / C
        delays, inverse = np.unique(np.asarray(delays, int) % period, return_inverse=True)
        reference_fft = np.fft.fft(reference)
        # These range FFTs are independent of velocity and run once per pulse.
        correlations = np.fft.ifft(np.fft.fft(data * valid) * reference_fft.conj())[:, :, delays]
        # Radar profiles contain a whole valid period or a missing antenna.
        # Their matched-filter energy is constant over delay; avoid two FFTs
        # over every pulse/channel just to recover that constant. Arbitrary
        # partial raw chunks still use the exact per-delay energy calculation.
        whole = valid.all(axis=-1)
        empty = ~valid.any(axis=-1)
        reference_energy = float(np.vdot(reference, reference).real)
        if np.all(whole | empty):
            energy = whole[:, :, None] * reference_energy
        else:
            energy = np.maximum(np.fft.ifft(np.fft.fft(valid) * np.fft.fft(abs(reference) ** 2).conj()).real, 0)[:, :, delays]
        energy[energy < max(reference_energy * 1e-7, 1e-12)] = 0
        correlations = np.where(energy > 0, correlations, 0)
        centers = times + (period - 1) / (2 * sample_rate) + np.asarray([accumulation_center(k[1], k[2], k[4]) / sample_rate for k in keys])
        output = np.zeros((len(velocities), len(delays)), np.float64)
        total_weight = np.zeros(len(delays), np.float64)
        response_min, aligned = 1.0, True
        groups = sorted(set(k[0] for k in keys))
        for group in groups:
            ids = slice(None) if len(groups) == 1 else np.flatnonzero([k[0] == group for k in keys])
            t = centers[ids]
            taper = np.ones(len(t))
            if window == "hann" and len(t) > 1:
                span = t.max() - t.min() + period / sample_rate
                taper = np.sin(np.pi * (t - t.min() + period / (2 * sample_rate)) / span) ** 2
            coverage = energy[ids] * taper[:, None, None]
            denominator = coverage.sum(axis=0)
            values = correlations[ids].astype(np.complex64)
            if suppress:
                summed = (values * taper[:, None, None]).sum(axis=0)
                mean = np.divide(summed, denominator, out=np.zeros_like(summed), where=denominator > 1e-12)
                values = values - mean[None] * energy[ids]
            weighted = (values * taper[:, None, None]).astype(np.complex64)
            numerator = None
            group_keys = keys if isinstance(ids, slice) else [keys[i] for i in ids]
            integrations = sorted({(k[1], k[2], k[4]) for k in group_keys})
            for count, step, skip in integrations:
                local = slice(None) if len(integrations) == 1 else np.asarray([(k[1], k[2], k[4]) == (count, step, skip) for k in group_keys])
                spectrum = slow_time_spectrum(weighted[local], t[local], frequencies, sample_rate, period, cancelled)
                if spectrum is None:
                    return None
                if count > 1 and step % period == 0:
                    response = _accumulation_response(frequencies, count, step / sample_rate, skip)
                    response_min = min(response_min, float(np.min(abs(response) ** 2)))
                    # Align averaging phases about their centroids, without
                    # amplifying attenuated/noisy samples or filling nulls.
                    valid_response = abs(response) > 1e-6
                    if len(integrations) == 1:
                        spectrum[~valid_response] = 0
                    else:
                        centered = response * np.exp(-2j * np.pi * frequencies * accumulation_center(count, step, skip) / sample_rate)
                        rotation = np.divide(centered.conj(), abs(centered), out=np.zeros_like(centered), where=valid_response)
                        spectrum *= rotation[:, None, None]
                elif count > 1:
                    aligned = False  # Averaging mixes different waveform phases.
                if numerator is None:
                    numerator = spectrum
                else:
                    numerator += spectrum
            # Normalize each antenna for its own valid samples. Reduce squared
            # magnitude directly, without allocating amplitude or power cubes.
            inverse_energy = np.divide(1.0, denominator, out=np.zeros_like(denominator), where=denominator > 1e-12)
            norm2 = np.broadcast_to(inverse_energy**2, numerator.shape[1:])
            power = np.einsum("vad,vad,ad->vd", numerator.real, numerator.real, norm2)
            power += np.einsum("vad,vad,ad->vd", numerator.imag, numerator.imag, norm2)
            if suppress:
                power[np.isclose(frequencies, 0, atol=1e-12)] = 0
            if len(groups) == 1:
                output = power
                break
            group_weight = denominator.sum(axis=0)
            output += power * group_weight[None]
            total_weight += group_weight
        if len(groups) > 1:
            np.divide(output, total_weight[None], out=output, where=total_weight[None] > 0)
        return RadarResult(velocities, output[:, inverse], aperture, coherent, samples, len(groups), period, response_min, partial, pulses=len(keys), averaging_aligned=aligned)
