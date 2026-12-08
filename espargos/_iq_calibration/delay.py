"""Measure TX–RX delay using a known reference path."""

import logging
import math
import random
import numpy as np

from ..calibration import Antenna
from .capture import _Captures, _grid_origin
from .reference import _map, sensor_label
from ..iq_tx_rx_delay import TxRxDelayCalibration, TxRxDelayMeasurementError
from ..iq_tx_control import _rpc, _waveform
from .pilots import pilots
from ..sensor_calibration import compute_reference_path_delays

_GROUP_TOLERANCE_S = 0.25 / 80e6
_INTERLEAVED_SEARCH_SAMPLES = 8


def _delay(response, sample_rate, near=None):
    """Estimate probe delay from the peak of its impulse response."""
    samples = response.shape[-1]
    padding = 15 * samples
    spectrum = np.pad(np.fft.fftshift(response, axes=-1), [(0, 0)] * (response.ndim - 1) + [(padding // 2, padding - padding // 2)])
    impulse = np.fft.ifft(np.fft.ifftshift(spectrum, axes=-1), axis=-1)
    power = np.mean(abs(impulse.reshape(-1, 16 * samples)) ** 2, axis=0)
    if near is None:
        index = int(np.argmax(power))
    else:
        # The dense anchor identifies the comb's correct lobe. A peak at
        # the search boundary has no validated local maximum.
        radius = 16 * _INTERLEAVED_SEARCH_SAMPLES
        grid = (round(near * 16 * sample_rate) + np.arange(-radius, radius + 1)) % len(power)
        peak = int(np.argmax(power[grid]))
        if not 0 < peak < len(grid) - 1:
            raise TxRxDelayMeasurementError("Interleaved timing peak lies outside the anchor gate", reason="unstable")
        index = int(grid[peak])
        if power[index] < 0.5 * power.max():
            raise TxRxDelayMeasurementError("Interleaved timing anchor selects a sidelobe", reason="unstable")
    if not np.isfinite(power).all() or power[index] <= 0 or power[index] < 8 * np.median(power):
        raise TxRxDelayMeasurementError("No clear reference path for TX–RX timing", reason="weak")
    left, middle, right = power[(index - 1) % len(power)], power[index], power[(index + 1) % len(power)]
    curvature = left - 2 * middle + right
    fraction = 0.5 * (left - right) / curvature if curvature < 0 else 0
    return float((index + fraction) / (16 * sample_rate)) % (samples / sample_rate)


def _checked_delay(first, second, sample_rate, ambiguity, near=None):
    delay, checked = _delay(first, sample_rate, near), _delay(second, sample_rate, near)
    difference = (checked - delay + ambiguity / 2) % ambiguity - ambiguity / 2
    if abs(difference) > 1 / sample_rate:
        error = TxRxDelayMeasurementError("TX–RX timing changed between reference captures", reason="unstable")
        error.add_note(f"Delay estimates {delay*1e9:.2f} and {checked*1e9:.2f} ns " f"(wrapped difference {difference*1e9:+.2f} ns)")
        raise error
    return (delay + difference / 2) % ambiguity


def _probe_delay(responses, sample_rate, ambiguity, *, over_air, near=None):
    if not responses:
        raise TxRxDelayMeasurementError("No unclipped timing captures", reason="weak")
    first, second = np.split(np.asarray(responses), 2, axis=1)
    try:
        return _checked_delay(first.mean(axis=1), second.mean(axis=1), sample_rate, ambiguity, near)
    except TxRxDelayMeasurementError as coherent_error:
        if not over_air or coherent_error.reason not in ("weak", "unstable"):
            raise
        # Phase changes across OTA captures can cancel a repeatable arrival
        # when averaging complex responses. Average each half's delay power
        # instead and require the same independent peak and delay checks.
        try:
            return _checked_delay(first, second, sample_rate, ambiguity, near)
        except TxRxDelayMeasurementError as power_error:
            power_error.add_note(f"Coherent timing check also failed: {coherent_error}")
            for note in getattr(coherent_error, "__notes__", ()):
                power_error.add_note(note)
            raise power_error from coherent_error


def _comb_delays(observations, ambiguity, anchor, *, over_air):
    delays, failures = {}, {}
    for antenna, responses in observations.items():
        try:
            delays[antenna] = _probe_delay(responses, 80e6, ambiguity, over_air=over_air, near=anchor)
        except TxRxDelayMeasurementError as error:
            failures[antenna] = error
    return delays, failures


def _delay_cluster(values, period):
    """Largest set of delays spanning at most a quarter of an ADC sample."""
    if not len(values):
        return np.empty(0)
    values = np.sort(np.asarray(values) % period)
    wrapped = np.concatenate((values, values + period))
    # Search on the circle: two estimates on either side of sample zero agree.
    ends = np.searchsorted(wrapped, values + _GROUP_TOLERANCE_S, side="right")
    counts = ends - np.arange(len(values))
    start = int(np.argmax(counts))
    return wrapped[start : ends[start]]


def _group_probe_delay(responses, capture_period, ambiguity, *, over_air=False):
    """Estimate each link independently, checking it against held-out frames."""
    links = []
    for h in responses:
        frames = h.reshape(2, 8, capture_period)
        checks = (frames.mean(axis=1), frames) if over_air else (frames.mean(axis=1),)
        for first, second in checks:
            try:
                a, b = _delay(first, 80e6), _delay(second, 80e6)
            except TxRxDelayMeasurementError:
                continue
            delta = (b - a + ambiguity / 2) % ambiguity - ambiguity / 2
            if abs(delta) <= _GROUP_TOLERANCE_S:
                links.append((a + delta / 2) % ambiguity)
                break
    cluster = _delay_cluster(links, ambiguity)
    if len(cluster) > len(links) // 2:
        return float(np.median(cluster) % ambiguity)
    return None


def measure(owner, antennas, path, reference_delays_s, timeout, *, method="per_tx", rx_gain=24, max_probes=None):
    """Measure with calibration probes, then restore the application waveforms."""
    if method not in ("group", "per_tx", "interleaved"):
        raise ValueError("Choose group, per_tx or interleaved timing calibration")
    group = method == "group"
    interleaved = method == "interleaved"
    routes = {"reference": 1, "antenna_r": 2, "antenna_l": 3}
    if path not in routes:
        raise ValueError("Choose reference, antenna_r or antenna_l")
    if path != "reference" and reference_delays_s is None:
        raise ValueError("Antenna-path timing requires reference_delays_s for each TX/RX pair")
    boards = owner.boards
    configs = _map(lambda board: board.iq.get_config(), boards)
    tx_states = _map(lambda board: _rpc(board, "iq/tx"), boards)
    tx = [Antenna(b.host, a) for b, c in zip(boards, configs) for a, mode in enumerate(c["modes"]) if mode == "iq_tx" and Antenna(b.host, a) in antennas]
    rx = [Antenna(b.host, a) for b, c in zip(boards, configs) for a, mode in enumerate(c["modes"]) if mode == "iq_rx" and Antenna(b.host, a) in antennas]
    if not rx or not tx:
        raise ValueError("Timing calibration needs running IQ receivers and transmitters")
    board_index = {b.host: i for i, b in enumerate(boards)}
    for bi, b in enumerate(boards):
        if any(a.host == b.host for a in rx) and configs[bi]["adc_decimation"] != 1 and any(mode == "iq_rx" and Antenna(b.host, a) not in rx for a, mode in enumerate(configs[bi]["modes"])):
            raise ValueError("Full-rate timing probes require all active receivers on each affected board")
    ids = [8 * board_index[a.host] + a.antid for a in rx]
    lanes_by_host = {}
    for antenna, sensor in zip(rx, ids):
        lanes_by_host.setdefault(antenna.host, set()).add(sensor)
    paths = compute_reference_path_delays(boards, owner.reference_cables["cable_lengths"], owner.reference_cables["cable_velocity_factors"]) if reference_delays_s is None else None

    def propagation(transmitter, receiver):
        if reference_delays_s is not None:
            return float(reference_delays_s[transmitter, receiver])
        total = 0
        for a in (transmitter, receiver):
            bi = board_index[a.host]
            total += paths[(bi, *boards[bi].revision.antenna_id_to_row_col(a.antid))]
        return total

    delays = {(transmitter, receiver): propagation(transmitter, receiver) for transmitter in tx for receiver in rx if not group or reference_delays_s is None or (transmitter, receiver) in reference_delays_s}
    if any(not np.isfinite(v) or v < 0 for v in delays.values()):
        raise ValueError("Reference propagation delays must be finite and nonnegative")
    probe_tx = [a for a in tx if any((a, r) in delays for r in rx)]
    if interleaved:
        settings = [tx_states[board_index[a.host]]["sensors"][a.antid] for a in tx]
        lengths = {s["samples"] for s in settings}
        if len(lengths) != 1 or not 256 <= next(iter(lengths)) <= 1024 or any(s.get("sample_rate_hz", 80e6) != 80e6 for s in settings):
            raise TxRxDelayMeasurementError("Interleaved timing requires matching 256–1024 sample replays at 80 MSa/s", reason="unsupported")
    minimum_tx = min(3, len(tx))
    if group:
        if len(probe_tx) < minimum_tx:
            raise ValueError(f"Group timing needs known paths from at least {minimum_tx} transmitters")
        random.shuffle(probe_tx)
        if max_probes is not None:
            if max_probes < minimum_tx:
                raise ValueError(f"Group timing needs at least {minimum_tx} probes")
            probe_tx = probe_tx[:max_probes]
    calibration = owner.refresh_calibration(timeout)
    scoped = calibration.select(antennas=rx, direction="rx").merge(calibration.select(antennas=tx, direction="tx"))
    corrections = {(c.state.antenna, c.state.direction): c for g in scoped.groups for c in g.corrections}
    if any((a, role) not in corrections for ants, role in [(rx, "rx"), (tx, "tx")] for a in ants):
        raise ValueError("Calibrate all selected IQ receivers and transmitters first")
    TxRxDelayCalibration(scoped, {a: 0.0 for a in tx})  # Validate coherent group scope before transmitting.
    if any(corrections[a, "rx"].state.sample_origin_ns is None for a in rx):
        raise ValueError("Timing probes require calibrated RX sample origins")
    # A 32 MSa/s pilot can occupy a fractional number of 256-sample RX
    # chunks. Collect whole pilot periods and whole transport chunks.
    periods = {}
    period_limit = 1024
    if group:
        shortest = min(tx_states[board_index[a.host]]["sensors"][a.antid]["samples"] for a in probe_tx)
        period_limit = min(shortest, period_limit)
    for transmitter in probe_tx:
        state = tx_states[board_index[transmitter.host]]["sensors"][transmitter.antid]
        period = min(state["samples"], period_limit)
        rate = state.get("sample_rate_hz", 80000000)
        # Longer bursts exceed the receiver's reliable eight-chunk copy window.
        while period * 80000000 // rate > 2048:
            period //= 2
        rx_period = period * 80000000 // rate
        periods[transmitter] = (period, rx_period, math.lcm(rx_period, 256))
    # Non-power-of-two windows need not align with the interval trigger.
    burst_chunks = max(v[2] for v in periods.values()) // 256
    interval_chunks = 4096 if interleaved and burst_chunks <= 2 else 8192
    capture = _Captures(boards)
    prepared = {board.host: set() for board in boards}
    measured = {}
    success = False
    try:

        def configure(pair):
            bi, b = pair
            _rpc(b, "iq/tx", {"muted": True, "steering": {"phase_deg": [0] * 8, "delay_samples": [0] * 8}})
            receivers = [{"antid": a.antid, "rx_gain": rx_gain, "gain_mode": "manual"} for a in rx if a.host == b.host]
            if not receivers:
                return None
            b.iq.set_config(
                {
                    "adc_decimation": 1,
                    "rf_switch": routes[path],
                    "receivers": receivers,
                    "trigger": {"mode": "interval", "interval_chunks": interval_chunks, "offset_chunks": 0, "burst_chunks": burst_chunks},
                }
            )
            return bi, b.iq.get_config()["config_generation"]

        board_generations = dict(item for item in _map(configure, enumerate(boards)) if item is not None)
        generations = {i: board_generations[i // 8] for i in ids}

        def set_probe_tx(board, settings):
            _rpc(board, "iq/tx", settings)
            # Muting and unmuting advance the board-wide IQ configuration
            # generation, including on sensors that stay in RX.
            bi = board_index[board.host]
            if bi in board_generations:
                generation = board.iq.get_config()["config_generation"]
                generations.update((i, generation) for i in ids if i // 8 == bi)

        rounds = [([a], True) for a in probe_tx]
        if interleaved:
            rounds = [([probe_tx[0]], True)]
            for board in boards:
                combs = sorted(a for a in probe_tx[1:] if a.host == board.host)
                if combs:
                    rounds.append((combs, False))
        anchor = None
        awaiting_anchor = {}
        over_air = path != "reference"
        pilot_models = {}

        def prepare_probe(participants, dense):
            transmitter = participants[0]
            bi = board_index[transmitter.host]
            prepared[transmitter.host].update(participants)
            _waveform(
                boards[bi],
                {
                    "type": "calibration",
                    "samples": tx_states[bi]["sensors"][transmitter.antid]["samples"],
                    "amplitude": 0.25 if dense else 0.125,
                    "pilot_mask": 255 if dense else 0,
                    "pilot_samples": periods[transmitter][0],
                    "antennas": sorted(a.antid for a in participants),
                },
                timeout,
                wait=capture.wait,
            )

        preloaded = 0
        if interleaved:
            by_host = {}
            for participants, dense in rounds:
                by_host.setdefault(participants[0].host, []).append((participants, dense))

            def preload(probes):
                for participants, dense in probes:
                    prepare_probe(participants, dense)

            # Stage disjoint transmit boards in parallel while they are muted.
            # The dense anchor and combs on its board share the controller.
            _map(preload, by_host.values())
            preloaded = len(rounds)

        def finish_combs(estimates, failures, ambiguity):
            for antenna, delay in estimates.items():
                measured[antenna] = (delay - corrections[antenna, "tx"].delay_s) % ambiguity
            for antenna, error in failures.items():
                logging.getLogger("pyespargos.iq_receiver").info(
                    "Range-zero comb on %s failed [%s]; retrying with a dense pilot: %s",
                    sensor_label(boards[board_index[antenna.host]], antenna.antid),
                    error.reason,
                    error,
                )
                rounds.append(([antenna], True))

        for index, (participants, dense) in enumerate(rounds):
            transmitter = participants[0]
            bi = board_index[transmitter.host]
            b = boards[bi]
            antenna_ids = {a.antid for a in participants}
            if index >= preloaded:
                prepare_probe(participants, dense)
            set_probe_tx(b, {"muted": False, "transmitters": [{"antid": a, "amplitude": int(a in antenna_ids), "output": path, "rf_gain": {"a": 0, "b": 0}} for a in range(8)]})
            capture.wait(b, lambda s: all(abs(s["sensors"][a]["applied_amplitude"] - 1) < 1e-6 for a in antenna_ids), timeout)
            # Discard buffered captures from before the pilot started.
            # The short pilot repeats without changing the replay buffer length.
            period, rx_period, capture_period = periods[transmitter]
            active_ids = [i for r, i in zip(rx, ids) if (transmitter, r) in delays]
            capture_timeout = min(1.5, timeout) if interleaved else timeout
            settled = capture.collect(active_ids, capture_period, 2, capture_timeout, generations, allow_missing=group or interleaved)
            frames = capture.collect(list(settled), capture_period, 12 if interleaved else 16, capture_timeout, generations, allow_missing=group or interleaved)
            frequencies = np.fft.fftfreq(capture_period, 1 / 80e6)
            observed = {}
            clipped = set()
            for receiver, i in zip(rx, ids):
                if i not in frames:
                    continue
                correction = corrections[receiver, "rx"]
                chunks = frames[i]
                origins = [_grid_origin(frame[0]) for frame in chunks]
                wrap_ns = 53687091200
                if any((origin - origins[0]) % wrap_ns for origin in origins):
                    raise RuntimeError("RX origin changed during timing calibration")
                # Refer full-rate probes back to the calibrated receive grid.
                delta = (origins[0] - correction.state.sample_origin_ns + wrap_ns // 2) % wrap_ns - wrap_ns // 2
                shift_s = ((2 * int(delta) + 12) // 25) / 80e6
                z = np.asarray([np.concatenate([p.decode_iq() for p in frame]) for frame in chunks])
                if max(abs(z.real).max(), abs(z.imag).max()) >= 500:
                    if group or interleaved:
                        clipped.add(i)
                        continue
                    raise TxRxDelayMeasurementError("Timing calibration clips the receiver", reason="clipped")
                observed[receiver] = np.fft.fft(z, axis=-1) * correction.response(correction.state.frequency_hz + frequencies) * np.exp(-2j * np.pi * frequencies * shift_s)
            set_probe_tx(b, {"muted": True})
            if interleaved:
                clean_ids = set(frames) - clipped
                for host, lanes in sorted(lanes_by_host.items()):
                    clean = len(lanes & clean_ids)
                    if clean < min(2, len(lanes)):
                        pilots_label = ", ".join(sensor_label(b, a) for a in sorted(antenna_ids))
                        rx_board = boards[board_index[host]]
                        receivers_label = ", ".join(sensor_label(rx_board, i % 8) for i in sorted(lanes))
                        raise TxRxDelayMeasurementError(
                            f"Pilots {pilots_label}: RX {receivers_label} had {clean}/{len(lanes)} complete, unclipped captures " f"({len(lanes - frames.keys())} incomplete, {len(lanes & clipped)} clipped)",
                            reason="clipped" if lanes & clipped else "weak",
                        )
            ambiguity = rx_period / 80e6
            key = (period, dense)
            if key not in pilot_models:
                pilot_models[key] = pilots(period, peak=128 if dense else 64, mask=255 if dense else None)
            recipes = pilot_models[key]
            combs = {}
            for slot, a in enumerate(participants):
                bins, spectrum, _ = recipes[slot]
                indices = (bins * (capture_period // rx_period)) % capture_period
                responses = []
                for receiver, values in observed.items():
                    h = np.zeros_like(values)
                    correction_s = corrections[a, "tx"].delay_s if interleaved else 0
                    h[:, indices] = values[:, indices] / spectrum[bins % period] * np.exp(2j * np.pi * frequencies[indices] * (delays[a, receiver] - correction_s))
                    responses.append(h)
                if interleaved:
                    combs[a] = responses
            if interleaved:
                if dense:
                    try:
                        delay = _probe_delay(responses, 80e6, ambiguity, over_air=over_air)
                    except TxRxDelayMeasurementError as error:
                        label = "dense anchor" if anchor is None or b.host in awaiting_anchor else "dense retry"
                        raise TxRxDelayMeasurementError(
                            f"{sensor_label(b, transmitter.antid)} {label} with {len(responses)} RX channels: {error}",
                            reason=error.reason,
                        ) from error
                    measured[transmitter] = (delay - corrections[transmitter, "tx"].delay_s) % ambiguity
                    if anchor is None:
                        anchor = delay
                    pending = awaiting_anchor.pop(b.host, None)
                    if pending is not None:
                        estimates, failures = _comb_delays(pending, ambiguity, delay, over_air=over_air)
                        finish_combs(estimates, failures, ambiguity)
                else:
                    estimates, failures = _comb_delays(combs, ambiguity, anchor, over_air=over_air)
                    if len(failures) >= 2 and len(failures) * 2 >= len(combs):
                        # A common anchor can select the wrong lobe for this
                        # board. One verified dense probe can resolve the
                        # stored combs before any per-antenna retries.
                        seed = next(iter(failures))
                        awaiting_anchor[b.host] = {a: responses for a, responses in combs.items() if a != seed}
                        logging.getLogger("pyespargos.iq_receiver").info(
                            "Range zero: re-anchoring %s after %d/%d combs failed",
                            b.host,
                            len(failures),
                            len(combs),
                        )
                        rounds.append(([seed], True))
                    else:
                        finish_combs(estimates, failures, ambiguity)
                continue
            if group:
                delay = _group_probe_delay(responses, capture_period, ambiguity, over_air=path != "reference")
                if delay is not None:
                    measured[transmitter] = delay
                cluster = _delay_cluster(list(measured.values()), ambiguity)
                support = len(cluster)
                dissent = len(measured) - support
                probed = index + 1
                if support >= minimum_tx and support > dissent:
                    logging.getLogger("pyespargos.iq_receiver").info("Group range zero: %d TX agree after probing %d of %d", support, probed, len(tx))
                    measured = dict.fromkeys(tx, float(np.median(cluster) % ambiguity))
                    break
                # Even unanimous remaining probes cannot rescue this measurement.
                remaining = len(probe_tx) - probed
                if support + remaining < minimum_tx or support + remaining <= dissent:
                    raise TxRxDelayMeasurementError(f"No common TX–RX delay: {support} agreeing TXs, {len(measured)} usable, {probed} probed", reason="group_disagreement")
            else:
                measured[transmitter] = _probe_delay(responses, 80e6, ambiguity, over_air=path != "reference")
        final = _map(lambda board: _rpc(board, "iq/tx"), boards)
        if any((s["boot_id"], s["origin_ns"]) != (v["boot_id"], v["origin_ns"]) for old, new in zip(tx_states, final) for s, v in zip(old["sensors"], new["sensors"])):
            raise RuntimeError("Sensor restarted during timing calibration")
        result = TxRxDelayCalibration(scoped, measured)
        success = True
        return result
    finally:
        errors = []

        def attempt(action, *args, **kwargs):
            try:
                action(*args, **kwargs)
            except Exception as error:
                errors.append(error)

        # Group restore requests by replay length. Controller transactions on
        # separate boards can run together while every transmitter is muted.
        def restore(pair):
            bi, board = pair
            attempt(_rpc, board, "iq/tx", {"muted": True})
            replay_lengths = {}
            for transmitter in prepared[board.host]:
                length = tx_states[bi]["sensors"][transmitter.antid]["samples"]
                # Isolate restore requests after failures so a failed
                # sensor never prevents its neighbours from being restored.
                key = (length, None if success else transmitter.antid)
                replay_lengths.setdefault(key, []).append(transmitter.antid)
            for (length, _), antennas in replay_lengths.items():
                attempt(_waveform, board, {"type": "restore", "samples": length, "antennas": sorted(antennas)}, timeout, wait=capture.wait)
            keys = ("antid", "output", "amplitude", "rf_gain")
            attempt(_rpc, board, "iq/tx", {"steering": tx_states[bi]["steering"], "transmitters": [{k: s[k] for k in keys} for s in tx_states[bi]["sensors"]]})
            attempt(board.iq.set_config, {k: configs[bi][k] for k in ("rf_switch", "receivers", "trigger", "adc_decimation")})

        _map(restore, enumerate(boards))
        attempt(capture.close)
        if success and not errors:
            for b, state in zip(boards, tx_states):
                attempt(_rpc, b, "iq/tx", {"muted": state["muted"]})
                if errors:
                    break
        if errors:
            for b in boards:
                attempt(_rpc, b, "iq/tx", {"muted": True})
            raise ExceptionGroup("Could not restore settings after TX–RX delay calibration", errors)
