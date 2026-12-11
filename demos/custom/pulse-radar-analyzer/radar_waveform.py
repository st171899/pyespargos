"""One source recipe for radar transmission, preview and receive references."""

from dataclasses import replace

import numpy as np
from espargos.iq.tx.waveforms import CW, IQSamples, TwoTone
from demos.custom.common.iq_calibration import DAC_RATE_HZ
from demos.custom.common.iq_tx_waveform import synthesized_waveform

DAC_SAMPLE_COUNTS = (256, 512, 1024, 2048, 4096, 8192)
TX_SAMPLE_RATES = (80e6, 40e6, 20e6, 10e6, 5e6, 2.5e6)


def source_sample_counts(rate):
    """Return source-rate lengths that map to supported hardware replays."""
    if rate not in TX_SAMPLE_RATES:
        raise ValueError("TX sampling rate must be 80, 40, 20, 10, 5 or 2.5 MSa/s")
    return tuple(int(count * rate / DAC_RATE_HZ) for count in DAC_SAMPLE_COUNTS)


def replay_samples(config, samples):
    """Map source samples to a supported, duration-preserving DAC buffer."""
    rate = config.get("fs_hz", DAC_RATE_HZ)
    if samples not in source_sample_counts(rate):
        raise ValueError(f"Unsupported replay length of {samples} samples at {rate / 1e6:g} MSa/s TX")
    return int(samples * DAC_RATE_HZ / rate)


def prepare_source(source, config, samples):
    """Return DAC samples and the corresponding source-rate preview.

    Share interpolation headroom between the preview, TX and matched filter.
    A common scale avoids clipping any overshoot, which would create harmonics.
    """
    from radar_signal import resample_replay

    replay_samples(config, samples)
    rate = config.get("fs_hz", DAC_RATE_HZ)
    if samples >= DAC_SAMPLE_COUNTS[0]:
        native = source.synthesize(samples, sample_rate_hz=rate)
    elif isinstance(source, IQSamples):
        source.recipe(samples, sample_rate_hz=rate)
        i = (source._words & 1023).astype(np.int32)
        q = ((source._words >> 10) & 1023).astype(np.int32)
        native = ((i ^ 512) - 512 + 1j * ((q ^ 512) - 512)) / 511
    else:
        # The waveform synthesizer accepts hardware-sized buffers. Place tones
        # on the selected source buffer's bins before taking the shorter period.
        spacing = rate / samples

        def rounded(hz):
            return np.floor(hz / spacing + 0.5) * spacing

        if isinstance(source, CW):
            source = replace(source, offset_hz=rounded(source.offset_hz))
        elif isinstance(source, TwoTone):
            source = replace(source, first_hz=rounded(source.first_hz), second_hz=rounded(source.second_hz))
        native = source.synthesize(DAC_SAMPLE_COUNTS[0], sample_rate_hz=rate)[:samples]
    if rate == DAC_RATE_HZ:
        return source, native
    replay = resample_replay(native, rate, DAC_RATE_HZ)
    scale = max(1.0, float(np.max(np.abs(replay.real))), float(np.max(np.abs(replay.imag))))
    return IQSamples(replay / scale), native / scale


def pulse_period(config, samples):
    count = int(config.get("chirps_per_replay", config.get("pings_per_256", 1) * max(1, samples // 256)))
    if not 1 <= count <= samples or samples % count:
        raise ValueError("Chirps per replay buffer must divide the source sample count")
    return samples // count


def pulse_timing(beam, config, samples):
    period = pulse_period(config, samples)
    delay = min(max(0, int(beam.get("delay_samples", 0))), period - 1)
    duration = min(max(1, int(beam.get("duration_samples", config.get("chirp_frames", 16)))), period - delay)
    return period, delay, duration


def pulse_waveform(config, beam=None, *, output_rate_hz=None):
    """Synthesize LFM directly on the requested grid with hard-gated silence."""
    samples = int(config.get("samples", 256))
    period, delay, duration = pulse_timing(beam or {}, config, samples)
    bandwidth = float(config["bandwidth_hz"])
    rate = float(config.get("fs_hz", DAC_RATE_HZ))
    if not np.isfinite(rate) or not np.isfinite(bandwidth) or not 0 < bandwidth <= rate:
        raise ValueError("Chirp bandwidth must be positive and no greater than the TX sampling rate")
    factor = round((output_rate_hz or rate) / rate)
    phase = np.pi * bandwidth / (rate * factor)
    t = np.arange(duration * factor, dtype=np.float64)
    slot = np.zeros(period * factor, dtype=np.complex64)
    slot[delay * factor : (delay + duration) * factor] = np.exp(1j * phase * (t**2 / (duration * factor) - t))
    return np.tile(slot, samples // period) * float(config.get("amplitude_target", 1.0))


def prepare_beam(beam, config, samples):
    """Return the programmed waveform and a preview at the source rate."""
    if beam["type"] == "lfm":
        count = replay_samples(config, samples)
        dac = IQSamples(pulse_waveform({**config, "samples": samples}, beam, output_rate_hz=DAC_RATE_HZ))
        return dac, dac.synthesize(count)[:: count // samples]
    if beam["type"] == "file":
        if not beam["file"]:
            raise ValueError("Choose an I/Q file for each file beam")
        source = IQSamples.from_file(beam["file"], normalize=True)
    else:
        source = synthesized_waveform(beam)
    return prepare_source(source, config, samples)


def reference_config(settings):
    """Describe beam 1's waveform for receive processing."""
    beam = settings["beams"][0]
    config = {key: settings[key] for key in ("fs_hz", "bandwidth_hz", "samples", "chirps_per_replay", "tx_gain_db")}
    config["waveform_type"] = beam["type"]
    count = replay_samples(settings, config["samples"])
    factor = count // config["samples"]
    config["reference_rate_hz"] = DAC_RATE_HZ
    if beam["type"] == "lfm":
        period, delay, duration = pulse_timing(beam, settings, config["samples"])
        config.update(reference_period_samples=period * factor, reference_delay_samples=delay * factor, reference_length_samples=duration * factor, chirp_frames=duration)
    else:
        config["reference_period_samples"] = count
    return config
