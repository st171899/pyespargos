"""One source recipe for radar transmission, preview and receive references."""

import numpy as np
from espargos.waveforms import IQSamples
from demos.custom.common.iq_calibration import DAC_RATE_HZ
from demos.custom.common.iq_tx_waveform import synthesized_waveform

REPLAY_SAMPLE_COUNTS = (256, 512, 1024, 2048, 4096, 8192)
TX_SAMPLE_RATES = (80e6, 40e6, 20e6, 10e6, 5e6, 2.5e6)


def replay_samples(config, samples):
    """Map source samples to a supported, duration-preserving DAC buffer."""
    rate = float(config.get("fs_hz", DAC_RATE_HZ))
    if rate not in TX_SAMPLE_RATES:
        raise ValueError("TX sampling rate must be 80, 40, 20, 10, 5 or 2.5 MSa/s")
    count = int(samples * DAC_RATE_HZ / rate)
    if samples not in REPLAY_SAMPLE_COUNTS or count > 8192:
        raise ValueError("Replay exceeds 8192 DAC samples; reduce source samples or increase TX sampling rate")
    return count


def prepare_source(source, config, samples):
    """Return DAC samples and the corresponding source-rate reference.

    Share interpolation headroom between the preview, TX and matched filter.
    A common scale avoids clipping any overshoot, which would create harmonics.
    """
    from radar_signal import resample_replay

    replay_samples(config, samples)
    rate = config.get("fs_hz", DAC_RATE_HZ)
    native = source.synthesize(samples, sample_rate_hz=rate)
    if rate == DAC_RATE_HZ:
        return source, native
    replay = resample_replay(native, rate, DAC_RATE_HZ)
    scale = max(1.0, float(np.max(np.abs(replay.real))), float(np.max(np.abs(replay.imag))))
    return IQSamples(replay / scale), native / scale


def pulse_period(config, samples):
    count = int(config.get("chirps_per_replay", config.get("pings_per_256", 1) * (samples // 256)))
    if not 1 <= count <= samples or samples % count:
        raise ValueError("Chirps per replay buffer must divide the source sample count")
    return samples // count


def pulse_timing(beam, config, samples):
    period = pulse_period(config, samples)
    delay = min(max(0, int(beam.get("delay_samples", 0))), period - 1)
    duration = min(max(1, int(beam.get("duration_samples", config.get("chirp_frames", 16)))), period - delay)
    return period, delay, duration


def pulse_waveform(config, beam=None):
    """Make evenly spaced LFM pulses across one source-rate replay buffer."""
    samples = int(config.get("samples", 256))
    period, delay, duration = pulse_timing(beam or {}, config, samples)
    bandwidth = float(config["bandwidth_hz"])
    rate = float(config.get("fs_hz", DAC_RATE_HZ))
    if not np.isfinite(rate) or not np.isfinite(bandwidth) or not 0 < bandwidth <= rate:
        raise ValueError("Chirp bandwidth must be positive and no greater than the TX sampling rate")
    # Keep the existing centered sweep, with bandwidth tied to source rate.
    phase = 2 * np.pi * round(128 * bandwidth / rate) / 256
    t = np.arange(duration, dtype=np.float64)
    slot = np.zeros(period, dtype=np.complex64)
    slot[delay : delay + duration] = np.exp(1j * phase * (t**2 / duration - t))
    return np.tile(slot, samples // period) * float(config.get("amplitude_target", 1.0))


def beam_source(beam, config, samples):
    if beam["type"] == "lfm":
        return IQSamples(pulse_waveform({**config, "samples": samples}, beam))
    if beam["type"] == "file":
        if not beam["file"]:
            raise ValueError("Choose an I/Q file for each file beam")
        return IQSamples.from_file(beam["file"], normalize=True)
    return synthesized_waveform(beam)


def reference_config(settings):
    """Describe beam 1's waveform for receive processing."""
    beam = settings["beams"][0]
    config = {key: settings[key] for key in ("fs_hz", "bandwidth_hz", "samples", "chirps_per_replay", "tx_gain_db")}
    config["waveform_type"] = beam["type"]
    if beam["type"] == "lfm":
        period, delay, duration = pulse_timing(beam, settings, config["samples"])
        config.update(reference_period_samples=period, reference_delay_samples=delay, chirp_frames=duration)
    else:
        config["reference_period_samples"] = config["samples"]
    return config
