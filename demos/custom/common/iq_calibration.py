"""Shared IQ replay rate and TX–RX timing policy for custom demos."""

import logging
import time

from espargos import Antenna
from espargos.iq_tx_rx_delay import TxRxDelayMeasurementError

DAC_RATE_HZ = 80_000_000


def ensure_replay_sample_rate(pool, states):
    """Set the DAC rate on active TX boards that are using another rate."""
    antennas = [Antenna(host, a) for host, state in zip(pool.hosts, states) if state.get("sample_rate_hz", DAC_RATE_HZ) != DAC_RATE_HZ for a, mode in enumerate(state["modes"]) if mode == "iq_tx"]
    if antennas:
        pool.select(antennas=antennas).configure(sample_rate_hz=DAC_RATE_HZ)
    return bool(antennas)


def measure_tx_rx_timing(selection, transmitter_count, *, path="reference", reference_delays_s=None, logger=None):
    """Try interleaved pilots first for larger apertures, then dense per-TX probes."""
    logger = logger or logging.getLogger(__name__)
    kwargs = {"path": path}
    if reference_delays_s is not None:
        kwargs["reference_delays_s"] = reference_delays_s
    if transmitter_count > 3:
        started = time.monotonic()
        try:
            result = selection.calibrate_tx_rx_delay(**kwargs, method="interleaved", rx_gain=24)
        except TxRxDelayMeasurementError as error:
            logger.info("Interleaved range zero unavailable after %.2f s [%s]: %s", time.monotonic() - started, error.reason, error)
        else:
            logger.info("Range zero verified with interleaved pilots on all %d transmitters", transmitter_count)
            return result
    logger.info("Measuring range zero individually for %d transmitters", transmitter_count)
    gain, attempted = 24, set()
    while gain not in attempted:
        attempted.add(gain)
        try:
            return selection.calibrate_tx_rx_delay(**kwargs, rx_gain=gain)
        except TxRxDelayMeasurementError as error:
            if error.reason == "clipped":
                next_gain = max(0, gain - 6)
            elif error.reason in ("weak", "unstable"):
                next_gain = 42
            else:
                raise
            if next_gain in attempted:
                raise
            logger.info("TX/RX timing probe was %s at %s dB RX gain; retrying at %s dB", error.reason, gain, next_gain)
            gain = next_gain
