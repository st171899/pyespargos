"""Shared IQ replay rate and TX–RX timing policy for custom demos."""

from espargos import Sensor

DAC_RATE_HZ = 80_000_000


def ensure_replay_sample_rate(pool, states):
    """Set the DAC rate on active TX boards that are using another rate."""
    antennas = [Sensor(host, a) for host, state in zip(pool.hosts, states) if state.get("sample_rate_hz", DAC_RATE_HZ) != DAC_RATE_HZ for a, mode in enumerate(state["modes"]) if mode == "iq_tx"]
    if antennas:
        pool.select(sensors=antennas).configure(sample_rate_hz=DAC_RATE_HZ)
    return bool(antennas)
