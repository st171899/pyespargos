"""Board settings shared by monitor and reciprocity TX calibration."""

import logging

from ..iq_tx_control import _rpc
from .reference import _map


def snapshot(boards):
    rx, tx = zip(*_map(lambda board: (board.iq.get_config(), _rpc(board, "iq/tx")), boards))
    return rx, tx


def prepare_board(board, modes, antennas, bandwidth_mhz, *, silence=(), frequency_hz=None, **settings):
    _rpc(board, "iq/monitor", {"enabled": False})
    transmitters = [{"antid": a, "rf_gain": {"a": 0, "b": 0}, "bandwidth_mhz": bandwidth_mhz} for a in antennas]
    if frequency_hz is not None:
        for transmitter in transmitters:
            transmitter["frequency_hz"] = frequency_hz
    transmitters.extend({"antid": a, "amplitude": 0} for a in silence)
    # RX-only boards still change mode. Firmware accepts an omitted list.
    if transmitters:
        settings["transmitters"] = transmitters
    payload = {"muted": True, "modes": modes, **settings}
    try:
        _rpc(board, "iq/tx", payload)
    except TimeoutError:
        # A timed-out POST can already have changed the controller's state.
        # Check it before resending this muted, absolute configuration.
        logger = logging.getLogger("pyespargos.tx_calibration")
        try:
            state = _rpc(board, "iq/tx")
            applied = all(state.get(key) == value for key, value in payload.items() if key != "transmitters")
            applied = applied and all(
                all(state["sensors"][entry["antid"]].get(key) == value for key, value in entry.items())
                for entry in transmitters
            )
            if applied:
                logger.info("%s: muted TX calibration setup verified after HTTP timeout", board.host)
            else:
                logger.info("%s: retrying muted TX calibration setup after HTTP timeout", board.host)
                _rpc(board, "iq/tx", payload)
        except TimeoutError as error:
            raise TimeoutError(f"{board.host}: controller did not respond during muted TX calibration setup") from error


def restore_tx(board, saved, *, calibration=None):
    keys = ("antid", "frequency_hz", "rf_gain", "bandwidth_mhz", "output", "amplitude")
    settings = {
        "muted": True,
        "steering": saved["steering"],
        "transmitters": [{k: sensor[k] for k in keys} for sensor in saved["sensors"]],
    }
    if calibration is not None:
        settings["calibration"] = calibration
    _rpc(board, "iq/tx", settings)


def restore_monitor(board, saved):
    keys = ("enabled", "gain_mode", "frequency_hz", "sample_rate_hz", "gain", "bandwidth_mhz", "samples", "interval_us", "offset_us")
    _rpc(board, "iq/monitor", {k: saved[k] for k in keys})
