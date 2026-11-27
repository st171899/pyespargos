"""RX controls for mixed-role radar pools; the reference master may transmit."""
import json

from PyQt6.QtCore import pyqtSlot
from demos.custom.common.iq_application import IQController
from demos.custom.common.radar_trigger import demo_iq_config


class RadarIQController(IQController):
    def __init__(self, *args, preferred_board=None, **kwargs):
        super().__init__(*args, **kwargs)
        self._preferred_board = preferred_board

    @pyqtSlot(result=str)
    def get_config_json(self):
        try:
            boards = list(self.pool.boards)
            preferred = getattr(self, "_preferred_board", None)
            if preferred is not None:
                index = preferred()
                if 0 <= index < len(boards):
                    boards.insert(0, boards.pop(index))
            for board in boards:
                config = demo_iq_config(board.iq.get_config())
                ids = {a for a, mode in enumerate(config["modes"]) if mode == "iq_rx"}
                if not ids:
                    continue
                config = dict(config, receivers=[r for a, r in enumerate(config["receivers"])
                                                 if r.get("antid", a) in ids])
                self._check_calibration_config(config)
                self.configChanged.emit(config)
                return json.dumps(config)
            raise RuntimeError("No receiving sensors are configured")
        except Exception as error:
            self.logger.error("get_iq_control failed: %s", error)
            return "{}"
