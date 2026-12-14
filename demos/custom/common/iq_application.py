#!/usr/bin/env python

"""Shared Qt controls for IQ demos.

IQController runs Pool configuration and calibration calls without blocking
QML. Receiver-specific controls, such as capture triggers and reference tones,
use Pool.iq_rx. ESPARGOSIQApplication connects these controls to the common shell.
"""

import json
import logging
import signal
import threading
import time

import numpy as np
import PyQt6.QtCore

from demos.custom.common.application import ESPARGOSApplication
from demos.custom.common.radar_trigger import demo_iq_config, set_iq_config

from espargos import CHUNK_SAMPLES, IQReceiver, Pool
from espargos.iq import control as iq_control

__all__ = ["ESPARGOSIQApplication", "IQController"]


class IQController(PyQt6.QtCore.QObject):
    """Qt/QML controls for a :class:`.Pool` and its IQ receiver.

    Exposes the pool's control surface as non-blocking QML slots for the
    shared drawer controls (``IQSettings.qml`` / ``ReftxToneSettings.qml``):
    blocking pool calls run on worker threads, rapid tone edits coalesce, and
    out-of-band state changes surface as Qt signals.
    """

    # Tone state changed OUTSIDE the GUI tone controls (sync/calibration
    # disable the tone); GUI reloads its switch/fields from the controller.
    configChanged = PyQt6.QtCore.pyqtSignal(object)
    toneChanged = PyQt6.QtCore.pyqtSignal()
    calibrationChanged = PyQt6.QtCore.pyqtSignal()
    gainPhaseCompensationChanged = PyQt6.QtCore.pyqtSignal()
    referenceBusyChanged = PyQt6.QtCore.pyqtSignal()
    syncNeededChanged = PyQt6.QtCore.pyqtSignal()

    def __init__(
        self,
        pool: Pool,
        logger=None,
        parent=None,
        sync_operation=None,
        config_operation=None,
    ):
        super().__init__(parent)
        self.pool = pool
        self.receiver = pool.iq_rx
        self._sync_operation = sync_operation
        self._config_operation = config_operation
        self.logger = logger if logger is not None else logging.getLogger("pyespargos.iq_application")
        # GUI toggle: apply the fine calibration to displayed data
        self.apply_calibration = False
        self._correction_reference = None
        # reference-tone control: coalescing worker so the controller RPC never
        # blocks the GUI thread and rapid slider/field edits collapse to the last
        self._tone_state_lock = threading.Lock()
        self._reference_io_lock = threading.Lock()
        self._tone_pending = None
        self._tone_busy = False
        self._tone_thread = None
        self._reference_thread = None
        self._reference_busy = False
        self._calibrated_at = 0.0
        self._closing = False
        self._sync_needed = True
        self.capture_valid = None
        self.receiver.measurements.subscribe(self._observe_capture)

    @PyQt6.QtCore.pyqtProperty(bool, notify=referenceBusyChanged)
    def referenceBusy(self):
        return self._reference_busy

    @PyQt6.QtCore.pyqtProperty(bool, notify=syncNeededChanged)
    def syncNeeded(self):
        return self._sync_needed

    def _set_sync_needed(self, needed):
        if self._sync_needed != needed:
            self._sync_needed = needed
            self.syncNeededChanged.emit()

    def _observe_capture(self, capture):
        # A partial capture can expire after calibration even if it started before it.
        if self._reference_busy or time.monotonic() - getattr(capture, "age", 0.0) <= self._calibrated_at:
            return
        match = self.receiver._reference_for(capture)
        self._correction_reference = None if match is None else match[0]
        self.capture_valid = match is not None
        self._set_sync_needed(not self.capture_valid)

    def _check_calibration_config(self, config):
        corrections = self.pool.calibrations.select(mode="iq_rx").groups
        if not corrections or "rf_freq_hz" in config or "adc_decimation" in config:
            self.capture_valid = None
            self._correction_reference = None

    def _begin_reference(self):
        if self._reference_busy or self._closing:
            return False
        self._reference_busy = True
        self._set_sync_needed(True)
        with self._tone_state_lock:
            self._tone_pending = None
        self.referenceBusyChanged.emit()
        return True

    def _end_reference(self, succeeded):
        self._correction_reference = None
        self._set_sync_needed(not succeeded)
        self._calibrated_at = time.monotonic()
        self._reference_busy = False
        self.calibrationChanged.emit()
        self.toneChanged.emit()
        self.referenceBusyChanged.emit()

    # ---- capture configuration ----

    @PyQt6.QtCore.pyqtSlot(str)
    def apply_config_json(self, config_json):
        if self._reference_busy or self._closing:
            return
        try:
            config = demo_iq_config(json.loads(config_json))
            with self._reference_io_lock:
                if self._config_operation is not None:
                    self._config_operation(config)
                else:
                    for board in self.receiver.boards:
                        set_iq_config(board, config)
            self._check_calibration_config(config)
            self._correction_reference = None
            self.configChanged.emit(config)
        except Exception as e:
            self.logger.error(f"set_iq_control failed: {e}")

    @PyQt6.QtCore.pyqtSlot(result=str)
    def get_config_json(self):
        try:
            config = demo_iq_config(iq_control.get_config(self.receiver.boards[0]))
            self._check_calibration_config(config)
            self.configChanged.emit(config)
            return json.dumps(config)
        except Exception as e:
            self.logger.error(f"get_iq_control failed: {e}")
            return "{}"

    @PyQt6.QtCore.pyqtProperty(bool, notify=gainPhaseCompensationChanged)
    def gain_phase_compensation(self):
        return self.receiver.gain_phase_compensation

    @PyQt6.QtCore.pyqtSlot(bool)
    def set_gain_phase_compensation(self, enabled):
        enabled = bool(enabled)
        if enabled == self.receiver.gain_phase_compensation:
            return
        self.receiver.gain_phase_compensation = enabled
        self.gainPhaseCompensationChanged.emit()

    # ---- combined synchronization and calibration ----

    @PyQt6.QtCore.pyqtSlot()
    def sync_async(self):
        self.run_sync(self._sync_operation or self.pool.calibrate)

    def run_sync(self, operation):
        if not self._begin_reference():
            return

        def run():
            succeeded = False
            try:
                with self._reference_io_lock:
                    result = operation()
                    succeeded = result is not False
            except Exception as e:
                self.logger.exception("sync/calibration failed")
            finally:
                self._end_reference(succeeded)

        self._reference_thread = threading.Thread(target=run, daemon=True, name="iq-calibration")
        self._reference_thread.start()

    @PyQt6.QtCore.pyqtSlot(bool)
    def set_apply_calibration(self, enable):
        """GUI toggle: apply the fine calibration to displayed data (demos
        check this via :meth:`display_correction`)."""
        self.apply_calibration = bool(enable)

    def cal_correction(self, board_index, antenna_id, n=CHUNK_SAMPLES):
        """Per-fftshifted-bin correction for (board, firmware antenna id) at
        FFT size n, from the pool's stored calibration; None if not
        calibrated."""
        reference = self._correction_reference
        if self._sync_needed or reference is None:
            return None
        row, col = self.receiver.boards[board_index].revision.sensor_index_to_row_col(antenna_id)
        # Signal captures are board-local. The group's correction grid still
        # uses physical board indices, like the analyzer's channel selections.
        correction = reference.weights(n)[board_index, row, col]
        return correction if np.isfinite(correction[0]) else None

    def display_correction(self, board_index, antenna_id, n=CHUNK_SAMPLES):
        """:meth:`cal_correction` gated by the apply-calibration GUI toggle —
        what demos should use in their display paths."""
        if not self.apply_calibration:
            return None
        return self.cal_correction(board_index, antenna_id, n)

    # ---- reference tone ----

    @PyQt6.QtCore.pyqtSlot(str, float, float)
    def reference_apply(self, mode, freq_mhz, atten_db):
        """Queue the latest Off/CW/noise request without blocking the GUI."""
        if self._reference_busy or self._closing or mode not in ("off", "tone", "noise") or not np.isfinite([freq_mhz, atten_db]).all():
            return
        with self._tone_state_lock:
            self._tone_pending = (mode, float(freq_mhz), float(atten_db))
            if self._tone_busy:
                return  # in-flight worker will pick up the latest
            self._tone_busy = True
        self._tone_thread = threading.Thread(target=self._tone_drain, daemon=True)
        self._tone_thread.start()

    def _tone_drain(self):
        while True:
            with self._tone_state_lock:
                request = self._tone_pending
                self._tone_pending = None
                if request is None:
                    self._tone_busy = False
                    return
            try:
                # Finish an in-flight tone write before reference acquisition;
                # discard queued edits once Sync or Calibrate has been clicked.
                with self._reference_io_lock:
                    if not self._reference_busy and not self._closing:
                        self._apply_tone_request(*request)
            except Exception as e:
                self.logger.error(f"reference control failed: {e}")
            finally:
                self.toneChanged.emit()

    def _apply_tone_request(self, signal, freq_mhz, atten_db):
        if signal == "off":
            self.pool.reference.configure(signal)
        else:
            self.pool.reference.configure(signal, frequency_hz=freq_mhz * 1e6, backoff_db=max(0.0, min(atten_db, 20.0)))

    @PyQt6.QtCore.pyqtSlot(result=str)
    def tone_get_json(self):
        try:
            return json.dumps(self.pool.reference.configuration())
        except Exception as e:
            self.logger.error(f"get_reference failed: {e}")
            return "{}"

    def close(self):
        self._closing = True
        with self._tone_state_lock:
            self._tone_pending = None
        for worker in (self._tone_thread, self._reference_thread):
            if worker is not None:
                worker.join()


class ESPARGOSIQApplication(ESPARGOSApplication):
    """
    ESPARGOS application whose sensing modality is raw synchronized IQ sampling.

    Provides board lifecycle and the IQ data path through :class:`.IQReceiver`
    (chunk clustering with completion callbacks, configuration fan-out,
    array-wide anchored time sync, reference tone, fine calibration). The
    pool's processing worker is started automatically, so cluster callbacks
    and any :class:`.IQBacklog` are live once the pool is up. Demos typically
    create an :class:`IQController` (once the pool exists, e.g. on
    ``initComplete``) and expose it to QML for the shared IQ drawer.
    """

    CONTROLLER_MODE = "iq"
    SENSOR_MODE = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # Ctrl+C must take the regular shutdown path, which returns the array
        # to WiFi mode. Python only notices the signal while it executes, hence
        # the idle timer.
        signal.signal(signal.SIGINT, lambda *_: PyQt6.QtCore.QMetaObject.invokeMethod(self, "quit", PyQt6.QtCore.Qt.ConnectionType.QueuedConnection))
        self._interrupt_timer = PyQt6.QtCore.QTimer(self)
        self._interrupt_timer.timeout.connect(lambda: None)
        self._interrupt_timer.start(200)

    def _create_receiver(self, owner) -> IQReceiver:
        self.request_mode(owner)
        owner.configure(mode="iq_rx")
        return owner.iq_rx

    def _calibration_message(self):
        controller = getattr(self, "iqcontrol", None)
        return "Synchronizing receivers and measuring the reference…" if controller is not None and controller.referenceBusy else ""

    def _calibrate_pool(self, calibrate: bool, additional_calibrate_args: dict) -> bool:
        # IQ synchronization includes calibration. The demo starts that
        # operation through the same controller used by the Sync button.
        self.pool.start_processing()
        return True

    def create_iq_controller(self, sync_operation=None, config_operation=None) -> IQController:
        """Create the QML adapter for this application's pool."""
        controller = IQController(self.pool, logger=self.logger, parent=self, sync_operation=sync_operation, config_operation=config_operation)
        controller.referenceBusyChanged.connect(self.progressChanged.emit)
        return controller

    def onAboutToQuit(self):
        if hasattr(self, "pool"):
            controller = getattr(self, "iqcontrol", None)
            if controller is not None:
                controller.close()
            # No callback may outlive the Qt objects it updates. The common
            # application teardown stops the transport, but IQ applications
            # also own a separate cluster-processing worker.
            self.pool.stop_processing()
            # Hand the array back to WiFi/CSI mode on exit (the firmware
            # force-disables a running reference tone on that transition).
            try:
                self._restore_wifi_mode()
            except Exception as error:
                self.logger.warning("Could not restore WiFi mode: %s", error)
        super().onAboutToQuit()

    def _restore_wifi_mode(self):
        from demos.wifi.common.application import ESPARGOSWiFiApplication

        ESPARGOSWiFiApplication.request_mode(self.pool)
