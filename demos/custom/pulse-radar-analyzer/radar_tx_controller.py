"""Reuse the IQ demo editor while the radar owns hardware and calibration."""

import copy
import time
from types import SimpleNamespace
from pathlib import Path
from demos.custom.common.iq_calibration import DAC_RATE_HZ
from demos.custom.common.iq_tx_waveform import load_iq
from radar_scan import SCAN_DWELL_SECONDS, ScanBoundary, ScanGridMismatch, scan_direction, scan_points
from radar_waveform import prepare_beam, prepare_source, pulse_timing, source_sample_counts
from espargos.iq.tx.waveforms import IQSamples
import numpy as np
from PyQt6.QtCore import QTimer, pyqtSlot
from demos.custom.common.iq_tx_controller import IQTxController


class RadarTxController(IQTxController):
    RF_KEYS = dict(frequency="frequency_mhz", gain_a="tx_gain_a", gain_b="tx_gain_b", bandwidth="tx_bandwidth", output="tx_output", calibration_method="tx_calibration", calibration_path="calibration_path")

    def __init__(self, radar):
        super().__init__(SimpleNamespace(hosts=[], names=[]), parent=radar)
        self.radar = radar
        self.data.update(authorized=True, connected=True, samples=radar._tx_settings["samples"], unlocked=True)
        for beam in self.data["beams"]:
            beam.update(type="lfm", start_mhz=-20, stop_mhz=20, duration_us=0.2, delay_samples=0, duration_samples=radar._tx_settings["chirp_frames"], amplitude=10 ** (radar._tx_settings["tx_gain_db"] / 20))
        az, el = np.radians([radar._tx_settings["tx_azimuth"], radar._tx_settings["tx_elevation"]])
        self.data["beams"][0].update(u=float(-np.sin(az) * np.cos(el)), v=float(np.sin(el)), squint=radar._tx_settings["tx_squint"])
        radar._tx_settings["beams"] = copy.deepcopy(self.data["beams"][:1])
        self.data["monitor_enabled"] = False
        self.data.update(scan_enabled=False, scan_bounds=[-30, 30, -10, 10], scan_point={}, scan_message="")
        self._scan_boundary = None
        self._scan_last_batch = None
        self._scan_points = []
        self._scan_index = self._scan_revision = 0
        self._scan_last_step = float("-inf")
        self._scan_transmitter = None
        self._scan_failed = False
        self._scan_retried_grid = False
        self._scan_retries = 0
        self._scan_inflight = False
        self.scan_timer = QTimer(self, interval=65)
        self.scan_timer.timeout.connect(self._scan_tick)
        self.poll.stop()
        radar.txStateChanged.connect(self.refresh_radar)
        self.refresh_radar()

    def refresh_radar(self):
        radar_tx = getattr(self.radar, "radar_tx", None)
        states = getattr(getattr(radar_tx, "session", None), "states", None)
        if isinstance(states, (list, tuple)) and states and radar_tx.selected:
            previous = len(self.data["beams"])
            self._set_beam_limit([states[bi] for bi in sorted({bi for bi, _ in radar_tx.selected})])
            for beam in self.data["beams"][previous:]:
                beam["type"] = "lfm"
        for key, target in self.RF_KEYS.items():
            self.data[key] = self.radar._tx_settings[target]
        config = self.radar._tx_settings
        rate, samples = config["fs_hz"], config["samples"]
        self.data["fs_hz"] = rate
        self.data["samples"] = samples
        self.data["sample_counts"] = list(source_sample_counts(rate))
        self.data["chirp_counts"] = [1 << i for i in range(samples.bit_length())]
        config["chirps_per_replay"] = max(n for n in self.data["chirp_counts"] if n <= max(1, config["chirps_per_replay"]))
        self.data["chirps_per_replay"] = config["chirps_per_replay"]
        edge_mhz = config["bandwidth_hz"] / 2e6
        for beam in self.data["beams"]:
            period, delay, duration = pulse_timing(beam, config, samples)
            beam.update(start_mhz=-edge_mhz, stop_mhz=edge_mhz, delay_samples=delay, duration_samples=duration, duration_us=duration / (rate / 1e6), delay_us=delay / (rate / 1e6))
            for key in ("offset_mhz", "first_mhz", "second_mhz"):
                beam[key] = min(rate / 2e6, max(-rate / 2e6, beam[key]))
        self.data["pulse_period"] = period
        self.radar._tx_settings["beams"] = copy.deepcopy(self.data["beams"][: self.data["count"]])
        self.data.update(playing=self.radar.txActive, exclusive=(self.radar.iqcontrol is not None and self.radar.iqcontrol.referenceBusy and not self.radar._tx_busy), message=self.radar.txStatus)
        self.changed.emit()
        if self.pending and not self.timer.isActive():
            self.timer.start()

    @pyqtSlot(int, str, "QVariant")
    def setBeam(self, index, key, value):
        if self.closing or self.data["exclusive"] or not 0 <= index < self.data["count"]:
            return
        if key in ("duration_samples", "delay_samples"):
            beam = self.data["beams"][index]
            beam[key] = int(value)
            self.refresh_radar()
            self._queue("waveform")
            return
        super().setBeam(index, key, value)
        if key == "amplitude":
            # Legacy digital gain is an alias for beam 1, never a second multiplier.
            if index == 0:
                self.radar._tx_settings["tx_gain_db"] = float(20 * np.log10(max(self.data["beams"][0]["amplitude"], 1e-6)))
        self.radar._tx_settings["beams"] = copy.deepcopy(self.data["beams"][: self.data["count"]])

    def preview_signature(self, index):
        config = self.radar._tx_settings
        return config["fs_hz"], config["chirps_per_replay"], self.data["count"]

    @pyqtSlot(str, "QVariant")
    def setSetting(self, key, value):
        if self.closing or self.data["exclusive"]:
            return
        if key in ("samples", "chirps_per_replay"):
            self.radar.setTxSetting(key, value)
            return
        super().setSetting(key, value)
        if key == "count":
            self.radar._tx_settings["beams"] = copy.deepcopy(self.data["beams"][: self.data["count"]])

    def preview_samples(self, index):
        beam = self.data["beams"][index]
        config = self.radar._tx_settings
        # Files are loaded by the worker; the plot never reads them on the Qt thread.
        samples = self.data["samples"]
        if beam["type"] == "file":
            cached = self.file_previews.get(index)
            data = cached[1] if cached and cached[0][:2] == (beam["file"], samples) else np.zeros(samples, complex)
            _, z = prepare_source(IQSamples(data), config, samples)
        else:
            _, z = prepare_beam(beam, config, samples)
        return z * beam["amplitude"] / self.data["count"]

    def _queue(self, *kinds):
        # The radar worker serializes RF/replay updates with RX calibration.
        self.pending.update(kinds)
        if self.data["busy"]:
            return
        if self.pending == {"steering"} and not self.radar.txBusy:
            self.timer.start(0)
        elif not self.timer.isActive():
            self.timer.start(45)

    @pyqtSlot(int, float, float)
    def steer(self, index, u, v):
        if self.closing or self.data["exclusive"] or self.data["scan_enabled"] or self._scan_inflight or not 0 <= index < self.data["count"] or not np.isfinite([u, v]).all():
            return
        norm = max(1.0, np.hypot(u, v))
        u, v = float(u / norm), float(v / norm)
        beam = self.data["beams"][index]
        if (u, v) == (beam["u"], beam["v"]):
            return
        beam.update(u=u, v=v)
        self._store_directions()
        if self.radar.txActive or self.radar._tx_busy:
            self._queue("steering")
        self.changed.emit()

    @pyqtSlot(bool)
    def setScanEnabled(self, enabled):
        if self.data["scan_enabled"] == enabled:
            return
        self.data["scan_enabled"] = enabled
        self._restart_scan()
        if enabled:
            self.scan_timer.start()
        else:
            self.scan_timer.stop()
        self.radar.txStateChanged.emit()

    @pyqtSlot(int, int)
    def setScanBound(self, index, angle):
        if not 0 <= index < 4:
            return
        bounds = self.data["scan_bounds"].copy()
        angle = min(90, max(-90, angle))
        bounds[index] = angle
        if index % 2:
            bounds[index - 1] = min(bounds[index - 1], angle)
        else:
            bounds[index + 1] = max(bounds[index + 1], angle)
        if bounds != self.data["scan_bounds"]:
            self.data["scan_bounds"] = bounds
            self._restart_scan()
            self.changed.emit()

    def _restart_scan(self):
        self._scan_points = scan_points(*self.data["scan_bounds"])
        self._scan_index = 0
        self._scan_revision += 1
        self._scan_transmitter = None
        self._scan_failed = False
        self._scan_retried_grid = False
        self._scan_retries = 0
        self._scan_boundary = self._scan_last_batch = None
        self.data.update(scan_point={}, scan_message="")
        self.pending.discard("steering")

    def observe_scan_capture(self, capture):
        radar = self.radar
        if not self.data["scan_enabled"] or not radar.txActive or radar.txBusy:
            return
        trigger = radar._display_config.get("trigger", {})
        now = time.monotonic()
        observed = self._scan_boundary
        if trigger.get("mode") == "accumulate" and observed and observed[:3] == (self._scan_revision, radar.radar_tx, trigger) and now - observed[-1] < 0.04:
            return
        boundary = ScanBoundary.from_capture(capture, trigger)
        if boundary is not None:
            self._scan_boundary = (self._scan_revision, radar.radar_tx, trigger, boundary, now)

    def _scan_status(self, message):
        if self.data["scan_message"] != message:
            self.data["scan_message"] = message
            self.changed.emit()

    def _scan_tick(self):
        radar = self.radar
        transmitter = radar.radar_tx
        if self._scan_failed or self.closing or radar._shutting_down or radar.txBusy or self.data["busy"] or self.pending or radar._live_tx_pending:
            return
        trigger = radar._display_config.get("trigger", {})
        if not radar.txActive:
            self._scan_status("Starts when TX is running.")
            return
        if trigger.get("mode") not in ("accumulate", "radar"):
            self._scan_status("Select Accumulate or Radar to scan.")
            return
        if self.data["beams"][0]["squint"]:
            self._scan_status("Turn off beam-squint correction for beam 1 to scan.")
            return
        if radar.iqcontrol.syncNeeded or not radar._tx_calibration_valid:
            self._scan_status("Run Sync + Calibration to scan.")
            return
        if self._scan_transmitter is transmitter and (len(self._scan_points) == 1 or time.monotonic() - self._scan_last_step < SCAN_DWELL_SECONDS):
            return
        observed = self._scan_boundary
        if observed is None or observed[:3] != (self._scan_revision, transmitter, trigger):
            self._scan_status("Waiting for a completed batch." if trigger["mode"] == "radar" else "Waiting for a completed accumulation.")
            return
        revision, _, _, boundary, received = observed
        if boundary.gap_chunks is None and not boundary.tail_chunks:
            self._scan_status("This Accumulate setting leaves no gap after the last summed samples.")
            return
        if boundary.gap_chunks is not None and observed == self._scan_last_batch:
            return
        window_seconds = boundary.interval * boundary.dac_per_chunk / DAC_RATE_HZ
        if time.monotonic() - received > max(1.0, window_seconds + 0.3):
            return
        point = self._scan_points[self._scan_index]
        if boundary.gap_chunks is not None:
            self._scan_last_batch = observed

        def apply():
            try:
                # Serialize with RX trigger writes, calibration and TX edits so
                # the receive schedule remains valid until the update applies.
                with radar.iqcontrol._reference_io_lock, radar._tx_lock:
                    if radar.radar_tx is transmitter and radar.txActive and not radar.txBusy and not radar._shutting_down and self._scan_revision == revision and radar._display_config.get("trigger") == trigger:
                        return transmitter.scan_step(boundary, point), None
            except Exception as error:
                return None, error
            return None, None

        def finish(result):
            self._scan_inflight = False
            sample, error = result
            if radar.radar_tx is not transmitter or radar._shutting_down:
                return
            if sample is not None:
                direction = scan_direction(point)
                self.data["beams"][0].update(direction)
                self._store_directions()
                if self._scan_revision == revision:
                    self._scan_transmitter = transmitter
                    self._scan_last_step = time.monotonic()
                    self._scan_retries = 0
                    self._scan_index = (self._scan_index + 1) % len(self._scan_points)
                    self.data["scan_point"] = {**direction, "azimuth": point[0], "elevation": point[1], "sample": sample}
                    self._scan_status("")
            elif self._scan_revision == revision:
                if error is not None:
                    if isinstance(error, ScanGridMismatch) and not self._scan_retried_grid:
                        self._scan_retried_grid = True
                        self._scan_boundary = None
                        self._scan_status("Synchronizing TX and RX for the scan…")
                        if self.data["scan_enabled"] and not radar.txBusy:
                            self.calibrate()
                        return
                    if self._scan_retries < 3 and (isinstance(error, TimeoutError) or str(error).endswith("steering update rejected (0x107)")):
                        self._scan_retries += 1
                        self._scan_boundary = None
                        self.data["scan_point"] = {}
                        self._scan_status("Retrying this direction at the next capture boundary…")
                        radar.logger.info("Scheduled steering will retry at the next boundary: %s", error)
                        return
                    self._scan_failed = True
                    self.data["scan_point"] = {}
                    self._scan_status(f"Scan paused: {error}")
                    radar.logger.warning("Scheduled beam steering failed: %s", error)
                elif boundary.gap_chunks is not None:
                    self._scan_status("Waiting for a Radar readout gap long enough to steer.")

        self._scan_inflight = True
        self._run(apply, finish)

    def _store_directions(self):
        beams = copy.deepcopy(self.data["beams"][: self.data["count"]])
        first = beams[0]
        u, v = first["u"], first["v"]
        azimuth = np.degrees(np.arctan2(u, np.sqrt(max(0, 1 - u * u - v * v))))
        elevation = np.degrees(np.arcsin(np.clip(v, -1, 1)))
        self.radar._tx_settings.update(beams=beams, tx_azimuth=-azimuth, tx_elevation=elevation, tx_squint=first["squint"])
        return beams

    def _apply_steering(self, beams, retry=True):
        radar = self.radar
        transmitter = radar.radar_tx

        def apply():
            try:
                with radar._tx_lock:
                    if radar.radar_tx is transmitter and radar.txActive and not radar.txBusy and not radar._shutting_down:
                        return transmitter.steer_live(beams), None
            except Exception as error:
                return True, error
            return True, None

        def finish(result):
            applied, error = result
            if radar.radar_tx is not transmitter or not radar.txActive or radar.txBusy or radar._shutting_down:
                return
            if not applied:
                radar._start_tx(live=True, steering_only=True)
            elif error:
                # The sensor can miss an immediate bank deadline (ESP_ERR_TIMEOUT).
                # Prefer newer cursor input, or resend once if this is the final pose.
                late = isinstance(error, TimeoutError) or str(error).endswith("steering update rejected (0x107)")
                if late and self.pending:
                    return
                if late and retry:
                    self._apply_steering(beams, retry=False)
                    return
                radar.logger.warning("Rapid beam steering failed: %s", error)
                radar._tx_status = f"Beam steering failed: {error}"
                radar.txStateChanged.emit()
            elif radar.txStatus.startswith("Beam steering failed:"):
                radar._tx_status = "ESPARGOS TX running."
                radar.txStateChanged.emit()

        self._run(apply, finish)

    @pyqtSlot()
    def flush(self):
        if not self.pending or self.closing or self.radar._shutting_down or self.data["busy"]:
            return
        if self.radar.txBusy:
            self.timer.start(45)
            return
        kinds, self.pending = self.pending, set()
        if kinds == {"steering"}:
            if self.radar.txActive and not self.radar._live_tx_pending:
                self._apply_steering(self._store_directions())
            return
        for key, target in self.RF_KEYS.items():
            self.radar._tx_settings[target] = self.data[key]
        beams = self._store_directions()
        self.radar._tx_settings["samples"] = self.data["samples"]
        first = self.data["beams"][0]
        self.radar._tx_settings["tx_gain_db"] = float(20 * np.log10(max(first["amplitude"], 1e-6)))
        files = [(i, b["file"]) for i, b in enumerate(beams) if b["type"] == "file" and b["file"]]
        if files and "waveform" in kinds:
            samples = self.data["samples"]

            def previews():
                result = {}
                for index, filename in files:
                    stat = Path(filename).stat()
                    key = (filename, samples, stat.st_mtime_ns, stat.st_size)
                    cached = self.file_previews.get(index)
                    if cached is None or cached[0] != key:
                        words = load_iq(filename, samples).astype(np.int32)
                        i, q = words & 1023, (words >> 10) & 1023
                        result[index] = (key, (np.where(i >= 512, i - 1024, i) + 1j * np.where(q >= 512, q - 1024, q)) / 511)
                return result

            def finished(result):
                self.file_previews.update(result)
                self.radar._queue_live_tx()

            self._run(previews, finished)
            return
        self.radar._queue_live_tx()

    def _done(self, callback, result, error):
        super()._done(callback, result, error)
        if error:
            # A file error must not disable the radar's beam editor.
            self.data.update(authorized=True, connected=True)
            self.radar._tx_status = str(error)
            self.radar.txStateChanged.emit()

    @pyqtSlot()
    def toggleTx(self):
        self.radar.stopTx() if self.radar.txActive else self.radar.startTx()

    @pyqtSlot()
    def calibrate(self):
        if self.radar.iqcontrol is not None:
            self.radar.iqcontrol.sync_async()

    @pyqtSlot(str)
    def calibrateGroup(self, group):
        if group in ("tx", "rx") and self.radar.iqcontrol is not None and not self.radar.txBusy:
            self.radar.iqcontrol.run_sync(lambda: self.radar._synchronize_radar(group))
