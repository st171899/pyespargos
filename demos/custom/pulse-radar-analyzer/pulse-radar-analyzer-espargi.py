#!/usr/bin/env python
"""Mixed ESPARGOS IQ TX/RX pulse radar. See README.md for sensor selection."""

import argparse
import copy
from contextlib import ExitStack
from fractions import Fraction
from functools import cached_property
from math import ceil, gcd
import os
import pathlib
import signal
import sys
import threading
import time
from types import SimpleNamespace

# pyespargos repository root (this demo lives three levels below the checkout)
repository_root = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(repository_root))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from demos.custom.common.application import CombinedArrayMixin

import numpy as np
from scipy import fft
import matplotlib.cm
import matplotlib.colors

import PyQt6.QtCore
import PyQt6.QtCharts

import espargos

from espargos import CHUNK_SAMPLES, DECIM_TO_FS, IQAccumCluster, SENSOR_COUNT
from espargos.iq.calibration.reciprocity_fit import DisconnectedLinks
from espargos import CalibrationError, IQCalibrationError
from espargos.iq.tx.control import _replay_preparation_failed
from demos.custom.common.iq_application import ESPARGOSIQApplication
from demos.custom.common.array_layout import radar_layout
from demos.custom.common.iq_waterfall import WaterfallImageProvider, power_db_row
from radar_tx import format_sensor, RadarTransmitter, configure_receivers, calibrate_radar_timing, reset_radar_boards, steady_radar_capture
from radar_transport import install_radar_transport
from beamforming import AZIMUTH_DEG, ELEVATION_DEG, planar_power, horizontal_power, horizontal_mean_power, range_angle_power
from clutter import RollingClutter, replay_sections
from doppler import DopplerHistory
from range_doppler import SampleRadar, minimal_replay, accumulation_layout, unbatched_accumulation_skip
from range_origin import range_origin, range_indices, replay_shift
from radar_batch import IQ_ACCUM_SKIP_LAST, RadarBatchGate, show_batch_message
from radar_worker import LatestMap
from radar_scan import scan_direction
from radar_receiver import install_radar_maintenance
from radar_rx_controller import RadarIQController
from radar_signal import resample_replay
from radar_signal import chirp_reference, correlate_chirp, local_geometry, matched_filter_peaks
from radar_waveform import DAC_RATE_HZ, TX_SAMPLE_RATES, reference_config, source_sample_counts

DISPLAY_SETTLE_SECONDS = 0.2
WATERFALL_HEIGHT = 300
ADC_FULL_SCALE = 512.0
DB_MIN, DB_MAX = -90.0, 0.0
DISPLAY_MODES = ("power", "phase", "time", "ping", "constellation", "angle", "radar", "doppler")
REPLAY_WINDOW_MODES = ("time", "ping", "angle", "radar")

PHASE_MAPPER = matplotlib.cm.ScalarMappable(norm=matplotlib.colors.Normalize(vmin=-np.pi, vmax=np.pi, clip=True), cmap="twilight")


def receive_chirp_reference(waveform, config, sample_rate_hz=80e6, *, received_replay=None):
    """Band-limit and resample the TX source reference onto the RX grid."""
    return chirp_reference(waveform, config, sample_rate_hz, config.get("reference_rate_hz", config.get("fs_hz", DAC_RATE_HZ)), bandlimited=True, received_replay=received_replay)


def rx_interval(config, rate):
    """Samples between pulse starts, expressed exactly on the RX clock."""
    tx_rate = config.get("reference_rate_hz", config.get("fs_hz", DAC_RATE_HZ))
    return Fraction(int(config["reference_period_samples"]) * round(rate), round(tx_rate))


class ReceiveReplay:
    """Share the active TX reference across RX plots and channels."""

    def __init__(self, waveform, config, rate):
        self.waveform, self.config, self.rate = waveform, dict(config), rate
        self.tx_rate = config.get("reference_rate_hz", config.get("fs_hz", DAC_RATE_HZ))

    @cached_property
    def samples(self):
        return resample_replay(self.waveform, self.tx_rate, self.rate)

    @cached_property
    def chirp(self):
        return receive_chirp_reference(self.waveform, self.config, self.rate, received_replay=self.samples)[0]

    @cached_property
    def interval(self):
        return rx_interval(self.config, self.rate)

    @cached_property
    def periodic(self):
        if self.config["waveform_type"] == "lfm":
            return self.samples[: self.interval.numerator]
        return minimal_replay(self.samples)

    @cached_property
    def normalized(self):
        return self.periodic / max(float(np.max(np.abs(self.periodic))), 1e-12)

    @cached_property
    def template(self):
        return fft.fft(self.chirp, n=len(self.periodic)).conj()


def receive_replay(backend):
    waveform = backend._tx_waveform
    config = backend._reference_ping_config()
    rate = getattr(backend, "_spectrum_sample_rate_hz", DAC_RATE_HZ)
    cached = getattr(backend, "_rx_replay_cache", None)
    if cached is None or cached.waveform is not waveform or cached.rate != rate or cached.config != config:
        cached = backend._rx_replay_cache = ReceiveReplay(waveform, config, rate)
    return cached


def pool_complex_to_width(z, w):
    """Reduce/expand a complex spectrum to w pixels by coherent averaging."""
    n = z.shape[-1]
    if w == n:
        return z
    if w < n:
        edges = (np.arange(w) * n) // w
        return np.add.reduceat(z, edges, axis=-1)
    return z[..., (np.arange(w) * n) // w]


def burst_relative_phase(windows, present, reference_id, fft_size, taper, corrections, width):
    """Average simultaneous cross spectra over one Radar acquisition."""
    cross = np.zeros((present.shape[1], fft_size), np.complex64)
    pairs = present & present[:, reference_id : reference_id + 1]
    for start in range(0, len(windows), 32):
        end = start + 32
        # Limit working memory for long bursts and zero-padded displays.
        spectra = fft.fftshift(fft.fft(np.asarray(windows[start:end]) * taper, n=fft_size, axis=-1), axes=-1)
        reference = spectra[:, reference_id : reference_id + 1]
        cross += np.sum(np.where(pairs[start:end, :, None], spectra * reference.conj(), 0), axis=0)
    cross *= corrections * corrections[reference_id].conj()
    return pool_complex_to_width(cross, width)[None], pairs.any(axis=0, keepdims=True)


def interval_waterfall_block(index, schedule, chunks):
    """Locate an FFT row relative to the firmware's scheduled burst start."""
    period, offset, length = schedule
    wrap = 1 << 24
    wire_index = index % wrap
    offset %= period
    if wire_index < offset:
        return None
    within_burst = (wire_index - offset) % period
    if within_burst >= length:
        return None
    slot = within_burst % chunks
    start = index - slot
    count = min(chunks, length - within_burst + slot, wrap - wire_index + slot)
    return start, slot, count


def complete_traces(block, chunks):
    """Concatenate lanes only when every consecutive chunk was received."""
    if chunks == 1:
        return {a: lanes[0] for a, lanes in block.items() if 0 in lanes}
    return {a: np.concatenate([lanes[i] for i in range(chunks)]) for a, lanes in block.items() if len(lanes) == chunks}


def spatial_samples(traces, geometry):
    """Arrange antenna traces on the physical grid, zero-filling unused cells."""
    samples = np.zeros((*traces.shape[:-2], *geometry.shape, traces.shape[-1]), dtype=np.complex64)
    valid = (geometry >= 0) & (geometry < traces.shape[-2])
    samples[..., valid, :] = traces[..., geometry[valid], :]
    return samples


def power_pixels(power, lower, upper, linear=False):
    """Apply the shared radar/Doppler color scale to normalized power."""
    upper = upper if upper > lower else lower + 1
    if linear:
        low, high = 10 ** (lower / 10), 10 ** (upper / 10)
        normalized = (power - low) / (high - low)
    else:
        normalized = (10 * np.log10(np.maximum(power, 1e-12)) - lower) / (upper - lower)
    return (matplotlib.colormaps["viridis"](np.clip(normalized, 0, 1)) * 255).astype(np.uint8)


def radar_reference_power(geometry, reference):
    rows = np.count_nonzero(geometry >= 0, axis=1).astype(np.float64)
    full_scale = max(float(np.sum(rows**2)) * ADC_FULL_SCALE**2, 1e-12)
    gain = 1.0 if reference is None else max(1e-12, float(np.vdot(reference, reference).real) * reference.size)
    return full_scale * gain


def publish_map(backend, pixels, doppler=False):
    """Publish one latest-frame texture; list signals serve Python diagnostics only."""
    name = "doppler" if doppler else "radar"
    provider = getattr(backend, "_" + name + "_image", None)
    signal = backend.dopplerMapChanged if doppler else backend.radarMapChanged
    if provider is not None:
        provider.set_frame(pixels)
        setattr(backend, "_" + name + "_frame", getattr(backend, "_" + name + "_frame") + 1)
        (backend.dopplerFrameChanged if doppler else backend.radarFrameChanged).emit()
        # No per-pixel QVariant serialization in the application UI.
        if backend.receivers(signal):
            signal.emit(pixels.reshape(-1).tolist())
    else:
        signal.emit(pixels.reshape(-1).tolist())


class EspargosPulseRadarAnalyzer(CombinedArrayMixin, ESPARGOSIQApplication):
    waterfallFrameReady = PyQt6.QtCore.pyqtSignal()
    displayModeChanged = PyQt6.QtCore.pyqtSignal()
    traceSampleCountChanged = PyQt6.QtCore.pyqtSignal()
    angleRangeChanged = PyQt6.QtCore.pyqtSignal()
    angleChanged = PyQt6.QtCore.pyqtSignal()
    boardSelectionChanged = PyQt6.QtCore.pyqtSignal()
    txOperationDone = PyQt6.QtCore.pyqtSignal(object)
    radarCalibrationDone = PyQt6.QtCore.pyqtSignal(object)
    txStateChanged = PyQt6.QtCore.pyqtSignal()
    dopplerMapChanged = PyQt6.QtCore.pyqtSignal(list)
    radarMapChanged = PyQt6.QtCore.pyqtSignal(list)
    radarFrameChanged = PyQt6.QtCore.pyqtSignal()
    dopplerFrameChanged = PyQt6.QtCore.pyqtSignal()
    radarConfigChanged = PyQt6.QtCore.pyqtSignal()
    radarStatusChanged = PyQt6.QtCore.pyqtSignal()
    captureStatusChanged = PyQt6.QtCore.pyqtSignal()

    PING_TX_DEFAULTS = {
        "chirp_frames": 16,
        "bandwidth_hz": 40e6,
        "fs_hz": 40e6,
        "samples": 256,
        "chirps_per_replay": 1,
        "tx_gain_db": 0,
    }

    DEFAULT_CONFIG = {
        **PING_TX_DEFAULTS,
        "display_mode": "power",
        "fft_size": 1024,
        "complete_only": False,
        "apply_calibration": True,
        "remove_los": False,
        "clutter_mode": "manual",
        "clutter_samples": 0,
        "delay_min": 0,
        "delay_max": None,
        "angle_range_bins": None,
        "radar_min_db": -50,
        "radar_max_db": 0,
        "radar_scale": "db",
        "doppler_observation_ms": 250,
        "velocity_min": -5.0,
        "velocity_max": 5.0,
    }

    clutterStatusChanged = PyQt6.QtCore.pyqtSignal()

    def __init__(self, argv):
        os.environ.setdefault("QT_QUICK_CONTROLS_STYLE", "Material")
        parser = argparse.ArgumentParser(description="ESPARGOS Demo: Pulse radar analyzer", add_help=False)
        parser.add_argument("--tx-sensors", nargs="+", default=[], metavar="BOARD[.ID]", help="TX board names or BOARD.ID firmware sensor IDs (0–7); others receive")
        parser.add_argument("--frequency-mhz", type=float, default=2400.0)
        parser.add_argument("--tx-gain-a", type=int, choices=range(8), default=0)
        parser.add_argument("--tx-gain-b", type=int, choices=range(8), default=0)
        parser.add_argument("--tx-bandwidth", type=int, choices=RadarTransmitter.RF_BANDWIDTHS, default=40)
        parser.add_argument("--tx-output", choices=("antenna_l", "antenna_r", "reference", "isolated"), default="antenna_r")
        parser.add_argument("--tx-azimuth", type=float, default=0.0)
        parser.add_argument("--tx-elevation", type=float, default=0.0)
        parser.add_argument("--tx-squint", action="store_true")
        parser.add_argument("--tx-calibration", choices=("monitor", "reciprocity"), default="reciprocity")
        parser.add_argument("--calibration-path", choices=("reference", "antenna_l", "antenna_r"), help="Reciprocity uses the TX antenna port by default, or antenna_r for non-antenna TX outputs")
        parser.add_argument("--timing-path", choices=("reference", "antenna_l", "antenna_r"), help="Range-zero path (uses the TX antenna on a reference-only setup by default)")
        super().__init__(argv, argparse_parent=parser)
        self._render_state_lock = threading.RLock()
        self.radar_tx = None
        self._active_ping_config = None
        self._tx_busy = False
        self._tx_worker = None
        self._shutting_down = False
        self._tx_calibrating = False
        self._calibrated_tx_setup = None
        self._tx_calibration_valid = False
        self._radar_timing = None
        self._timing_path_used = None
        self._tx_status = "Select transmit sensors, then apply and start."
        if self.args.calibration_path is None:
            self.args.calibration_path = "reference" if self.args.tx_calibration == "monitor" else self._reciprocity_antenna_path(self.args.tx_output)
        self._tx_settings = {key: getattr(self.args, key) for key in ("frequency_mhz", "tx_gain_a", "tx_gain_b", "tx_bandwidth", "tx_output", "tx_azimuth", "tx_elevation", "tx_squint", "tx_calibration", "calibration_path", "timing_path")}
        self._tx_settings.update({key: self.get_initial_config("app", key) for key in self.PING_TX_DEFAULTS})
        configured_bandwidth = self.get_explicit_initial_config("app", "bandwidth_hz")
        if self.get_explicit_initial_config("app", "fs_hz") is None and configured_bandwidth in TX_SAMPLE_RATES:
            self._tx_settings["fs_hz"] = configured_bandwidth
        self._tx_settings["tx_sensors"] = list(self.args.tx_sensors)
        rate, samples = self._tx_settings["fs_hz"], self._tx_settings["samples"]
        bandwidth = rate if configured_bandwidth is None else float(configured_bandwidth)
        if not np.isfinite(bandwidth) or bandwidth <= 0:
            raise ValueError("TX chirp bandwidth must be positive and finite")
        self._tx_settings["bandwidth_hz"] = min(bandwidth, rate)
        counts = source_sample_counts(rate)
        if not isinstance(samples, int) or samples < source_sample_counts(TX_SAMPLE_RATES[-1])[0] or samples > source_sample_counts(TX_SAMPLE_RATES[0])[-1] or samples & (samples - 1):
            raise ValueError("TX replay length must be a supported power-of-two sample count")
        samples = min(counts[-1], max(counts[0], samples))
        self._tx_settings["samples"] = samples
        legacy_count = self.get_explicit_initial_config("app", "pings_per_256")
        if legacy_count is not None and self.get_explicit_initial_config("app", "chirps_per_replay") is None:
            self._tx_settings["chirps_per_replay"] = int(legacy_count) * max(1, samples // CHUNK_SAMPLES)
        self._live_tx_pending = False
        self._live_tx_timer = PyQt6.QtCore.QTimer(self)
        self._live_tx_timer.setSingleShot(True)
        self._live_tx_timer.setInterval(45)
        self._live_tx_timer.timeout.connect(self._apply_live_tx)
        from radar_tx_controller import RadarTxController
        from demos.custom.common.iq_tx_plot import IQTxPlot
        from PyQt6.QtQml import qmlRegisterType

        qmlRegisterType(IQTxPlot, "ESPARGOS.Tx", 1, 0, "IQTxPlot")
        self.txOperationDone.connect(self._finish_tx_operation)
        self.radarCalibrationDone.connect(self._finish_radar_calibration)
        self.txStateChanged.connect(self.radarConfigChanged.emit)
        self.txStateChanged.connect(self.traceSampleCountChanged.emit)
        self.displayModeChanged.connect(self.traceSampleCountChanged.emit)
        self.traceSampleCountChanged.connect(self.angleRangeChanged.emit)

        self.iqcontrol = None  # IQController QML adapter, created once the pool is up
        self.txcontrol = RadarTxController(self)
        self.active_board = 0
        boards = self.get_initial_config("combined-array", "boards") or self.get_initial_config("boards", default={})
        self._channel_capacity = max(8, 8 * len(boards))
        # clusters delivered by the pool's processing worker, drained by the
        # render thread (bounded so a stalled render cannot grow it unboundedly)
        self._pending_lock = threading.Lock()
        self._pending_clusters = []
        self._display_config = {}
        self._display_schedule = None
        self._display_epoch = None
        self._display_epoch_time = -1.0
        mode = self.get_initial_config("app", "display_mode")
        self.display_mode = mode if mode in DISPLAY_MODES else "power"
        self.fft_size = int(self.get_initial_config("app", "fft_size"))
        self.complete_only = bool(self.get_initial_config("app", "complete_only"))
        self.display_width = CHUNK_SAMPLES
        self._win = np.hanning(self.fft_size).astype(np.float32)
        self._fft_scale = max(float(np.sum(self._win)) * ADC_FULL_SCALE, 1.0)
        self.block_acc = {}  # block_id -> {antid: {slot: iq}}
        self.last_display_block = -1
        self.block_time = {}  # block_id -> last-update monotonic time (stale eviction)
        self.rows_rendered = [0] * self._channel_capacity
        self.render_running = False
        self._first_sets_logged = False
        self._sample_window_lock = threading.Lock()
        self._sample_windows = [np.zeros(self.fft_size, dtype=np.complex64) for _ in range(self._channel_capacity)]
        self._sample_window_plot_length = self.fft_size
        self._sample_window_present = [False] * self._channel_capacity
        self._sample_window_generation = 0
        self._sample_window_cyclic = False
        self._time_trace_consumed = [-1] * self._channel_capacity
        self._constellation_consumed = [-1] * self._channel_capacity
        self._spectrum_sample_rate_hz = DECIM_TO_FS[1]
        self._spectrum_center_hz = 2400e6
        self._startup_abort_seconds = 20.0
        self._startup_abort_timer = PyQt6.QtCore.QTimer(self)
        self._startup_abort_timer.setSingleShot(True)
        self._startup_abort_timer.timeout.connect(self._abort_if_stuck)
        self._tx_lock = threading.Lock()
        self._tx_waveform = None
        self._angle_estimate_deg = float("nan")
        self._elevation_estimate_deg = float("nan")
        self._angle_spectrum = np.zeros(361, dtype=np.float32)
        self._angle_status = "Run IQ calibration to estimate angle."
        self._radar_status = "Waiting for IQ samples."
        self._radar_angle_size = 256
        self._radar_delay_size = 256
        self._maps = LatestMap()
        self._radar_last_render_time = 0.0
        self._clutter_history = {}
        self._capture_beam = None
        self._frame_beam = {}
        self._manual_beams = set()
        self._sample_radar = SampleRadar(1024, offload=True)
        self._radar_batch_gate = RadarBatchGate(allow_partial_array=True, allow_partial_single=True)
        self._radar_capture_meta = {}
        self._accumulation_status = ""
        self._doppler_velocity = np.zeros(0)
        self._doppler_last_render = 0.0
        self._doppler_dirty = True
        self._doppler_rejection = None
        self._clutter_lock = threading.Lock()
        self._automatic_clutter = RollingClutter()
        self._clutter_mode = str(self.appconfig.get("clutter_mode") or "manual")
        self._clutter_samples = max(0, int(self.appconfig.get("clutter_samples") or 0))
        self._remove_los = False
        self._clutter_calibrating = False
        self._clutter_calibrated = False
        self._clutter_collected_blocks = 0
        self._clutter_target_blocks = 200
        self._clutter_buffer = {}
        self._clutter_reference = {}
        self._clutter_status_text = "Clutter removal: Inactive"

        self._radar_image = WaterfallImageProvider(256, 256)
        self._doppler_image = WaterfallImageProvider(256, 256)
        self._radar_frame = self._doppler_frame = 0
        self.engine.addImageProvider("radarmap", self._radar_image)
        self.engine.addImageProvider("dopplermap", self._doppler_image)
        self.providers = [WaterfallImageProvider(CHUNK_SAMPLES, WATERFALL_HEIGHT) for _ in range(self._channel_capacity)]
        for antid in range(self._channel_capacity):
            self.engine.addImageProvider(f"display{antid}", self.providers[antid])

        self.appConfigChanged.connect(self._on_app_config_changed)
        self.remove_los = bool(self.appconfig.get("remove_los"))

    def _make_pool(self, *, layout=None, hosts=None):
        layout, hosts = radar_layout(layout, hosts)
        return super()._make_pool(layout=layout, hosts=hosts)

    def _prepare_pool_init(self, additional_calibrate_args):
        additional_calibrate_args = super()._prepare_pool_init(additional_calibrate_args)
        if self.args.timing_path is None:
            external_reference = any(group.reference_controller is not None for group in self.pool.clock_groups)
            self.args.timing_path = self._reciprocity_antenna_path(self.args.tx_output) if external_reference else "reference"
            self._tx_settings["timing_path"] = self.args.timing_path
        install_radar_transport(self.pool)
        return additional_calibrate_args

    def _create_receiver(self, owner):
        try:
            self.request_mode(owner)
            self.radar_tx = RadarTransmitter(owner, self.args)
            with steady_radar_capture(owner):
                self.radar_tx.configure()
            receiver = owner.iq_rx
            install_radar_maintenance(receiver, self._local_capture_mode)
            return receiver
        except Exception:
            self._restore_wifi_mode()
            raise

    def _array_groups(self):
        pool = getattr(self, "pool", None)
        return {name: {"boards": tuple(sorted({pool.hosts.index(a.host) for a in aperture.sensors})), "indices": aperture.geometry.indices} for name, aperture in getattr(pool, "apertures", {}).items()}

    def _receive_boards(self):
        pool, tx = getattr(self, "pool", None), getattr(self, "radar_tx", None)
        if pool is not None and tx is not None and getattr(self, "display_mode", "") in ("angle", "radar", "doppler"):
            return tuple(b for b in range(len(pool.boards)) if tx.receivers(b))
        return (getattr(self, "active_board", 0),)

    def _channel_identity(self, channel):
        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        return boards[channel // 8], channel % 8

    def _processing_channels(self):
        return 8 * len(EspargosPulseRadarAnalyzer._receive_boards(self))

    def _rx_sensor_ids(self):
        tx = getattr(self, "radar_tx", None)
        return tuple(i * 8 + a for i, b in enumerate(EspargosPulseRadarAnalyzer._receive_boards(self)) for a in (tx.receivers(b) if tx else range(8)))

    @PyQt6.QtCore.pyqtProperty("QVariantList", notify=boardSelectionChanged)
    def rxSensorLabels(self):
        boards = getattr(getattr(self, "pool", None), "boards", ())
        board = getattr(self, "active_board", 0)
        if not 0 <= board < len(boards):
            return []
        return [format_sensor(boards[board], antid) for antid in range(SENSOR_COUNT)]

    @PyQt6.QtCore.pyqtProperty("QVariantList", notify=boardSelectionChanged)
    def apertureGroups(self):
        return [{"name": name, "boards": [self.pool.names[b] for b in g["boards"]], "antennas": len(g["boards"]) * 8} for name, g in EspargosPulseRadarAnalyzer._array_groups(self).items()]

    @PyQt6.QtCore.pyqtProperty("QVariantList", notify=txStateChanged)
    def boardRoleLabels(self):
        if not hasattr(self, "pool"):
            return []
        tx = getattr(self, "radar_tx", None)
        labels = []
        for b, name in enumerate(self.pool.names):
            rx = len(tx.receivers(b)) if tx else 8
            role = "RX" if rx == 8 else "TX" if rx == 0 else f"TX {8-rx} / RX {rx}"
            labels.append(f"{name} · {role} · {self.pool.hosts[b]}")
        return labels

    @PyQt6.QtCore.pyqtSlot(str, bool)
    def setTxGroup(self, name, selected):
        if self.txBusy or name not in EspargosPulseRadarAnalyzer._array_groups(self):
            return
        tokens = set(self._tx_settings["tx_sensors"])
        members = {f"{self.pool.names[b]}.{a}" for b in EspargosPulseRadarAnalyzer._array_groups(self)[name]["boards"] for a in range(8)}
        tokens = members if selected else tokens - members
        self._tx_settings["tx_sensors"] = sorted(tokens)
        self.txStateChanged.emit()

    def _ensure_receive_board(self):
        tx = getattr(self, "radar_tx", None)
        if tx is not None and hasattr(self, "pool") and not tx.receivers(self.active_board):
            for board in range(len(self.pool.boards)):
                if tx.receivers(board):
                    self.set_active_board(board)
                    break

    def _clear_receive_selection(self):
        with self._render_state_lock:
            self._maps.clear()
            self._radar_last_valid_frame = None
            self._radar_batch_quality = None
            self._accumulation_status = ""
            self._clutter_history.clear()
            self._sample_radar.clear()
            self._radar_capture_meta.clear()
            self._doppler_dirty = True
            self._display_epoch = None
            self._display_epoch_time = -1.0
            self.block_acc.clear()
            self.block_time.clear()
            self.last_display_block = -1
            if hasattr(self, "_radar_batch_gate"):
                self._radar_batch_gate.reset()
            with self._pending_lock:
                self._pending_clusters.clear()
            self._reset_clutter()

    def _reference_ping_config(self):
        return self._active_ping_config or reference_config(self._tx_settings)

    # ---- configuration ----

    def _on_app_config_changed(self, newcfg):
        if hasattr(self, "_maps"):
            self._maps.clear()
        if "display_mode" in newcfg:
            self._set_display_mode(str(newcfg["display_mode"]))
        if "fft_size" in newcfg:
            self._set_fft_size(int(newcfg["fft_size"]))
        if "complete_only" in newcfg:
            self.complete_only = bool(newcfg["complete_only"])
        if "clutter_mode" in newcfg:
            mode = str(newcfg["clutter_mode"])
            if mode in ("manual", "automatic", "zero_doppler") and mode != self._clutter_mode:
                self._clutter_mode = mode
                self._reset_clutter()
        if "remove_los" in newcfg:
            self.remove_los = bool(newcfg["remove_los"])
        if "clutter_samples" in newcfg:
            with self._render_state_lock:
                samples = max(0, int(newcfg["clutter_samples"] or 0))
                if samples != self._clutter_samples:
                    self._clutter_samples = samples
                    self._reset_clutter()
        if "apply_calibration" in newcfg:
            if self.iqcontrol is not None:
                self.iqcontrol.set_apply_calibration(bool(newcfg["apply_calibration"]))
        if "angle_range_bins" in newcfg:
            self._angle_range_updated()
        if any(key in newcfg for key in ("delay_min", "delay_max", "radar_min_db", "radar_max_db", "radar_scale", "velocity_min", "velocity_max", "doppler_observation_ms")):
            self._doppler_dirty = True
            self.radarConfigChanged.emit()

    def _on_iq_calibration_changed(self):
        self._maps.clear()
        self._clutter_history.clear()
        if hasattr(self, "_sample_radar"):
            self._sample_radar.clear()
            self._doppler_rejection = None
            self._doppler_dirty = True
        self.block_acc.clear()
        self.block_time.clear()
        self.last_display_block = -1
        self._display_epoch = None
        with self._pending_lock:
            self._pending_clusters.clear()
        if self.iqcontrol is not None and not self.iqcontrol.syncNeeded:
            self._angle_status = "IQ calibration complete. Angle estimate is updating."
        else:
            self._angle_status = "IQ calibration is unavailable or no longer valid. Run Sync + Calibration."
        self.angleChanged.emit()

    def _set_display_mode(self, mode):
        with self._render_state_lock:
            mode = mode if mode in DISPLAY_MODES else "power"
            if mode != self.display_mode:
                self._clutter_history.clear()
                if hasattr(self, "_sample_radar"):
                    self._sample_radar.clear()
                    self._doppler_rejection = None
                    self._doppler_dirty = True
                self._doppler_velocity = np.zeros(0)
                self.display_mode = mode
                self._clear_receive_selection()
                if self.iqcontrol is not None:
                    self.iqcontrol.get_config_json()
                self.block_acc.clear()
                self.block_time.clear()
                self.last_display_block = -1
                for p in self.providers:
                    p.clear()
                if mode in ("time", "ping", "constellation", "angle", "radar"):
                    self._publish_sample_windows({})
                self.waterfallFrameReady.emit()
                self.displayModeChanged.emit()
                self.radarConfigChanged.emit()

    @property
    def remove_los(self):
        return getattr(self, "_remove_los", bool(self.appconfig.get("remove_los")))

    @remove_los.setter
    def remove_los(self, enabled):
        enabled = bool(enabled)
        if enabled != getattr(self, "_remove_los", False):
            self._remove_los = enabled
            self._reset_clutter()

    @PyQt6.QtCore.pyqtProperty(str, notify=clutterStatusChanged)
    def clutterMode(self):
        return self._clutter_mode

    def _reset_clutter(self):
        """Never carry a background between boards, modes, or RX/TX epochs."""
        self._maps.clear()
        with self._clutter_lock:
            self._automatic_clutter.clear()
            self._clutter_calibrating = False
            self._clutter_calibrated = False
            self._clutter_collected_blocks = 0
            self._clutter_buffer = {}
            self._manual_beams.clear()
            self._clutter_reference = {}
            self._clutter_status_text = (
                "Clutter removal: Inactive"
                if not self._remove_los
                else (
                    "Automatic clutter: 16 chunks / 0.4 s; waiting for IQ"
                    if self._clutter_mode == "automatic"
                    else "Zero Doppler: subtract the mean at each replay phase" if self._clutter_mode == "zero_doppler" else "Manual clutter: press Calibrate Clutter"
                )
            )
        if hasattr(self, "_clutter_history"):
            self._clutter_history.clear()
            if hasattr(self, "_sample_radar"):
                self._sample_radar.clear()
                self._doppler_rejection = None
                self._doppler_dirty = True
        # Buffered display chunks may already contain automatic residuals.
        self.block_acc.clear()
        self.block_time.clear()
        self.last_display_block = -1
        self.clutterStatusChanged.emit()

    @PyQt6.QtCore.pyqtProperty(str, notify=clutterStatusChanged)
    def clutterStatusText(self):
        with self._clutter_lock:
            return self._clutter_status_text

    @PyQt6.QtCore.pyqtSlot()
    def calibrateClutter(self):
        """Learn a fixed background, separately for every direction of a scan."""
        self._clutter_mode = "manual"
        self._remove_los = True
        self._reset_clutter()
        with self._clutter_lock:
            self._clutter_calibrating = True
            self._clutter_buffer.clear()
            if self.txcontrol.data["scan_enabled"]:
                self._manual_beams = set(self.txcontrol._scan_points)
            self._clutter_status_text = "Calibrating clutter..."
        if hasattr(self, "appconfig"):
            self.appconfig.set({"remove_los": True, "clutter_mode": "manual"})
        self.clutterStatusChanged.emit()

    def _angle_geometry(self):
        """Physical grid mapped to unique channels in the selected aperture."""
        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        groups = EspargosPulseRadarAnalyzer._array_groups(self)
        group = next((g for g in groups.values() if set(boards) <= set(g["boards"])), None) if boards else None
        if groups and group is None:
            raise ValueError("RX antennas span separate apertures. Apply TX roles leaving one physical RX aperture.")
        # Legacy combined-array files describe one aperture directly.
        if not groups and len(boards) > 1:
            indices = getattr(getattr(self, "pool", None), "indexing_matrix", None)
            if indices is not None:
                group = {"indices": indices}
        if group:
            grid = np.full(group["indices"].shape, -1, dtype=int)
            selected = set(self._rx_sensor_ids())
            for cell in np.ndindex(grid.shape):
                b, local = divmod(int(group["indices"][cell]), 8)
                if b not in boards:
                    continue
                for a in range(8):
                    if self.pool.boards[b].revision.sensor_index_to_row_col(a) == divmod(local, 4):
                        channel = boards.index(b) * 8 + a
                        if channel in selected:
                            grid[cell] = channel
            return grid
        if not hasattr(self, "pool") or not boards or not 0 <= boards[0] < len(self.pool.boards):
            return np.full((2, 4), -1, dtype=int)
        if len(boards) > 1:
            raise ValueError("Joint RX requires a configured aperture group")
        return local_geometry(self.pool.boards[boards[0]].revision, self._rx_sensor_ids())

    def _clutter_grid(self, period):
        """Fit a fixed map into a whole number of true TX repeat intervals."""
        size = self._clutter_samples or period
        if self._clutter_mode == "zero_doppler":
            size = period
        cycle = ((size + period - 1) // period) * period
        return cycle, size, gcd(period, CHUNK_SAMPLES, size)

    def _collect_clutter_snapshot(self, sections, expected, required_sections):
        """Learn independent manual templates for the observed replay phases."""
        with self._clutter_lock:
            if not self._clutter_calibrating:
                return
            beam = self._capture_beam
            if self._manual_beams and beam not in self._manual_beams:
                return
            buffer = self._clutter_buffer.setdefault(beam, {})
            for phase, rows in sections.items():
                frame = np.stack([rows[a].mean(axis=0) for a in expected])
                total, count = buffer.get(phase, (None, 0))
                if total is None:
                    total = frame.astype(np.complex128)
                else:
                    total += frame
                buffer[phase] = total, count + 1
            self._clutter_collected_blocks += 1
            if self._manual_beams and (len(self._manual_beams) > 1 or self._clutter_reference):
                return  # Finalize after the last sample of this dwell.
            if self._clutter_collected_blocks < self._clutter_target_blocks:
                return
            if len(buffer) < required_sections:
                status = "Clutter calibration waiting for the rest of the map"
                if self._clutter_status_text == status:
                    return
                self._clutter_status_text = status
            else:
                self._finish_clutter_beam(beam, expected)
        self.clutterStatusChanged.emit()

    def _finish_clutter_beam(self, beam, expected):
        buffer = self._clutter_buffer.pop(beam)
        self._clutter_reference[beam] = {phase: dict(zip(expected, (total / count).astype(np.complex64))) for phase, (total, count) in buffer.items()}
        self._manual_beams.discard(beam)
        if self._manual_beams:
            self._clutter_status_text = f"Clutter calibration · {len(self._manual_beams)} directions remaining"
        else:
            self._clutter_calibrated = True
            self._clutter_calibrating = False
            self._clutter_status_text = "Clutter removal active"
            if len(self._clutter_reference) > 1:
                self._clutter_status_text += f" · {len(self._clutter_reference)} directions"

    def _change_capture_beam(self, beam, period):
        previous = self._capture_beam
        self._capture_beam = beam
        self._clutter_history.clear()
        if self._sample_radar.records:
            self._sample_radar.clear()
            self._sample_radar.channels = self._processing_channels()
        with self._clutter_lock:
            self._automatic_clutter.clear()
            if previous not in self._manual_beams:
                return
            _, size, width = self._clutter_grid(period)
            if len(self._clutter_buffer.get(previous, {})) < size // width:
                self._clutter_status_text = "Waiting for complete clutter coverage on the next pass"
            else:
                self._finish_clutter_beam(previous, self._rx_sensor_ids())
        self.clutterStatusChanged.emit()

    def _clean_chunk(self, index, traces, period, now, apply):
        """Update backgrounds on the source grid before any plot rotation."""
        if not self.remove_los or not traces:
            return traces
        mode = self._clutter_mode
        manual_learning = mode == "manual" and self._clutter_calibrating
        zero_doppler = mode == "zero_doppler" and self.display_mode in REPLAY_WINDOW_MODES
        subtract = apply and (mode == "automatic" or mode == "manual" and self._clutter_calibrated)
        if not (manual_learning or zero_doppler or subtract):
            return traces
        cycle, size, width = self._clutter_grid(period)
        lanes = {a: trace.reshape(-1, width) for a, trace in traces.items()}
        spans = dict(replay_sections(index * CHUNK_SAMPLES, CHUNK_SAMPLES, cycle, width, size))
        if not spans:
            return traces
        sections = {phase: {a: rows[span] for a, rows in lanes.items()} for phase, span in spans.items()}
        if manual_learning or zero_doppler:
            expected = self._rx_sensor_ids()
            if manual_learning and expected and all(a in traces for a in expected):
                self._collect_clutter_snapshot(sections, expected, size // width)
                subtract = apply and self._clutter_calibrated
            if zero_doppler and expected:
                missing = np.full(width, np.nan + 1j * np.nan, np.complex64)
                for phase, rows in sections.items():
                    history = self._clutter_history.get(phase)
                    if history is None:
                        history = self._clutter_history[phase] = DopplerHistory(int(self.appconfig.get("doppler_history") or 64), uniform=False)
                    history.append(index, np.stack([rows[a].mean(axis=0) if a in rows else missing for a in expected]), 1)
        if not subtract:
            return traces
        cleaned = {a: trace.copy() for a, trace in traces.items()}
        if mode == "automatic":
            with self._clutter_lock:
                first = not self._automatic_clutter.history
                for phase, rows in sections.items():
                    for a, residual in self._automatic_clutter.process(index, rows, now, phase=phase).items():
                        cleaned[a].reshape(-1, width)[spans[phase]] = residual
                self._clutter_status_text = "Automatic clutter active · 16 chunks / 0.4 s"
            if first:
                self.clutterStatusChanged.emit()
        else:
            with self._clutter_lock:
                for phase, span in spans.items():
                    for a, mean in self._clutter_reference.get(self._capture_beam, {}).get(phase, {}).items():
                        if a in cleaned:
                            cleaned[a].reshape(-1, width)[span] -= mean
        return cleaned

    def _subtract_zero_doppler(self, traces, start_chunk, period, backgrounds):
        """Remove the slow-time complex mean at each observed replay phase."""
        if start_chunk is None or not self.remove_los or self._clutter_mode != "zero_doppler":
            return traces
        antennas = self._rx_sensor_ids()
        width = gcd(period, CHUNK_SAMPLES)
        cleaned = {a: trace.copy() for a, trace in traces.items()}
        length = len(next(iter(traces.values())))
        for phase, span in replay_sections(start_chunk * CHUNK_SAMPLES, length, period, width):
            if phase not in backgrounds:
                history = self._clutter_history.get(phase)
                # One physical chunk can already contain multiple pulse periods.
                if history is not None and len(history.frames) >= 2:
                    backgrounds[phase] = dict(zip(antennas, history.mean_frame()))
                elif length >= 2 * period:
                    backgrounds[phase] = {a: trace.reshape(-1, width)[span].mean(axis=0) for a, trace in traces.items()}
                else:
                    backgrounds[phase] = {}
            for a, mean in backgrounds[phase].items():
                if a in cleaned:
                    cleaned[a].reshape(-1, width)[span] -= mean
        return cleaned

    @PyQt6.QtCore.pyqtProperty(int, notify=radarFrameChanged)
    def radarFrame(self):
        return self._radar_frame

    @PyQt6.QtCore.pyqtProperty(int, notify=dopplerFrameChanged)
    def dopplerFrame(self):
        return self._doppler_frame

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def dopplerMode(self):
        return self.display_mode == "doppler"

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def velocityMinimum(self):
        return float(self.appconfig.get("velocity_min") if self.appconfig.get("velocity_min") is not None else -5)

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def velocityMaximum(self):
        return max(float(np.nextafter(self.velocityMinimum, np.inf)), float(self.appconfig.get("velocity_max") if self.appconfig.get("velocity_max") is not None else 5))

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def dopplerDataMinimum(self):
        return float(self._doppler_velocity[0]) if self._doppler_velocity.size else -5.0

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def dopplerDataMaximum(self):
        return float(self._doppler_velocity[-1]) if self._doppler_velocity.size else 5.0

    @PyQt6.QtCore.pyqtSlot(float, bool)
    def setRadarVelocity(self, velocity, upper):
        if np.isfinite(velocity) and (velocity > self.velocityMinimum if upper else velocity < self.velocityMaximum):
            self.appconfig.set({"velocity_max" if upper else "velocity_min": float(velocity)})
            self._doppler_dirty = True
            self.radarConfigChanged.emit()

    @PyQt6.QtCore.pyqtSlot(float)
    def setDopplerVelocitySpan(self, span):
        if np.isfinite(span) and span > 0:
            self.appconfig.set({"velocity_min": -float(span), "velocity_max": float(span)})
            self._doppler_dirty = True
            self.radarConfigChanged.emit()

    def _render_doppler(self, *, new_radar_batch=False):
        now = time.monotonic()
        if not self._doppler_dirty or (not new_radar_batch and now - self._doppler_last_render < 1 / 25):
            return
        self._doppler_last_render = now
        self._doppler_dirty = False
        if self._tx_waveform is None:
            self._show_doppler_error("Start TX to measure range and Doppler.")
            return
        self._render_sample_radar()

    def _show_doppler_error(self, message):
        self._radar_status = message
        floor = np.empty((self.delaySize, self.angleSize, 4), np.uint8)
        floor[:] = (68, 1, 84, 255)
        self.radarConfigChanged.emit()
        self.radarStatusChanged.emit()
        publish_map(self, floor, True)

    def _render_sample_radar(self):
        if not self._sample_radar.records:
            # Keep the previous texture while the next observation fills.
            self._radar_status = getattr(self, "_doppler_rejection", None) or "Waiting for valid IQ."
            self.radarStatusChanged.emit()
            return
        rate, frequency = self._spectrum_sample_rate_hz, self._spectrum_center_hz
        try:
            # Preserve received-amplitude dBFS when the TX digital gain changes.
            # The matched filter uses waveform shape, not an inverse TX gain.
            reference = receive_replay(self).normalized
        except ValueError as error:
            self._show_doppler_error(str(error))
            return
        max_age = max(0.005, min(5.0, float(self._ping_config_value("doppler_observation_ms", 250)) / 1000))
        trigger = self._display_config.get("trigger", {})
        quality = getattr(self, "_radar_batch_quality", None) if trigger.get("mode") == "radar" else None
        range_only = quality is not None and not quality[1]
        if quality is not None:
            max_age = 0  # The gate supplies one observation, including its real gaps.
        aperture = self._sample_radar.aperture_seconds(rate, max_age)
        # One grid step no wider than the physical Fourier spacing is
        # sufficient; extra interpolation cannot improve velocity resolution.
        desired_step = espargos.constants.SPEED_OF_LIGHT / (2 * frequency * max(aperture, 1 / rate))
        wanted = int(np.ceil((self.velocityMaximum - self.velocityMinimum) / desired_step)) + 1
        bins = min(513, max(129, (1 << max(0, wanted - 2).bit_length()) + 1))
        velocity = np.linspace(self.velocityMinimum, self.velocityMaximum, bins)

        lo, hi = self._radar_delay_bounds()
        delays = range_indices(lo, hi, self.radarZeroSample, len(reference))
        suppress = not range_only and self.remove_los and self._clutter_mode == "zero_doppler"
        observation = copy.copy(self._sample_radar)
        observation.records = observation.records.copy()
        capture = quality[0] if quality is not None else self._accumulation_status

        def compute():
            try:
                return observation.maps(reference, rate, frequency, np.zeros(1) if range_only else velocity, delays, mode="bursts" if range_only else "coherent", window="hann", suppress=suppress, max_age=max_age)
            except ValueError as error:
                return error

        def publish(result):
            if isinstance(result, ValueError):
                self._show_doppler_error(str(result))
                return
            if result is None:
                return
            # Include one full-scale power contribution per configured RX antenna.
            rx_antennas = len(self._rx_sensor_ids())
            full_scale = max(1, rx_antennas) * ADC_FULL_SCALE**2
            values = result.power.T / full_scale
            if range_only:
                values = np.broadcast_to(values, (len(values), bins))
            pixels = power_pixels(values, self.radarMinDb, max(self.radarMinDb + 1, self.radarMaxDb), self.radarLinearScale)
            self._doppler_velocity = velocity
            self._radar_angle_size, self._radar_delay_size = bins, hi - lo
            dv = espargos.constants.SPEED_OF_LIGHT / (2 * frequency * max(result.coherent_s, 1 / rate))
            summary = capture or f"Arrived: {result.pulses} pulses"
            range_info = self._range_plot_info()
            aliases = observation.alias_spacing(rate, frequency, max_age)
            if quality is not None and quality[1]:
                pri = int(trigger["interval_chunks"]) * CHUNK_SAMPLES / rate
                aliases = espargos.constants.SPEED_OF_LIGHT / (2 * frequency * pri * quality[1])
            velocity_info = "Velocity unavailable" if range_only else f"Δv ≈ {dv:.4g} m/s"
            if not range_only and aliases is not None:
                velocity_info += f" · velocity aliases every {aliases:.4g} m/s"
            self._radar_status = f"{summary}\n{range_info} · {velocity_info}"
            self.radarConfigChanged.emit()
            self.radarStatusChanged.emit()
            self._radar_last_valid_frame = time.monotonic()
            publish_map(self, pixels, True)

        self._maps.offer(compute, publish)

    def _range_plot_info(self):
        rate = self._spectrum_sample_rate_hz
        alias = float(self._range_interval()) * espargos.constants.SPEED_OF_LIGHT / (2 * rate)
        config = self._reference_ping_config()
        if config["waveform_type"] != "lfm":
            return f"Range aliases every {alias:.4g} m"
        tx_args = getattr(getattr(self, "radar_tx", None), "args", None)
        rx_filter = self._display_config.get("filter_bw_mhz", 0) * 1e6
        tx_filter = getattr(tx_args, "tx_bandwidth", 0) * 1e6
        bandwidth = min(rate, float(config.get("bandwidth_hz", rate)), rx_filter or rate, tx_filter or rate)
        resolution = espargos.constants.SPEED_OF_LIGHT / (2 * max(bandwidth, 1))
        return f"ΔR ≈ {resolution:.4g} m · range aliases every {alias:.4g} m"

    def _render_radar_heatmap(self, traces, additional_snapshots=()):
        """Render available samples, using calibration and matched filtering when available."""
        corrected, calibration_ready = self._angle_corrected_traces(traces)

        if corrected is None or corrected.shape[0] < EspargosPulseRadarAnalyzer._processing_channels(self):
            self._report_replay_capture("Calibrated array matrix size invalid.")
            return

        # The calibration helper pads to fft_size; only received samples are
        # measurements. Do not put that padding into the delay axis or scale.
        sample_count = min((len(trace) for trace in traces.values() if len(trace)), default=CHUNK_SAMPLES)
        sample_count = min(sample_count, corrected.shape[1])
        if sample_count <= 0:
            return

        # Extract live configuration states dynamically
        angle = self.display_mode == "angle"
        s_min, s_max = self._angle_range_bounds(sample_count) if angle else self._radar_delay_bounds(sample_count)

        # The upper display cutoff may be cropped; use the physical period for wrapping.
        replay = receive_replay(self) if self._tx_waveform is not None else None
        period = min(sample_count, len(replay.periodic)) if replay is not None else sample_count
        indices = range_indices(s_min, s_max, getattr(self, "radarZeroSample", float("nan")), period)
        sliced_traces2d = corrected[:, indices]

        geometry = self._angle_geometry()
        row_count, column_count = geometry.shape
        if row_count == 0 or column_count == 0:
            return

        samples = spatial_samples(sliced_traces2d, geometry)
        snapshots = [samples]
        for snapshot in additional_snapshots:
            other, calibrated = self._angle_corrected_traces(snapshot)
            calibration_ready &= calibrated
            snapshots.append(spatial_samples(other[:, indices], geometry))

        reference = replay.chirp if replay is not None else None

        # RX steering scans candidate directions independently of the TX beam.
        # The shader expects uniform horizontal direction-cosine bins. The
        # actual RF wavelength matters: a raw FFT assumes d = wavelength/2.
        scan = horizontal_mean_power if additional_snapshots else horizontal_power
        inputs = np.stack(snapshots) if additional_snapshots else samples
        frequency = getattr(self, "_spectrum_center_hz", 2400e6)

        status = "" if calibration_ready else "RX uncalibrated"
        if self._tx_waveform is None:
            status = "TX inactive"
        if getattr(self, "_display_config", {}).get("trigger", {}).get("mode") == "radar":
            if not any(np.any(np.count_nonzero(np.isin(geometry, tuple(s)), axis=1) >= 2) for s in (traces, *additional_snapshots)):
                status = "Azimuth unavailable"
        self._queue_spatial_map(lambda: scan(inputs, frequency, espargos.constants.ANTENNA_SEPARATION), geometry, reference, status)

    def _queue_spatial_map(self, compute, geometry, reference, status):
        publish = self._publish_angle_range if self.display_mode == "angle" else self._publish_radar_heatmap
        quality = self._radar_batch_quality
        capture = quality[0] if quality is not None else self._accumulation_status
        beam = self._capture_beam

        def display(power):
            self._frame_beam = dict(scan_direction(beam), azimuth=beam[0], elevation=beam[1]) if beam is not None else {}
            publish(power, geometry, reference, status, capture)

        self._maps.offer(compute, display)

    @PyQt6.QtCore.pyqtProperty("QVariantMap", notify=radarFrameChanged)
    def frameBeam(self):
        return self._frame_beam

    @staticmethod
    def _range_angle_display_power(power_map, geometry, reference):
        return power_map.T / radar_reference_power(geometry, reference)

    def _publish_radar_heatmap(self, power_map, geometry, reference, status, capture):
        power = self._range_angle_display_power(power_map, geometry, reference)
        configured_min = self.appconfig.get("radar_min_db") if hasattr(self, "appconfig") else None
        configured_max = self.appconfig.get("radar_max_db") if hasattr(self, "appconfig") else None
        display_min_db = float(-50 if configured_min is None else configured_min)
        display_max_db = float(0 if configured_max is None else configured_max)
        linear = hasattr(self, "appconfig") and self.appconfig.get("radar_scale") == "linear"
        np_data = power_pixels(power, display_min_db, display_max_db, linear)

        # Expose the texture dimensions to QML.
        dimensions = (int(np_data.shape[1]), int(np_data.shape[0]))
        if dimensions != (self._radar_angle_size, self._radar_delay_size):
            self._radar_angle_size, self._radar_delay_size = dimensions
            self.radarConfigChanged.emit()

        if reference is not None:
            info = self._range_plot_info()
            if not np.isfinite(getattr(self, "radarZeroSample", np.nan)):
                info += " · Range zero uncalibrated"
            self._radar_status = "\n".join(filter(None, (capture, " · ".join(filter(None, (info, status))))))
        else:
            self._radar_status = "\n".join(filter(None, (capture, status)))
        self.radarStatusChanged.emit()

        self._radar_last_valid_frame = time.monotonic()
        publish_map(self, np_data)

    def _radar_delay_limit(self, sample_count=None):
        """Maximum exclusive range cutoff, in RX samples."""
        limit = ceil(self._range_interval())
        if sample_count is None and self.display_mode != "doppler":
            sample_count = self.traceSampleCount
        return limit if sample_count is None else min(int(sample_count), limit)

    def _radar_delay_bounds(self, sample_count=None):
        upper = self._radar_delay_limit(sample_count)
        configured_min = self.appconfig.get("delay_min")
        configured_max = self.appconfig.get("delay_max")
        delay_min = min(max(0, int(configured_min or 0)), max(0, upper - 1))
        delay_max = upper if configured_max is None else min(int(configured_max), upper)
        return delay_min, max(delay_min + 1, delay_max)

    def _angle_range_bounds(self, sample_count=None):
        upper = max(1, self._radar_delay_limit(sample_count))
        first, last = self.appconfig.get("angle_range_bins") or (0, upper - 1)
        first = min(max(0, int(first)), upper - 1)
        return first, min(max(first, int(last)), upper - 1) + 1

    def _angle_fine_corrected_traces(self, traces):
        """Apply the existing relative-phase calibration to all antenna traces."""
        corrected = []
        size = max(self.fft_size, max(map(len, traces.values()), default=0))
        calibration_ready = self.iqcontrol is not None
        for antid in range(EspargosPulseRadarAnalyzer._processing_channels(self)):
            source = np.asarray(traces.get(antid, np.zeros(0, dtype=np.complex64)), dtype=np.complex64).reshape(-1)
            trace = np.zeros(size, dtype=np.complex64)
            copy_count = min(trace.size, source.size)
            if copy_count:
                trace[:copy_count] = source[:copy_count]
            if self.iqcontrol is not None and antid in self._rx_sensor_ids():
                try:
                    correction = self.iqcontrol.cal_correction(*EspargosPulseRadarAnalyzer._channel_identity(self, antid), size)
                except Exception:
                    correction = None
                if correction is not None:
                    spectrum = np.fft.fftshift(np.fft.fft(trace))
                    trace = np.fft.ifft(np.fft.ifftshift(spectrum * correction)).astype(np.complex64)
                else:
                    calibration_ready = False
            corrected.append(trace)
        return np.asarray(corrected), calibration_ready

    def _angle_corrected_batch(self, rows):
        """Apply the same padded per-chunk calibration in bounded FFT batches."""
        channels = EspargosPulseRadarAnalyzer._processing_channels(self)
        corrections = {}
        if self.iqcontrol is not None:
            for antenna in self._rx_sensor_ids():
                try:
                    correction = self.iqcontrol.cal_correction(*EspargosPulseRadarAnalyzer._channel_identity(self, antenna), self.fft_size)
                except Exception:
                    correction = None
                if correction is not None:
                    corrections[antenna] = np.fft.ifftshift(correction)
        if corrections:
            antennas = sorted(corrections)
            factors = np.asarray([corrections[a] for a in antennas], np.complex64)
            corrected_channels = slice(None) if antennas == list(range(channels)) else antennas
        corrected = {}
        for start in range(0, len(rows), 32):
            block = rows[start : start + 32]
            values = np.zeros((len(block), channels, self.fft_size), np.complex64)
            for i, (_, traces) in enumerate(block):
                for antenna, trace in traces.items():
                    size = min(len(trace), self.fft_size)
                    values[i, antenna, :size] = trace[:size]
            if corrections:
                spectrum = fft.fft(values[:, corrected_channels], axis=-1, overwrite_x=True)
                spectrum *= factors
                values[:, corrected_channels] = fft.ifft(spectrum, axis=-1, overwrite_x=True)
            for i, (index, traces) in enumerate(block):
                corrected[index] = {a: values[i, a, : min(len(t), self.fft_size)].copy() for a, t in traces.items()}
        return corrected

    def _angle_corrected_traces(self, traces):
        return self._angle_fine_corrected_traces(traces)

    def _spatial_coverage_ready(self, traces):
        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        selected = self._rx_sensor_ids()
        if len(boards) == 1:
            return bool(selected) and set(selected).issubset(traces)
        return all(sum(a in traces for a in selected if a // 8 == i) >= min(6, sum(a // 8 == i for a in selected)) for i in range(len(boards)))

    def _update_angle_estimate(self, traces):
        # With TX off, estimate the direction of the incoming IQ directly.
        corrected, calibration_ready = self._angle_corrected_traces(traces)

        if not calibration_ready:
            self._angle_estimate_deg = float("nan")
            self._elevation_estimate_deg = float("nan")
            self._angle_status = "Run IQ calibration before estimating angle."
            self.angleChanged.emit()
            return
        if not EspargosPulseRadarAnalyzer._spatial_coverage_ready(self, traces):
            return

        geometry = self._angle_geometry()
        if np.count_nonzero(geometry >= 0) < 4:
            self._angle_estimate_deg = float("nan")
            self._elevation_estimate_deg = float("nan")
            self._angle_status = "Configured geometry has fewer than four active antennas."
            self.angleChanged.emit()
            return

        row_count, column_count = geometry.shape
        if row_count == 0 or column_count == 0 or self.fft_size <= 0:
            self._angle_status = "Configured antenna geometry is empty."
            self.angleChanged.emit()
            return
        sample_count = corrected.shape[1]
        if sample_count == 0:
            self._angle_status = "IQ sample window is empty."
            self.angleChanged.emit()
            return
        samples = spatial_samples(corrected, geometry)
        self._publish_angle_estimate(samples)

    def _publish_angle_range(self, power_map, geometry, reference, status, capture):
        power = self._range_angle_display_power(power_map, geometry, reference).max(axis=0)
        self._angle_spectrum_horizontal = True
        self._angle_spectrum = 10 * np.log10(np.maximum(power, 1e-12))
        peak = int(power.argmax())
        direction = 2 * peak / (len(power) - 1) - 1
        self._angle_estimate_deg = -float(np.rad2deg(np.arcsin(direction))) if power[peak] > 0 else float("nan")
        self._elevation_estimate_deg = float("nan")
        zero_status = "" if np.isfinite(self.radarZeroSample) else "Range zero uncalibrated"
        self._angle_status = " · ".join(filter(None, (capture, status, zero_status)))
        self.angleChanged.emit()

    def _publish_angle_estimate(self, samples):
        # Conventional delay-and-sum response (ATWC Lecture 4, Eqs. 4.1–4.2).
        # Evaluate the spatial DTFT directly at physical look directions.
        power_2d = planar_power(samples, self._spectrum_center_hz, espargos.constants.ANTENNA_SEPARATION)
        self._angle_spectrum_horizontal = False
        if np.max(power_2d) <= 1e-12:
            self._angle_estimate_deg = float("nan")
            self._elevation_estimate_deg = float("nan")
            self._angle_spectrum = np.empty(0, dtype=np.float32)
            self._angle_status = "Insufficient signal strength for angle estimation."
            self.angleChanged.emit()
            return

        peak_row, peak_column = np.unravel_index(int(np.argmax(power_2d)), power_2d.shape)
        # Public angles are positive screen-right; the library scan is +left.
        self._angle_estimate_deg = -float(AZIMUTH_DEG[peak_column])
        self._elevation_estimate_deg = float(ELEVATION_DEG[peak_row])

        # A physical azimuth cut at the estimated elevation. All chart values
        # and the angle readout use the same response and coordinate mapping.
        spectrum = power_2d[peak_row]
        self._angle_spectrum = (spectrum / np.max(spectrum)).astype(np.float32)
        quality = getattr(self, "_radar_batch_quality", None)
        self._angle_status = quality[0] if quality is not None else getattr(self, "_accumulation_status", "")
        self.angleChanged.emit()

    def _set_fft_size(self, n):
        if n == self.fft_size or n < CHUNK_SAMPLES or n % CHUNK_SAMPLES != 0:
            return
        self.fft_size = n
        self._win = np.hanning(n).astype(np.float32)
        self._fft_scale = max(float(np.sum(self._win)) * ADC_FULL_SCALE, 1.0)
        self.block_acc = {}
        self.last_display_block = -1
        self.block_time = {}
        for p in self.providers:
            p.clear()
        self._publish_sample_windows({})
        self.waterfallFrameReady.emit()
        self.traceSampleCountChanged.emit()

    def _ping_config_value(self, key, default):
        value = self.appconfig.get(key)
        return default if value is None else value

    def _matched_filter(self, iq, *, cyclic=False):
        """Return chirp correlation and pulse starts in RX-window coordinates."""
        if self._tx_waveform is None:
            return np.zeros(len(iq), dtype=np.complex64), np.zeros(len(iq), dtype=np.float32), []
        reference = receive_replay(self).chirp
        received = np.asarray(iq, dtype=np.complex64)
        if reference.size == 0 or received.size == 0:
            return np.zeros(received.size, dtype=np.complex64), np.zeros(received.size, dtype=np.float32), []
        correlation = correlate_chirp(received, reference, cyclic)
        plotted_correlation = np.abs(correlation).astype(np.float32)
        peaks = matched_filter_peaks(received, reference, correlation, cyclic=cyclic)
        return correlation, plotted_correlation, peaks

    def _angle_matched_trace(self, iq, reference=None, *, cyclic=False):
        """Return complex matched-filter output for the active chirp."""
        if self._tx_waveform is None:
            return np.asarray(iq, dtype=np.complex64)
        if reference is None:
            reference = receive_replay(self).chirp
        received = np.asarray(iq, dtype=np.complex64)
        if reference.size == 0 or received.size == 0:
            return received
        return correlate_chirp(received, reference, cyclic).astype(np.complex64, copy=False)

    @PyQt6.QtCore.pyqtProperty(PyQt6.QtCore.QObject, constant=True)
    def txController(self):
        return self.txcontrol

    def _queue_live_tx(self):
        if self.txActive or self._tx_busy:
            self._live_tx_pending = True
            self._live_tx_timer.start()
        self.txStateChanged.emit()

    def _apply_live_tx(self):
        if not self._live_tx_pending or self._shutting_down:
            return
        if self.txBusy or self.txcontrol.data["busy"]:
            self._live_tx_timer.start()
            return
        self._live_tx_pending = False
        if self.txActive:
            self._start_tx(live=True)

    @PyQt6.QtCore.pyqtProperty("QVariantMap", notify=txStateChanged)
    def txSettings(self):
        return self._tx_settings

    @PyQt6.QtCore.pyqtProperty("QVariantList", constant=True)
    def txRFBandwidths(self):
        return list(RadarTransmitter.RF_BANDWIDTHS)

    @PyQt6.QtCore.pyqtProperty("QVariantList", notify=txStateChanged)
    def txBoardNames(self):
        return list(self.pool.names) if hasattr(self, "pool") else []

    @PyQt6.QtCore.pyqtProperty(bool, notify=txStateChanged)
    def txBusy(self):
        return self._tx_busy or (self.iqcontrol is not None and self.iqcontrol.referenceBusy)

    @PyQt6.QtCore.pyqtProperty(str, notify=txStateChanged)
    def txStatus(self):
        return self._tx_status

    @PyQt6.QtCore.pyqtSlot(str, "QVariant")
    def setTxSetting(self, key, value):
        if (not self.txBusy or self._tx_busy) and key in self._tx_settings and key != "tx_sensors":
            integer_keys = {"tx_gain_a", "tx_gain_b", "tx_bandwidth", "chirp_frames", "chirps_per_replay", "samples"}
            if key in integer_keys:
                value = int(value)
            old_length = self._tx_settings["samples"]
            if key == "fs_hz":
                if value not in TX_SAMPLE_RATES:
                    return
                counts = source_sample_counts(value)
                self._tx_settings.update(bandwidth_hz=min(self._tx_settings["bandwidth_hz"], value), samples=min(counts[-1], max(counts[0], old_length)))
            if key == "bandwidth_hz":
                value = float(value)
                if not 0 < value <= self._tx_settings["fs_hz"]:
                    return
            if key == "samples" and value not in self.txcontrol.data["sample_counts"]:
                return
            if key == "chirps_per_replay" and value not in self.txcontrol.data["chirp_counts"]:
                return
            if key in ("tx_gain_a", "tx_gain_b") and not self.txcontrol.data["unlocked"]:
                value = min(2 if key == "tx_gain_a" else 0, max(0, value))
            previous = self._tx_settings[key]
            self._tx_settings[key] = value
            if key == "chirp_frames":
                self.txcontrol.data["beams"][0]["duration_samples"] = value
            if key == "tx_gain_db":
                for beam in self.txcontrol.data["beams"]:
                    beam["amplitude"] = 10 ** (float(value) / 20)
            if key == "tx_calibration" and value == "monitor":
                self._tx_settings["calibration_path"] = "reference"
            elif key == "tx_calibration" and previous == "monitor" and value == "reciprocity":
                self._tx_settings["calibration_path"] = self._reciprocity_antenna_path(self._tx_settings["tx_output"])
            if key in ("tx_azimuth", "tx_elevation"):
                az, el = np.radians([self._tx_settings["tx_azimuth"], self._tx_settings["tx_elevation"]])
                self.steerTx(float(-np.sin(az) * np.cos(el)), float(np.sin(el)))
                return
            if key == "tx_squint":
                self.txcontrol.data["beams"][0]["squint"] = bool(value)
                self._tx_settings["beams"] = copy.deepcopy(self.txcontrol.data["beams"][: self.txcontrol.data["count"]])
            if self._tx_settings["samples"] != old_length:
                self.txStateChanged.emit()
                self.txcontrol._queue("waveform")
                return
            self._queue_live_tx()

    @staticmethod
    def _reciprocity_antenna_path(output):
        return output if output in ("antenna_l", "antenna_r") else "antenna_r"

    @PyQt6.QtCore.pyqtSlot(float, float)
    def steerTx(self, u, v):
        self.txcontrol.steer(0, u, v)

    @PyQt6.QtCore.pyqtSlot(str, int, bool)
    def setTxSensor(self, board, antenna, selected):
        if self.txBusy or board not in self.txBoardNames:
            return
        tokens = set(self._tx_settings["tx_sensors"])
        for a in (range(8) if antenna == -1 else [antenna]):
            if not 0 <= a < 8:
                return
            token = f"{board}.{a}"
            if selected:
                tokens.add(token)
            else:
                tokens.discard(token)
        self._tx_settings["tx_sensors"] = sorted(tokens)
        self.txStateChanged.emit()

    def _retire_tx_calibration(self):
        self.pool.calibrations.forget(mode="iq_tx")
        self._calibrated_tx_setup = None
        self._tx_calibration_valid = False
        self._radar_timing = None

    @PyQt6.QtCore.pyqtSlot()
    def startTx(self):
        self._start_tx()

    def _start_tx(self, live=False, *, steering_only=False):
        if self._shutting_down or self._tx_busy or not self.ready:
            return
        if self.iqcontrol is None or self.iqcontrol.referenceBusy:
            self._tx_status = "Wait for IQ synchronization to finish."
            self.txStateChanged.emit()
            return
        settings = copy.deepcopy(self._tx_settings)
        if live and self.radar_tx is not None:
            # Role edits stay staged even when another control changes live.
            settings["tx_sensors"] = [f"{self.pool.names[b]}.{a}" for b, a in sorted(self.radar_tx.selected)]
        try:
            candidate = RadarTransmitter(self.pool, SimpleNamespace(**settings))
            if not candidate.antennas:
                raise ValueError("Select at least one TX sensor in the app sidebar")
            cfg = reference_config(settings)
            setup = candidate.calibration_setup
        except Exception as error:
            self._tx_status = str(error)
            self.txStateChanged.emit()
            return

        previous = self.radar_tx

        def start():
            if setup != self._calibrated_tx_setup:
                self._retire_tx_calibration()
            if not live:
                self._stop_ping_tx()
            else:
                previous.stop_scan()
            self.radar_tx = candidate
            gains = ("tx_gain_a", "tx_gain_b")
            if live and setup == previous.calibration_setup and all(settings[key] == getattr(previous.args, key) for key in gains):
                candidate.session = previous.session
            else:
                candidate.configure()
            reference = candidate.start()
            valid = setup == self._calibrated_tx_setup and candidate.calibration_valid()
            if steering_only and not valid:
                self._retire_tx_calibration()
            return reference, cfg, bool(valid)

        if not steering_only:
            if not self.iqcontrol._begin_reference():
                return
            self._tx_calibrating = True
        self._run_tx_operation(start, "Applying beam direction…" if steering_only else "Applying TX settings…")

    @PyQt6.QtCore.pyqtSlot()
    def stopTx(self):
        if self.iqcontrol is not None and not self._shutting_down and not self.txBusy:
            self._live_tx_pending = False
            self._live_tx_timer.stop()
            self._run_tx_operation(self._stop_ping_tx, "Stopping TX…")

    def _run_tx_operation(self, operation, status, *, failure=None):
        self._tx_busy = True
        self._tx_status = status
        self.txStateChanged.emit()

        def run():
            try:
                with self.iqcontrol._reference_io_lock:
                    result = operation()
            except Exception as error:
                self.logger.exception("Radar TX operation failed")
                try:
                    self._stop_ping_tx()
                except Exception as stop_error:
                    error = RuntimeError(f"{error}; could not confirm TX stop: {stop_error}")
                self.txOperationDone.emit((None, str(error)))
            else:
                self.txOperationDone.emit((result, failure))

        self._tx_worker = threading.Thread(target=run, name="radar-tx")
        self._tx_worker.start()

    def _finish_tx_operation(self, outcome):
        self._maps.clear()
        result, error = outcome
        try:
            if result is not None:
                self._ensure_receive_board()
            for name in ("_clutter_history", "_sample_radar", "_radar_capture_meta"):
                getattr(self, name).clear()
            self._doppler_dirty = True
            self.block_acc.clear()
            self.block_time.clear()
            self.last_display_block = -1
            with self._pending_lock:
                self._pending_clusters.clear()
            if result is not None:
                self._show_radar_replay(*result[:2])
                if self.remove_los:
                    self._reset_clutter()
        except Exception as display_error:
            self.logger.exception("Could not apply the TX result to the radar display")
            error = str(display_error)
        finally:
            if self._tx_calibrating:
                self._tx_calibrating = False
                self._tx_calibration_valid = error is None and result is not None and result[2]
                if not self._tx_calibration_valid:
                    self._radar_timing = None
                self.iqcontrol._end_reference(bool(self.pool.calibrations.select(mode="iq_rx").groups) and self.iqcontrol.capture_valid is not False)
        if error is not None and result is not None:
            self._live_tx_pending = False
            self._run_tx_operation(self._stop_ping_tx, "Stopping TX after a display error…", failure=error)
            return
        calibrated = self.iqcontrol is not None and not self.iqcontrol.syncNeeded and self._tx_calibration_valid and self._radar_timing is not None
        self._tx_status = (
            f"TX failed: {error}" if error else (("ESPARGOS TX running · TX/RX phase and timing calibrated." if calibrated else "ESPARGOS TX running · Use Sync + Calibration to calibrate TX and RX.") if result is not None else "TX stopped.")
        )
        self._angle_status = self._tx_status
        self._tx_busy = False
        if error:
            self._live_tx_pending = False
        self.angleChanged.emit()
        self.txStateChanged.emit()

    def _show_radar_replay(self, reference, config):
        self._tx_waveform, self._active_ping_config = reference, config
        self.appconfig.set(config)

    def _stop_ping_tx(self):
        """Synchronous mute for the worker and application shutdown."""
        with self._tx_lock:
            if self.radar_tx is not None:
                self.radar_tx.stop()
            self._tx_waveform = None
            self._rx_replay_cache = None
            self._active_ping_config = None
            for name in ("_clutter_history", "_sample_radar", "_radar_capture_meta"):
                history = getattr(self, name, None)
                if history is not None:
                    history.clear()
            self._doppler_dirty = True

    @PyQt6.QtCore.pyqtSlot(int)
    def set_display_width(self, w):
        """Follow the window size: waterfall pixel width per sensor."""
        w = max(128, min(2048, (int(w) // 32) * 32))
        if w == self.display_width:
            return
        self.display_width = w
        for p in self.providers:
            p.resize(w)
        self.waterfallFrameReady.emit()

    @PyQt6.QtCore.pyqtProperty(int, constant=True)
    def sensorCount(self):
        return SENSOR_COUNT

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def timeDomain(self):
        return self.display_mode in ("time", "ping")

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def pingMode(self):
        return self.display_mode == "ping"

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def angleMode(self):
        return self.display_mode == "angle"

    @PyQt6.QtCore.pyqtProperty(float, notify=angleChanged)
    def angleEstimate(self):
        return self._angle_estimate_deg

    @PyQt6.QtCore.pyqtProperty(float, notify=angleChanged)
    def elevationEstimate(self):
        return self._elevation_estimate_deg

    @PyQt6.QtCore.pyqtProperty(str, notify=angleChanged)
    def angleStatus(self):
        return self._angle_status

    @PyQt6.QtCore.pyqtProperty(bool, notify=angleRangeChanged)
    def angleRangeSelected(self):
        return self.txActive and self.appconfig.get("angle_range_bins") is not None

    @PyQt6.QtCore.pyqtProperty(int, notify=angleRangeChanged)
    def angleRangeFirst(self):
        return self._angle_range_bounds()[0]

    @PyQt6.QtCore.pyqtProperty(int, notify=angleRangeChanged)
    def angleRangeLast(self):
        return self._angle_range_bounds()[1] - 1

    @PyQt6.QtCore.pyqtProperty(int, notify=angleRangeChanged)
    def angleRangeMaximum(self):
        return max(0, self._radar_delay_limit() - 1)

    def _angle_range_updated(self):
        self._maps.clear()
        self._angle_spectrum = np.empty(0, dtype=np.float32)
        self._angle_estimate_deg = self._elevation_estimate_deg = float("nan")
        self._angle_status = "Waiting for IQ in the selected range."
        self.angleRangeChanged.emit()
        self.angleChanged.emit()

    @PyQt6.QtCore.pyqtSlot(int, bool)
    def setAngleRangeBound(self, value, upper):
        value = min(max(0, value), self.angleRangeMaximum)
        first, last = self._angle_range_bounds()
        bins = [min(first, value), value] if upper else [value, max(last - 1, value)]
        self.appconfig.set({"angle_range_bins": bins})
        self._angle_range_updated()

    @PyQt6.QtCore.pyqtSlot()
    def resetAngleRange(self):
        self.appconfig.set({"angle_range_bins": None})
        self._angle_range_updated()

    @PyQt6.QtCore.pyqtProperty(float, notify=angleChanged)
    def anglePowerTop(self):
        spectrum = self._angle_spectrum
        return float(np.ceil(np.max(spectrum, initial=-120) / 5) * 5)

    @PyQt6.QtCore.pyqtProperty(bool, notify=txStateChanged)
    def txActive(self):
        return getattr(self, "_tx_waveform", None) is not None

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def constellation(self):
        return self.display_mode == "constellation"

    def _display_trace_chunks(self, mode):
        trigger = self._display_config.get("trigger", {})
        trigger_mode = trigger.get("mode")
        chunks = self.fft_size // CHUNK_SAMPLES
        if mode in REPLAY_WINDOW_MODES:
            period = self._replay_period_samples()
            if period:
                chunks = period // gcd(period, CHUNK_SAMPLES)
            if trigger_mode == "interval":
                chunks = min(chunks, int(trigger.get("burst_chunks", chunks)))
        if trigger_mode in ("radar", "accumulate"):
            chunks = min(chunks, int(trigger.get("vector_chunks", 1)))
        return max(1, chunks)

    @PyQt6.QtCore.pyqtProperty(int, notify=traceSampleCountChanged)
    def traceSampleCount(self):
        samples = CHUNK_SAMPLES * self._display_trace_chunks(self.display_mode)
        if self.display_mode in REPLAY_WINDOW_MODES and self._tx_waveform is not None:
            return min(samples, ceil(self._range_interval()))
        return samples

    @PyQt6.QtCore.pyqtProperty(str, notify=captureStatusChanged)
    def captureStatus(self):
        quality = getattr(self, "_radar_batch_quality", None)
        return quality[0] if quality is not None else self._accumulation_status

    @PyQt6.QtCore.pyqtProperty(float, notify=traceSampleCountChanged)
    def rxSampleRateHz(self):
        decimation = self._display_config.get("adc_decimation", 1)
        if decimation == 0:
            return float(self._display_config.get("bluetooth_sample_rate_hz", self._spectrum_sample_rate_hz))
        return float(DECIM_TO_FS.get(decimation, self._spectrum_sample_rate_hz))

    @PyQt6.QtCore.pyqtProperty(bool, notify=traceSampleCountChanged)
    def accumulatedCapture(self):
        return self._display_config.get("trigger", {}).get("mode") in ("radar", "accumulate")

    @PyQt6.QtCore.pyqtProperty(float, constant=True)
    def adcFullScale(self):
        return ADC_FULL_SCALE

    @PyQt6.QtCore.pyqtProperty(int, constant=True)
    def boardCount(self):
        return len(self.receiver.boards) if hasattr(self, "pool") else 1

    @PyQt6.QtCore.pyqtProperty("QVariantList", constant=True)
    def boardHosts(self):
        return [b.host for b in self.receiver.boards] if hasattr(self, "pool") else []

    @PyQt6.QtCore.pyqtProperty(bool, notify=displayModeChanged)
    def radarMode(self):
        return self.display_mode in ("radar", "doppler")

    @PyQt6.QtCore.pyqtProperty(str, notify=radarStatusChanged)
    def radarStatus(self):
        return self._radar_status

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def radarMinDb(self):
        value = self.appconfig.get("radar_min_db")
        return -50.0 if value is None else float(value)

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def radarMaxDb(self):
        value = self.appconfig.get("radar_max_db")
        return 0.0 if value is None else float(value)

    @PyQt6.QtCore.pyqtProperty(bool, notify=radarConfigChanged)
    def radarLinearScale(self):
        return self.appconfig.get("radar_scale") == "linear"

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def radarMetersPerSample(self):
        # Equivalent monostatic range: propagation traverses the path twice.
        return espargos.constants.SPEED_OF_LIGHT / (2 * self._spectrum_sample_rate_hz)

    @PyQt6.QtCore.pyqtSlot(float, bool, result=bool)
    def setRadarRangeMeters(self, meters, upper):
        """Snap a physical range cutoff to the nearest valid RX sample."""
        _, zero = range_origin(self.radarZeroSample)
        if not np.isfinite(meters) or not np.isfinite(zero):
            return False
        sample = int(np.floor(meters / self.radarMetersPerSample + zero + 0.5))
        lower_sample, upper_sample = self._radar_delay_bounds()
        if upper:
            sample = max(lower_sample + 1, min(self._radar_delay_limit(), sample))
        else:
            sample = max(0, min(upper_sample - 1, sample))
        self.appconfig.set({"delay_max" if upper else "delay_min": sample})
        self.radarConfigChanged.emit()
        return True

    @PyQt6.QtCore.pyqtSlot()
    def resetRadarRangeMaximum(self):
        self.appconfig.set({"delay_max": None})
        self.radarConfigChanged.emit()

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def radarDisplayZeroSample(self):
        return range_origin(self.radarZeroSample)[1]

    @PyQt6.QtCore.pyqtProperty(float, notify=radarConfigChanged)
    def radarZeroSample(self):
        delays = self._radar_timing
        if delays is None or not self._tx_calibration_valid or (self.iqcontrol is not None and self.iqcontrol.syncNeeded):
            return float("nan")
        # The link procedure reports delay with TX and RX corrections applied.
        # Average circularly across the replay wrap.
        tx = getattr(self, "radar_tx", None)
        args = getattr(tx, "args", None)
        samples = getattr(args, "samples", CHUNK_SAMPLES)
        period = samples / getattr(args, "fs_hz", 80e6)
        phase = np.mean(np.exp(2j * np.pi * np.asarray(delays) / period))
        zero = (np.angle(phase) % (2 * np.pi)) * period / (2 * np.pi) * self._spectrum_sample_rate_hz
        if getattr(self, "display_mode", None) in ("time", "ping", "radar", "angle"):
            cfg = self._reference_ping_config()
            # Chirp-only templates start at the first RX sample of the active
            # chirp. Doppler instead correlates against the entire replay.
            zero += np.ceil(cfg.get("reference_delay_samples", 0) * self._spectrum_sample_rate_hz / cfg.get("reference_rate_hz", cfg.get("fs_hz", DAC_RATE_HZ)))
        return float(zero)

    def _range_interval(self):
        if self._tx_waveform is None:
            return rx_interval(self._reference_ping_config(), self._spectrum_sample_rate_hz)
        replay = receive_replay(self)
        if self.display_mode in ("radar", "angle", "doppler") and replay.config["waveform_type"] != "lfm":
            return Fraction(len(replay.periodic))
        return replay.interval

    def _replay_period_samples(self):
        # A fractional interval repeats on the RX grid after denominator pulses.
        return self._range_interval().numerator if self._tx_waveform is not None else None

    @PyQt6.QtCore.pyqtSlot(float, result=str)
    def radarColorbarLabel(self, fraction):
        lower, upper = self.radarMinDb, self.radarMaxDb
        if self.radarLinearScale:
            value = 10 ** (lower / 10) + fraction * (10 ** (upper / 10) - 10 ** (lower / 10))
            return f"{value:.2g}"
        return f"{lower + fraction * (upper - lower):.0f}"

        # Ensure this property setup section explicitly matches the demo footprint

    @PyQt6.QtCore.pyqtProperty(int, constant=False, notify=radarConfigChanged)
    def angleSize(self):
        # Number of angular bins in the heatmap texture.
        return getattr(self, "_radar_angle_size", 256)

    @PyQt6.QtCore.pyqtProperty(int, constant=False, notify=radarConfigChanged)
    def delaySize(self):
        # Number of delay bins in the heatmap texture.
        return getattr(self, "_radar_delay_size", 256)

    @PyQt6.QtCore.pyqtProperty(int, constant=False, notify=radarConfigChanged)
    def delayMin(self):
        return self._radar_delay_bounds()[0]

    @PyQt6.QtCore.pyqtProperty(int, constant=False, notify=radarConfigChanged)
    def delayMax(self):
        return self._radar_delay_bounds()[1]

    @PyQt6.QtCore.pyqtProperty(int, notify=boardSelectionChanged)
    def activeBoard(self):
        return self.active_board

    @PyQt6.QtCore.pyqtSlot(int)
    def set_active_board(self, index):
        """Select the board used by every receive view, including angle/radar."""
        with self._render_state_lock:
            if index == self.active_board or not hasattr(self, "pool") or not (0 <= index < len(self.receiver.boards)):
                return
            self._clutter_history.clear()
            if hasattr(self, "_sample_radar"):
                self._sample_radar.clear()
                self._doppler_rejection = None
                self._doppler_dirty = True
            self._radar_capture_meta.clear()
            self.active_board = index
            self._clear_receive_selection()
            if self.iqcontrol is not None:
                self.iqcontrol.get_config_json()
            self.boardSelectionChanged.emit()
            self._angle_estimate_deg = float("nan")
            self._elevation_estimate_deg = float("nan")
            self._angle_spectrum.fill(0)
            self._angle_status = "Waiting for selected board IQ."
            self.angleChanged.emit()
            if self.remove_los:
                self._reset_clutter()
            self.block_acc = {}
            self.last_display_block = -1
            self.block_time = {}
            for p in self.providers:
                p.clear()
            if self.display_mode in ("time", "ping", "constellation", "angle", "radar"):
                self._publish_sample_windows({})

            self.waterfallFrameReady.emit()

    # ---- rendering ----

    def _placeholder_row(self):
        return np.full((self.display_width, 4), (40, 40, 46, 255), dtype=np.uint8)

    def start_render(self):
        if self.render_running:
            return
        self.render_running = True
        self._render_worker = threading.Thread(target=self._render, daemon=True)
        self._render_worker.start()

    def _publish_sample_windows(self, traces, start_chunk=None, *, additional_snapshots=()):
        """Publish coherent display windows for the GUI-thread Qt Charts."""

        if not traces:
            if self.display_mode == "radar":
                self._radar_status = "Waiting for IQ samples; holding previous frame."
                self.radarStatusChanged.emit()
            return

        range_angle = self.display_mode == "radar" or (self.display_mode == "angle" and self.txActive)
        if range_angle:
            now = time.monotonic()
            if self._display_config.get("trigger", {}).get("mode") not in ("radar", "accumulate") and now - self._radar_last_render_time < 0.1:
                return
            self._radar_last_render_time = now

        period = self._replay_period_samples()
        spatial = self.display_mode in ("angle", "radar")
        reference = None
        if self._tx_waveform is not None and spatial:
            reference = receive_replay(self).chirp
        backgrounds = {}

        def prepare(snapshot, source_chunk):
            length = min(map(len, snapshot.values()))
            complete = period is not None and source_chunk is not None and length >= period and length % period == 0
            if spatial and period and not complete:
                return {}, False
            snapshot = self._subtract_zero_doppler(snapshot, source_chunk, period or CHUNK_SAMPLES, backgrounds)
            if reference is not None:
                # Match in canonical replay coordinates; the heatmap rotates
                # delay bins to calibrated zero after spatial processing.
                shift = replay_shift(source_chunk * CHUNK_SAMPLES, period) if complete else 0
                snapshot = {a: self._angle_matched_trace(np.roll(trace[:period], -shift) if complete else trace, reference, cyclic=complete) for a, trace in snapshot.items()}
            return snapshot, complete

        traces, complete = prepare(traces, start_chunk)
        if not traces:
            self._report_replay_capture("Capture a complete replay to align range zero.")
            return

        if self.display_mode not in ("angle", "radar") and self.iqcontrol is not None:
            calibrated = {}
            for antid, values in traces.items():
                values = np.asarray(values, dtype=np.complex64)
                correction = self.iqcontrol.display_correction(self.active_board, antid, values.size)
                calibrated[antid] = values if correction is None else np.fft.ifft(np.fft.ifftshift(np.fft.fftshift(np.fft.fft(values)) * correction)).astype(np.complex64)
            traces = calibrated

        plot_length = min(map(len, traces.values()))
        if period and self.display_mode in ("time", "ping"):
            # Rotate one cycle, so its prefix stays at the end even when
            # a single packet contains several different pulse returns.
            traces = {a: trace[:period] for a, trace in traces.items()}
            if complete and np.isfinite(zero := self.radarZeroSample):
                shift = replay_shift(start_chunk * CHUNK_SAMPLES, period, zero)
                if shift:
                    traces = {a: np.roll(trace, -shift) for a, trace in traces.items()}
            plot_length = min(plot_length, ceil(self._range_interval()))

        if self.display_mode in ("time", "ping", "constellation"):
            with self._sample_window_lock:
                length = len(next(iter(traces.values())))
                self._sample_window_present = [antid in traces for antid in range(SENSOR_COUNT)]
                self._sample_windows = [np.asarray(traces[antid]).copy() if antid in traces else np.zeros(length, dtype=np.complex64) for antid in range(SENSOR_COUNT)]
                self._sample_window_plot_length = plot_length
                self._sample_window_cyclic = complete
                self._sample_window_generation += 1

        # Update the spatial display from the same samples.
        if self.display_mode == "angle" and not range_angle:
            try:
                self._update_angle_estimate(traces)
            except Exception as error:
                self.logger.exception("angle estimation failed: %s", error)
                self._angle_estimate_deg = float("nan")
                self._elevation_estimate_deg = float("nan")
                self._angle_status = f"Angle estimation skipped: {error}"
                self._angle_spectrum.fill(0)
                self.angleChanged.emit()

        if range_angle:
            snapshots = [prepare(snapshot, index)[0] for index, snapshot in additional_snapshots]
            self._render_radar_heatmap(traces, tuple(snapshot for snapshot in snapshots if snapshot))

    @PyQt6.QtCore.pyqtSlot(int, PyQt6.QtCharts.QLineSeries, PyQt6.QtCharts.QLineSeries, PyQt6.QtCharts.QLineSeries, PyQt6.QtCharts.QScatterSeries, result="QVariantMap")
    def updateTimeChart(self, antid, i_series, q_series, correlation_series, peak_series):
        """Replace one chart's I/Q and matched-filter series."""
        if not (0 <= antid < SENSOR_COUNT):
            return {}
        with self._sample_window_lock:
            generation = self._sample_window_generation
            if self._time_trace_consumed[antid] == generation:
                return {}
            iq = self._sample_windows[antid].copy()
            plot_length = self._sample_window_plot_length
            cyclic = self._sample_window_cyclic
            self._time_trace_consumed[antid] = generation

        correlation_limit = 1.0
        peaks = []
        if self.display_mode == "ping" and getattr(self, "_tx_waveform", None) is not None:
            _, correlation, peaks = self._matched_filter(iq, cyclic=cyclic)
            correlation = correlation[:plot_length]
            peaks = [index for index in peaks if index < plot_length]
            correlation_series.replace([PyQt6.QtCore.QPointF(x, float(y)) for x, y in enumerate(correlation)])
            peak_series.replace([PyQt6.QtCore.QPointF(index, float(correlation[index])) for index in peaks])
            correlation_limit = max(float(np.max(np.abs(correlation))), 1.0) if correlation.size else 1.0
        else:
            correlation_series.replace([])
            peak_series.replace([])
        iq = iq[:plot_length]
        i_series.replace([PyQt6.QtCore.QPointF(x, float(y)) for x, y in enumerate(iq.real)])
        q_series.replace([PyQt6.QtCore.QPointF(x, float(y)) for x, y in enumerate(iq.imag)])
        magnitude = np.abs(iq)
        rms = float(np.sqrt(np.mean(np.square(magnitude, dtype=np.float64)))) if magnitude.size else 0.0
        peak = float(np.max(magnitude, initial=0))

        def dbfs(value):
            return float(20 * np.log10(value / ADC_FULL_SCALE)) if value > 0 else float("-inf")

        result = {"rmsDbfs": dbfs(rms), "peakDbfs": dbfs(peak)}
        if self.display_mode == "ping":
            result["pingIndices"] = ", ".join(map(str, peaks))
            result["correlationLimit"] = correlation_limit
        return result

    @PyQt6.QtCore.pyqtSlot(int, PyQt6.QtCharts.QScatterSeries)
    def updateConstellationChart(self, antid, series):
        """Replace one sensor's constellation from the newest IQ window."""
        if not (0 <= antid < SENSOR_COUNT):
            return
        with self._sample_window_lock:
            generation = self._sample_window_generation
            if self._constellation_consumed[antid] == generation:
                return
            present = self._sample_window_present[antid]
            iq = self._sample_windows[antid].copy()
            self._constellation_consumed[antid] = generation
        if not present:
            series.replace([])
            return
        series.replace([PyQt6.QtCore.QPointF(float(value.real), float(value.imag)) for value in iq])

    @PyQt6.QtCore.pyqtSlot(PyQt6.QtCharts.QLineSeries)
    def updateAngleChart(self, series):
        """Publish the current beamforming azimuth cut to QML."""
        if self.display_mode != "angle":
            return
        spectrum = np.asarray(self._angle_spectrum, dtype=np.float32).reshape(-1)
        if spectrum.size == 0 or not np.all(np.isfinite(spectrum)):
            series.replace([])
            return
        if getattr(self, "_angle_spectrum_horizontal", False):
            angles = -np.rad2deg(np.arcsin(np.linspace(-1, 1, spectrum.size)))
        else:
            angles = np.linspace(90, -90, spectrum.size)
        points = [PyQt6.QtCore.QPointF(float(angle), float(value)) for angle, value in zip(angles, spectrum)]
        series.replace(points)

    def _local_capture_mode(self):
        if not self.txBusy and self.display_mode not in ("angle", "radar", "doppler"):
            return self._display_config.get("trigger", {}).get("mode")
        return None

    def _receive_cluster_ready(self, cluster):
        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        # The first delivered snapshot is detached. Wait for the selected RX
        # lanes or for expiry before accepting it for Interval or Accumulate.
        if len(boards) == 1 and (cluster.settled or cluster.trigger_mode == "signal"):
            return bool(cluster.completion[boards[0]].any())
        if cluster.settled:
            return True
        # Keep this per-packet predicate small. Roles only change when a
        # transmitter/selection changes, not when another antenna arrives.
        tx = getattr(self, "radar_tx", None)
        selection = tuple((b, tx.receivers(b) if tx else tuple(range(8))) for b in boards)
        selection_key = (id(self.receiver), selection)
        if selection_key != getattr(self, "_completion_selection_key", None):
            cells = [(b, *self.receiver.boards[b].revision.sensor_index_to_row_col(a)) for b, antennas in selection for a in antennas]
            self._completion_selection = tuple(np.asarray(v, dtype=int) for v in zip(*cells))
            self._completion_selection_key = selection_key
        return len(self._completion_selection) > 0 and bool(cluster.completion[self._completion_selection].all())

    def _on_iq_cluster(self, cluster):
        """Pool cluster callback (runs on the pool's processing thread; keep
        it light). Complete clusters arrive immediately, settled partial ones
        after the settle timeout — the block assembler reorders by index."""
        if self._tx_busy or self.receiver.calibrating or (self.iqcontrol is not None and self.iqcontrol.referenceBusy):
            return
        with self._pending_lock:
            self._pending_clusters.append((time.monotonic(), cluster))
            if len(self._pending_clusters) > 2048:
                del self._pending_clusters[:1024]

    def _drain_sets(self):
        """Yield a separate group of display sets for each Radar observation."""
        with self._pending_lock:
            # Radar and local Interval/Accumulate callbacks already deliver
            # complete or settled sets. Keep the existing wait for Signal.
            radar = self._display_config.get("trigger", {}).get("mode") == "radar"
            settled = radar or self._local_capture_mode() in ("interval", "accumulate")
            cutoff = time.monotonic() - (0 if settled else DISPLAY_SETTLE_SECONDS)
            count = 0
            while count < len(self._pending_clusters) and self._pending_clusters[count][0] <= cutoff:
                count += 1
            clusters = self._pending_clusters[:count]
            del self._pending_clusters[:count]

        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        gate = getattr(self, "_radar_batch_gate", None)
        if not clusters and not (radar and gate and gate.pending):
            last = getattr(self, "_radar_last_valid_frame", None)
            status = "Radar waiting for fresh valid IQ · showing the last frame."
            if radar and last is not None and self._radar_status != status:
                trigger = self._display_config["trigger"]
                duration = int(trigger.get("cycle_windows") or trigger["pulses"]) * int(trigger["interval_chunks"])
                duration *= CHUNK_SAMPLES / max(self._spectrum_sample_rate_hz, 1)
                if time.monotonic() - last >= max(2.0, 12 * duration):
                    self._radar_status = status
                    self.radarStatusChanged.emit()
            return
        if not boards or any(b >= len(self.receiver.boards) for b in boards):
            return
        if len(boards) > 1 and EspargosPulseRadarAnalyzer._array_groups(self):
            try:
                self._angle_geometry()
            except ValueError as error:
                self._radar_status = self._angle_status = str(error)
                self.radarStatusChanged.emit()
                self.angleChanged.emit()
                return
        selected = [(i * 8 + a, b, *self.receiver.boards[b].revision.sensor_index_to_row_col(a)) for i, b in enumerate(boards) for a in (self.radar_tx.receivers(b) if getattr(self, "radar_tx", None) else range(8))]
        trigger = self._display_config.get("trigger", {})
        if radar:
            if not hasattr(self, "_radar_batch_gate"):
                self._radar_batch_gate = RadarBatchGate(allow_partial_array=True, allow_partial_single=True)
            self._radar_batch_gate.spatial = self.display_mode == "radar"
            gate_board = boards[0] if len(boards) == 1 else boards
            gate_positions = [(r, c) for _, _, r, c in selected] if len(boards) == 1 else [(b, r, c) for _, b, r, c in selected]
            gate = self._radar_batch_gate

            def ready_batches():
                for arrived, cluster in clusters:
                    if isinstance(cluster, IQAccumCluster):
                        batch = gate.feed(arrived, cluster, gate_board, gate_positions, trigger)
                        if batch is not None:
                            yield batch
                # Give late packets a chance to arrive when the last pulse is missing.
                while batch := gate.flush_partial(time.monotonic(), 0.35, int(trigger["interval_chunks"])):
                    yield batch

            yielded_batch = False
            for batch in ready_batches():
                # Each Doppler transform uses one observation at its original timestamps.
                self._clutter_history.clear()
                self._sample_radar.clear()
                self._sample_radar.channels = 8 * len(boards)
                self._radar_capture_meta.clear()
                self._doppler_rejection = None
                sets = self._sets_from_clusters(batch, boards, selected, trigger)
                self._radar_batch_quality = self._summarize_radar_batch(batch, sets, trigger)
                self.captureStatusChanged.emit()
                yielded_batch = True
                yield sets
            if not yielded_batch:
                cycle_seconds = int(trigger.get("cycle_windows") or trigger["pulses"]) * int(trigger["interval_chunks"]) * CHUNK_SAMPLES / max(self._spectrum_sample_rate_hz, 1)
                if show_batch_message(self._radar_batch_gate.message, getattr(self, "_radar_last_valid_frame", None), time.monotonic(), cycle_seconds):
                    self._radar_status = self._radar_batch_gate.message
                    self.radarStatusChanged.emit()
            return
        if hasattr(self, "_radar_batch_gate"):
            self._radar_batch_gate.reset()
        yield self._sets_from_clusters(clusters, boards, selected, trigger)

    def _summarize_radar_batch(self, batch, sets, trigger):
        expected = int(trigger["pulses"])
        cycle = self._radar_batch_gate.key[4]
        slots = {cluster.window_index % cycle for _, cluster in batch}
        sensors = self._rx_sensor_ids()
        lanes = int(trigger.get("vector_chunks", 1))
        arrived = 0
        first_pulse = {}
        pulse_interval = int(trigger["interval_chunks"])
        pulse_stride = 0
        for index, traces in sets:
            capture = self._radar_capture_meta.get(index, {}).get("capture", index)
            arrived += len(traces)
            for antenna in traces:
                if pulse_stride != 1:
                    gap = capture - first_pulse.setdefault(antenna, capture)
                    pulse_stride = gcd(pulse_stride, gap // pulse_interval)
        nominal = batch[0][1].nominal_chunks
        accumulated = nominal * lanes / pulse_interval
        coverage = arrived / max(1, expected * lanes * len(sensors))
        text = f"Accumulated: {accumulated:.0%} of PRI · Arrived: {len(slots)}/{expected} pulses ({coverage:.0%} channel coverage)"
        return text, pulse_stride

    def _sets_from_clusters(self, clusters, boards, selected, trigger):
        """Split accumulated vectors into ordered 256-sample display sets."""
        mode = trigger.get("mode")
        radar_batch = mode == "radar"
        schedule = tuple(trigger.get(k, default) for k, default in (("interval_chunks", 1), ("offset_chunks", 0), ("burst_chunks", 1))) if mode == "interval" else None
        positions = {channel: (b, r, c) for channel, b, r, c in selected}
        cells = tuple(positions.values())
        sets = []
        for arrived, cluster in clusters:
            accumulated = isinstance(cluster, IQAccumCluster)
            if mode == "accumulate" and not accumulated or mode in ("interval", "signal") and accumulated:
                continue
            present = np.zeros_like(cluster.completion)
            usable = None
            if radar_batch and isinstance(cluster, IQAccumCluster):
                usable = set(self._radar_batch_gate.usable_cells(cluster, cells, trigger))
            for _, board, row, col in selected:
                present[board, row, col] = cluster.completion[board, row, col] and (usable is None or (board, row, col) in usable)
            if not np.any(present) or (len(boards) > 1 and usable is None and not all(present[b, r, c] for _, b, r, c in selected)):
                continue
            if radar_batch and accumulated:
                # The gate already checked configuration generations and the
                # sync epoch for the observation.
                epoch = ("accum", self._radar_batch_gate.key[2], self._radar_batch_gate.key[10])
            elif accumulated:
                epoch = ("accum", tuple(np.unique(cluster.config_generation[boards[0]][present[boards[0]]])) if len(boards) == 1 else tuple((b, tuple(np.unique(cluster.config_generation[b][present[b]]))) for b in boards))
            else:
                epochs = np.unique(cluster.sync_info[present] & 0xFFFF)
                rates = np.unique(cluster.sample_rate_hz[present])
                centers = np.unique(cluster.center_freq_hz[present])
                if len(epochs) != 1 or len(rates) != 1 or len(centers) != 1:
                    continue
                epoch = ("raw", int(epochs[0]), int(rates[0]), bool(cluster.flags[present][0] & 256))
            epoch_changed = epoch != self._display_epoch
            if epoch_changed:
                if arrived < self._display_epoch_time:
                    continue
                self._clutter_history.clear()
                if hasattr(self, "_sample_radar"):
                    self._sample_radar.clear()
                    self._doppler_rejection = None
                    self._doppler_dirty = True
                self._radar_capture_meta.clear()
                self._display_epoch = epoch
                if getattr(self, "_remove_los", False):
                    self._reset_clutter()
                self.block_acc = {}
                self.block_time = {}
                self.last_display_block = -1
                sets.clear()
            self._display_epoch_time = arrived
            if accumulated:
                rate, center = cluster.sample_rate_hz, cluster.center_freq_hz
            else:
                rate = cluster.sample_rate_hz[present][0]
                center = cluster.center_freq_hz[present][0]
            with self._sample_window_lock:
                rate_changed = self._spectrum_sample_rate_hz != float(rate)
                rf_changed = self._spectrum_center_hz != float(center)
                self._spectrum_sample_rate_hz = float(rate)
                self._spectrum_center_hz = float(center)
            if rate_changed or rf_changed:
                if self.remove_los and not epoch_changed:
                    self._reset_clutter()
                    sets.clear()
                self._clutter_history.clear()
                if hasattr(self, "_sample_radar"):
                    self._sample_radar.clear()
                    self._doppler_rejection = None
                    self._doppler_dirty = True
                self.radarConfigChanged.emit()
                if rate_changed:
                    self.traceSampleCountChanged.emit()

            if accumulated:
                timeline = getattr(self.radar_tx, "scan_timeline", None)
                beam = timeline.point_at(cluster.source_chunk_start) if timeline is not None else None
                completion = cluster.section_completion
                sections = cluster.iq_sections
                repeats = int(cluster.nominal_chunks)
                if not radar_batch:
                    window = (cluster.source_chunk_end - cluster.source_chunk_start) & 0xFFFFFFFF
                    nominal = repeats * cluster.vector_chunks
                    capacity = nominal * len(selected)
                    arrived = int(np.sum(cluster.counts[present]))
                    accumulated = nominal / max(window, nominal)
                    status = f"Accumulated: {accumulated:.0%} of window · Arrived: {arrived}/{capacity} contributions"
                    if status != self._accumulation_status:
                        self._accumulation_status = status
                        self.captureStatusChanged.emit()
                for lane in range(cluster.vector_chunks):
                    per = {antid: sections[board, row, col, lane] for antid, board, row, col in selected if completion[board, row, col, lane] and present[board, row, col]}
                    available = [positions[a] for a in per]
                    lane_counts = [cluster.counts[board, row, col, lane] for board, row, col in available]
                    lane_hashes = [cluster.coverage_hashes[board, row, col, lane] for board, row, col in available]
                    skips = {(int(cluster.flags[b, r, c, lane]) >> 16) & 255 if cluster.flags[b, r, c, lane] & IQ_ACCUM_SKIP_LAST else 0 for b, r, c in available}
                    partial = any(n != repeats for n in lane_counts) or len(set(lane_hashes)) > 1 or len(skips) > 1 or any(int(cluster.flags[board, r, c, lane]) & 3 for board, r, c in available)
                    layout = None
                    skip = next(iter(skips), 0)
                    if not partial and lane_hashes:
                        # The radar batch gate has already checked the skipped
                        # repetitions against the source fingerprint.
                        layout = (lane, 1) if radar_batch and skip else accumulation_layout(cluster.source_chunk_start, cluster.source_chunk_end, cluster.vector_chunks, repeats, lane, lane_hashes[0])
                        if layout is None and not radar_batch:
                            skip = unbatched_accumulation_skip(cluster.source_chunk_start, cluster.source_chunk_end, cluster.vector_chunks, repeats, lane_hashes[0], cluster.sample_rate_hz)
                            if skip:
                                layout = (0, 1)
                    if per and all(n > 0 for n in lane_counts):
                        metadata = dict(count=repeats, step=cluster.vector_chunks * CHUNK_SAMPLES, capture=cluster.chunk_index, beam=beam, partial=partial or layout is None)
                        if layout is not None:
                            offset, step = layout
                            metadata["step"] = step * CHUNK_SAMPLES
                            if skip:
                                metadata["skip"] = skip
                            if offset != lane:
                                metadata["source_index"] = cluster.chunk_index + offset
                        else:
                            metadata["rejection"] = (
                                f"Accumulated IQ received: incomplete coverage ({min(lane_counts)}–{max(lane_counts)}/{repeats} contributions)." if partial else "Accumulated IQ received: source coverage cannot be identified from its fingerprint."
                            )
                        self._radar_capture_meta[cluster.chunk_index + lane] = metadata
                    if per:
                        sets.append((cluster.chunk_index + lane, per))
            else:
                completion = cluster.completion
                iq = cluster.iq
                per = {antid: iq[board, row, col] for antid, board, row, col in selected if completion[board, row, col]}
                if per:
                    capture = None
                    if schedule:
                        pos = interval_waterfall_block(cluster.chunk_index, schedule, schedule[2])
                        if pos is not None:
                            capture = pos[0]
                    self._radar_capture_meta[cluster.chunk_index] = dict(count=1, step=0, capture=capture, partial=False)
                    sets.append((cluster.chunk_index, per))

        sets.sort(key=lambda entry: entry[0])

        return sets

    def _render(self):
        # Include processing time in the 25-Hz frame budget. Sleeping a full
        # interval after rendering made the scroll speed depend on FFT/copy
        # cost. QML refreshes only when this worker publishes a complete frame.
        next_frame = time.monotonic()
        while self.render_running:
            self._maps.ready.wait(max(0.0, next_frame - time.monotonic()))
            if not self.render_running:
                break
            if self._tx_busy or (self.iqcontrol is not None and self.iqcontrol.referenceBusy):
                self._maps.clear()
                self._maps.ready.clear()
                next_frame = time.monotonic() + 1 / 25
                continue
            try:
                with self._render_state_lock:
                    if time.monotonic() < next_frame:
                        self._maps.poll()
                        continue
                    next_frame = time.monotonic() + 1 / 25
                    mode = "time" if self.display_mode == "ping" else self.display_mode
                    rendered = False
                    for sets in self._drain_sets():
                        if not sets:
                            continue
                        if not self._first_sets_logged:
                            self._first_sets_logged = True
                            self.logger.info("first synchronized IQ chunk sets received, display running")
                        self._render_block_rows(sets, mode)
                        rendered = True
                    if not rendered:
                        if self.block_acc:
                            self._render_block_rows((), mode)
                        elif self.display_mode == "doppler" and self._doppler_dirty:
                            self._render_doppler()
                    self._maps.poll()
            except Exception:
                self.logger.exception("Radar rendering failed")

    def _render_block_rows(self, sets, mode):
        """Assemble consecutive chunks into waterfall rows or trace windows.

        Sparse Interval waterfall rows follow the scheduled burst boundaries. The
        synchronized index grid aligns other windows across sensors. A sensor
        that did not deliver a complete window gets a placeholder row.

        Clusters have already had a short settling window. A small additional
        window joins adjacent chunks crossing a render tick. Retire blocks in
        index order, once only; late data cannot create duplicate grey rows.
        """
        config = self._display_config
        trigger = config.get("trigger", {})
        trigger_mode = trigger.get("mode")
        sample_view = mode in ("time", "constellation", "angle", "radar")
        radar = trigger_mode == "radar"
        accumulated = radar or trigger_mode == "accumulate"
        replay_period = self._replay_period_samples()
        B = self._display_trace_chunks(mode) if sample_view or not radar else 1
        schedule = tuple(trigger.get(k, default) for k, default in (("interval_chunks", 1), ("offset_chunks", 0), ("burst_chunks", 1))) if trigger_mode == "interval" else None
        block_layout = (schedule, trigger.get("mode"), B)
        if block_layout != self._display_schedule:
            if self._display_schedule is not None:
                self.block_acc.clear()
                self.block_time.clear()
                self.last_display_block = -1
            self._display_schedule = block_layout
        interval_waterfall = mode in ("power", "phase") and schedule is not None and 0 < schedule[2] < schedule[0]
        now = time.monotonic()
        calibrated_batch = None
        spatial = mode in ("radar", "angle") and trigger.get("mode") == "radar"
        spatial_profiles = {}
        if self.display_mode == "doppler" and trigger.get("mode") == "radar" and (not self.remove_los or self._clutter_mode == "zero_doppler"):
            calibrated_batch = self._angle_corrected_batch(sets)
        if self.display_mode == "doppler" and not self._sample_radar.records:
            self._sample_radar.channels = EspargosPulseRadarAnalyzer._processing_channels(self)
        for idx, per in sets:
            metadata = self._radar_capture_meta.pop(idx, None)
            beam = metadata.pop("beam", None) if metadata else None
            if beam != self._capture_beam:
                self._change_capture_beam(beam, replay_period or CHUNK_SAMPLES)
                self.block_acc.clear()
                self.block_time.clear()
                spatial_profiles.clear()
            source_index = metadata.get("source_index", idx) if metadata else idx
            phase_known = trigger_mode != "signal" and (not accumulated or metadata is not None and not metadata["partial"])
            if accumulated and phase_known and replay_period and metadata["count"] > 1:
                phase_known = metadata["step"] % replay_period == 0
            range_view = mode in ("time", "angle", "radar", "doppler")
            if accumulated and replay_period and not phase_known and range_view:
                self._report_replay_capture("Accumulation mixes replay phases or has unverified coverage. Use Interval or a phase-aligned vector.")
                continue

            b, slot = divmod(idx, B)
            display_slot = True
            if sample_view:
                b = idx - slot  # All sample-view block keys are source chunks.
                if accumulated:
                    if metadata is None or metadata["capture"] is None:
                        continue
                    b = metadata["capture"]
                    slot = source_index - b
                    if slot < 0:
                        continue
                    display_slot = slot < B
            elif trigger_mode == "accumulate":
                if metadata is None or metadata["capture"] is None:
                    continue
                _, slot = divmod(idx - metadata["capture"], B)
                b = idx - slot
            if schedule and (sample_view or interval_waterfall):
                position = interval_waterfall_block(idx, schedule, B)
                if position is None:
                    continue
                b, slot, _ = position
            if b <= self.last_display_block and self.display_mode != "doppler":
                continue

            if self._remove_los and (phase_known or not replay_period):
                clutter_cycle, _, _ = self._clutter_grid(replay_period or CHUNK_SAMPLES)
                if not accumulated or metadata is None or metadata["count"] <= 1 or metadata["step"] % clutter_cycle == 0:
                    per = self._clean_chunk(source_index, per, replay_period or CHUNK_SAMPLES, now, range_view)
            if not display_slot:
                continue
            if self.display_mode == "doppler" and metadata is not None:
                if not metadata["partial"]:
                    metadata.pop("source_index", None)
                    if calibrated_batch is not None:
                        corrected_traces = calibrated_batch[idx]
                    else:
                        corrected, _ = self._angle_corrected_traces(per)
                        corrected_traces = {a: corrected[a, : len(t)] for a, t in per.items()}
                    if self._sample_radar.append(source_index, corrected_traces, **metadata):
                        self._doppler_rejection = None
                        self._doppler_dirty = True
                else:
                    self._doppler_rejection = metadata.get("rejection", "Accumulated IQ received: incomplete source coverage.")
                    self._doppler_dirty = True
            if self.display_mode != "doppler":
                block = self.block_acc.setdefault(b, {})
                for antid, iq in per.items():
                    block.setdefault(antid, {})[slot] = iq
                self.block_time.setdefault(b, now)
                if spatial and phase_known and slot == 0:
                    spatial_profiles[b] = metadata
        if self.display_mode == "doppler":
            self.block_acc.clear()
            self.block_time.clear()
            self._render_doppler(new_radar_batch=bool(sets) and trigger.get("mode") == "radar")
            return
        spatial_rows = [(b, complete_traces(self.block_acc[b], B), meta) for b, meta in sorted(spatial_profiles.items())]
        if spatial_rows and self._render_radar_spatial_burst(spatial_rows, trigger, mode, B * CHUNK_SAMPLES):
            self.last_display_block = max(self.block_acc, default=self.last_display_block)
            self.block_acc.clear()
            self.block_time.clear()
            for antid in range(SENSOR_COUNT):
                self.rows_rendered[antid] += 1
            return
        ready = []
        radar_heatmap = (mode == "radar" or (mode == "angle" and self.txActive)) and radar
        radar_phase = mode == "phase" and trigger.get("mode") == "radar"
        fast = self._rx_sensor_ids() if trigger_mode == "accumulate" and sample_view else ()
        for b in sorted(self.block_acc):
            if not (radar_heatmap or radar_phase) and now - self.block_time[b] < DISPLAY_SETTLE_SECONDS:
                if not fast or not all(len(self.block_acc[b].get(a, ())) == B for a in fast):
                    break
            ready.append(b)
        if ready and schedule and not sample_view and not interval_waterfall and self.last_display_block >= 0:
            period, phase, length = schedule
            if period > 0 and length > 0:
                # Infer only scheduled Interval blocks, never the intentional
                # idle space between bursts. Bound work after a long outage.
                expanded = []
                previous = self.last_display_block
                for b in ready:
                    n = max(0, ((previous + 1) * B - phase - length) // period + 1)
                    n = max(n, (b * B - phase) // period - WATERFALL_HEIGHT)
                    missing = max(previous + 1, (phase + n * period) // B)
                    while missing < b:
                        self.block_acc.setdefault(missing, {})
                        expanded.append(missing)
                        if (missing + 1) * B >= phase + n * period + length:
                            n += 1
                        missing = max(missing + 1, (phase + n * period) // B)
                    expanded.append(b)
                    previous = b
                ready = expanded
        if ready:
            self.last_display_block = ready[-1]
        if radar_heatmap:
            self._render_heatmap_burst(ready, B)
            return
        # Older rows would scroll off the image in this same frame. Retire
        # them without allocating FFT/color buffers for an invisible backlog.
        if not radar_phase:
            for b in ready[:-WATERFALL_HEIGHT]:
                self.block_acc.pop(b, None)
                self.block_time.pop(b, None)
            ready = ready[-WATERFALL_HEIGHT:]
        if mode in ("time", "constellation", "angle", "radar"):
            self._render_sample_blocks(ready, B, mode, timestamped=trigger_mode != "signal")
            return
        # Batch FFT/color conversion: hundreds of tiny NumPy calls per
        # frame otherwise contend with the acquisition thread at 80 MSa/s.
        windows, masks, scales = [], [], []
        interval_tapers = {}
        length = min(self.fft_size, B * CHUNK_SAMPLES)
        for b in ready:
            block = self.block_acc.pop(b, {})
            self.block_time.pop(b, None)
            count = interval_waterfall_block(b, schedule, B)[2] if interval_waterfall else B
            present = [len(block.get(a, {})) == count for a in range(SENSOR_COUNT)]
            if self.complete_only and not all(present[a] for a in self._rx_sensor_ids()):
                continue
            window = np.zeros((SENSOR_COUNT, length if radar_phase else self.fft_size), dtype=np.complex64)
            for a in range(SENSOR_COUNT):
                if present[a]:
                    values = np.concatenate([block[a][k] for k in range(count)])
                    window[a, : len(values)] = values
            if interval_waterfall:
                samples = count * CHUNK_SAMPLES
                if samples not in interval_tapers:
                    taper = np.hanning(samples).astype(np.float32)
                    interval_tapers[samples] = taper, max(float(taper.sum()) * ADC_FULL_SCALE, 1.0)
                taper, scale = interval_tapers[samples]
                window[:, :samples] *= taper
                scales.append(scale)
            windows.append(window)
            masks.append(present)
        if windows:
            masks = np.asarray(masks)
            if radar_phase:
                reference_id = next(iter(self._rx_sensor_ids()), 0)
                corrections = np.ones((SENSOR_COUNT, self.fft_size), dtype=np.complex64)
                if self.iqcontrol is not None:
                    for a in range(SENSOR_COUNT):
                        correction = self.iqcontrol.display_correction(self.active_board, a, self.fft_size)
                        if correction is not None:
                            corrections[a] = correction
                pooled, masks = burst_relative_phase(windows, masks, reference_id, self.fft_size, np.hanning(length).astype(np.float32), corrections, self.display_width)
                pixels = (PHASE_MAPPER.cmap(PHASE_MAPPER.norm(np.angle(pooled))) * 255).astype(np.uint8)
            else:
                taper = 1 if interval_waterfall else self._win if length == self.fft_size else np.pad(np.hanning(length), (0, self.fft_size - length))
                spectra = np.fft.fftshift(np.fft.fft(np.asarray(windows) * taper, axis=-1), axes=-1)
                if mode == "phase":
                    reference_id = next(iter(self._rx_sensor_ids()), 0)
                    if self.iqcontrol is not None:
                        for a in range(SENSOR_COUNT):
                            corr = self.iqcontrol.display_correction(self.active_board, a, self.fft_size)
                            if corr is not None:
                                spectra[:, a] *= corr
                    spectra *= np.conj(spectra[:, reference_id : reference_id + 1]).copy()
                    pooled = pool_complex_to_width(spectra, self.display_width)
                    pixels = (PHASE_MAPPER.cmap(PHASE_MAPPER.norm(np.angle(pooled))) * 255).astype(np.uint8)
                    masks &= masks[:, reference_id : reference_id + 1].copy()
                else:
                    scale = np.asarray(scales)[:, None, None] if interval_waterfall else max(float(np.sum(taper)) * ADC_FULL_SCALE, 1.0)
                    db = 20 * np.log10(np.maximum(np.abs(spectra) / scale, 1e-12))
                    pixels = power_db_row(db, self.display_width, DB_MIN, DB_MAX)
            pixels[~masks] = self._placeholder_row()
            for a in range(SENSOR_COUNT):
                self.providers[a].add_rows(pixels[:, a])
                self.rows_rendered[a] += len(pixels)
            self.waterfallFrameReady.emit()

    def _render_radar_spatial_burst(self, rows, trigger, mode, samples=CHUNK_SAMPLES):
        """Range-match a verified radar burst, then resolve Doppler before angle."""
        if self._tx_waveform is None or self.iqcontrol is None or len(rows) < 8:
            return False
        count, step = rows[0][2]["count"], rows[0][2]["step"]
        skip = rows[0][2].get("skip", 0)
        offset = rows[0][2].get("source_index", rows[0][0]) - rows[0][0]
        if any((meta["count"], meta["step"], meta.get("skip", 0), meta.get("source_index", index) - index) != (count, step, skip, offset) for index, _, meta in rows):
            return False
        cadence = int(trigger["interval_chunks"])
        source = np.asarray([index for index, _, _ in rows], dtype=np.int64)
        slots, remainder = np.divmod(source - source[0], cadence)
        if np.any(remainder) or np.any(np.diff(slots) <= 0) or slots[-1] >= int(trigger["pulses"]):
            return False

        frequency = self._spectrum_center_hz
        replay = receive_replay(self)
        period = len(replay.periodic)
        reference = replay.chirp
        if samples % period or not 0 < reference.size <= period:
            return False
        if count > 1 and step % period:
            return False
        geometry = self._angle_geometry()
        candidates = [int(a) for a in geometry.flat if a >= 0]
        present = np.asarray([[a in traces for a in candidates] for _, traces, _ in rows])
        usable = present.sum(axis=0) >= len(rows) / 2
        antennas = [a for a, keep in zip(candidates, usable) if keep]
        if len(antennas) < 4 or not np.any(np.count_nonzero(np.isin(geometry, antennas), axis=1) >= 2):
            return False

        corrections = [self.iqcontrol.cal_correction(*self._channel_identity(a), samples) for a in antennas]
        if any(correction is None for correction in corrections):
            return False
        values = np.zeros((len(rows), len(antennas), samples), np.complex64)
        for i, (_, traces, _) in enumerate(rows):
            for j, antenna in enumerate(antennas):
                if antenna in traces:
                    values[i, j] = traces[antenna]
        correction = np.fft.ifftshift(np.asarray(corrections, dtype=np.complex64), axes=-1)
        received = fft.fft(values, axis=-1, overwrite_x=True)
        received *= correction
        if samples != period:
            corrected = fft.ifft(received, axis=-1, overwrite_x=True)[..., :period]
            received = fft.fft(corrected, axis=-1, overwrite_x=True)
        received *= replay.template
        matched = fft.ifft(received, axis=-1, overwrite_x=True)
        lo, hi = self._angle_range_bounds(samples) if mode == "angle" else self._radar_delay_bounds(samples)
        indices = range_indices(lo, hi, self.radarZeroSample, period)
        # Circular correlation commutes with the replay shift. Read the
        # canonical delay bins directly instead of rotating IQ and FFTing again.
        shifts = (-source * CHUNK_SAMPLES) % period
        if shifts.any():
            order = (shifts[:, None] + indices) % period
            profiles = np.take_along_axis(matched, order[:, None, :], axis=-1)
        else:
            profiles = matched[..., indices]
        suppress = self.remove_los and self._clutter_mode == "zero_doppler"
        grid = np.full(geometry.shape, -1, dtype=int)
        for j, antenna in enumerate(antennas):
            grid[geometry == antenna] = j
        spacing = espargos.constants.ANTENNA_SEPARATION
        self._queue_spatial_map(lambda: range_angle_power(profiles, present[:, usable], slots, suppress, grid, frequency, spacing), geometry, reference, "")
        return True

    def _report_replay_capture(self, message):
        if self.display_mode == "doppler":
            self._doppler_rejection = message
            self._doppler_dirty = True
        elif self.display_mode == "radar":
            self._radar_status = message
            self.radarStatusChanged.emit()
        elif self.display_mode == "angle":
            self._angle_status = message
            self.angleChanged.emit()
        elif self._accumulation_status != message:
            self._accumulation_status = message
            self.captureStatusChanged.emit()

    def _render_heatmap_burst(self, ready, chunks):
        """Average equally well-covered, complete replay snapshots."""
        selected = self._rx_sensor_ids()
        boards = EspargosPulseRadarAnalyzer._receive_boards(self)
        board_channels = [tuple(a for a in selected if a // 8 == i) for i in range(len(boards))]
        candidates = []
        for index in ready:
            block = self.block_acc.pop(index)
            self.block_time.pop(index, None)
            snapshot = complete_traces(block, chunks)
            if snapshot:
                counts = [sum(a in snapshot for a in channels) for channels in board_channels]
                candidates.append(((min(counts), sum(counts)), index, snapshot))
        if candidates:
            best = max(item[0] for item in candidates)
            snapshots = [(index, snapshot) for score, index, snapshot in candidates if score == best]
            # Avoid selecting by observed signal power, which would bias noise upward.
            indices = np.linspace(0, len(snapshots) - 1, min(16, len(snapshots)), dtype=int)
            first, data = snapshots[indices[0]]
            self._publish_sample_windows(data, first, additional_snapshots=tuple(snapshots[i] for i in indices[1:]))
            for antid in range(SENSOR_COUNT):
                self.rows_rendered[antid] += 1

    def _render_sample_blocks(self, ready, chunks, mode, *, timestamped):
        """Choose the newest contiguous window shared by the displayed sensors."""
        period = self._replay_period_samples()
        for start in reversed(ready):
            block = self.block_acc[start]
            if mode in ("angle", "radar") and (not period or CHUNK_SAMPLES % period == 0):
                # A single lane already spans a period for the short-replay
                # fallback. Keep its original timestamp when selecting it.
                chosen = {}
                for slot in sorted(set().union(*block.values()), reverse=True):
                    traces = {a: lanes[slot] for a, lanes in block.items() if slot in lanes}
                    if ((mode == "radar" or self.txActive) and len(EspargosPulseRadarAnalyzer._receive_boards(self)) == 1) or self._spatial_coverage_ready(traces):
                        chosen, start = traces, start + slot
                        break
            else:
                chosen = complete_traces(block, chunks)
                if mode in ("angle", "radar") and not self._spatial_coverage_ready(chosen):
                    chosen = {}
                elif self.complete_only and not set(self._rx_sensor_ids()) <= chosen.keys():
                    chosen = {}
            if chosen:
                break
        else:
            chosen = {}
        for b in ready:
            self.block_acc.pop(b, None)
            self.block_time.pop(b, None)
        if chosen:
            self._publish_sample_windows(chosen, start if timestamped else None)
            for antid in range(SENSOR_COUNT):
                self.rows_rendered[antid] += 1

    # ---- application lifecycle ----

    def create_iq_controller(self, sync_operation=None, config_operation=None):
        return RadarIQController(
            self.pool, logger=self.logger, parent=self, sync_operation=sync_operation, config_operation=config_operation, preferred_board=lambda: self.active_board if self.display_mode not in ("angle", "radar", "doppler") else -1
        )

    def _configure_receivers(self, config):
        # A prepared table keeps running without host callbacks. Cancel it
        # before a new trigger or sample rate can move the RX boundaries.
        if self.radar_tx is not None:
            self.radar_tx.stop_scan()
        self.txcontrol._scan_boundary = None
        configure_receivers(self.pool, config)

    def _update_display_config(self, config):
        if "trigger" in config and config["trigger"] != self._display_config.get("trigger"):
            self._maps.clear()
            self._accumulation_status = ""
            self._radar_batch_quality = None
            self.captureStatusChanged.emit()
        self._display_config = {**self._display_config, **config}
        receiver = getattr(self, "receiver", None)
        if receiver is not None:
            if not hasattr(self, "_normal_settle_timeout"):
                self._normal_settle_timeout = getattr(receiver, "chunk_settle_timeout", 15.0)
            # Bound missing-packet latency in this application only. Preserve
            # the framework's normal behavior for other trigger modes.
            receiver.chunk_settle_timeout = 1.5 if self._display_config.get("trigger", {}).get("mode") == "radar" else self._normal_settle_timeout
        self.traceSampleCountChanged.emit()

    def _synchronize_radar(self, group=None):
        """Validate or measure each aperture, then update range zero if needed."""
        settings = copy.deepcopy(self._tx_settings)
        started = time.monotonic()
        resume = self.txActive
        reference = None
        errors = []
        stage = "configuring radar"
        capture_settings = ExitStack()
        try:
            reference_only = any(g.reference_controller is not None for g in self.pool.clock_groups)
            if reference_only and settings["tx_calibration"] == "monitor":
                raise ValueError("Select reciprocity calibration with a reference-only master")
            cfg = reference_config(settings)
            candidate = RadarTransmitter(self.pool, SimpleNamespace(**settings))
            setup = candidate.calibration_setup
            if resume:
                self._stop_ping_tx()
            capture_settings.enter_context(steady_radar_capture(self.pool))
            self.radar_tx = candidate
            candidate.configure()
            self.pool._read_clocks()
            self.pool.master_for(self.pool._operation_clock())
            self.logger.info("Radar roles and reference ready in %.2f s", time.monotonic() - started)
            stage = "checking calibration coverage"
            tx_valid = bool(group != "tx" and candidate.antennas and setup == self._calibrated_tx_setup and candidate.calibration_valid())
            if not tx_valid:
                # Muted preparation accepts an uncalibrated aperture. A
                # partial fit from an earlier aperture fails its beam checks.
                self._retire_tx_calibration()
            capture_valid = getattr(getattr(self, "iqcontrol", None), "capture_valid", None)
            rx_valid = group != "rx" and candidate.rx_calibration_valid(capture_valid=capture_valid)
            measure_tx = bool(candidate.antennas and group != "rx" and not tx_valid)
            measure_rx = group != "tx" and not rx_valid
            mixed = bool(candidate.mixed_boards)
            joint_scan = group is None and self.txcontrol.data["scan_enabled"] and candidate.antennas and not (tx_valid and rx_valid and candidate.scan_grid_valid())
            if joint_scan:
                # The two apertures need one anchor for DAC-scheduled steering.
                measure_tx = True
                measure_rx = False
            if measure_rx and not measure_tx and mixed and not candidate.rx_grid_valid():
                # A mixed board can acquire a new grid only with all lanes
                # temporarily receiving. That procedure also measures TX.
                measure_tx = True

            def prepare_tx():
                nonlocal reference
                reference = candidate.prepare()

            if measure_tx and tx_valid:
                self._retire_tx_calibration()
                tx_valid = False
            if measure_tx or (resume and tx_valid):
                stage = "preparing the TX waveform"
                before = time.monotonic()
                prepare_tx()
                self.logger.info("Radar TX waveform ready in %.2f s", time.monotonic() - before)
                if tx_valid and not candidate.calibration_valid():
                    self._retire_tx_calibration()
                    tx_valid = False
                    measure_tx = group is None

            def measure(label, operation, retry=None):
                before = time.monotonic()
                self._tx_status = f"Calibrating {label}…"
                self.txStateChanged.emit()
                self.logger.info("Calibrating %s", label)
                for attempt in range(2):
                    try:
                        operation()
                        self.logger.info("%s calibrated in %.2f s", label, time.monotonic() - before)
                        return True
                    except Exception as error:
                        transient = isinstance(error, (IQCalibrationError, DisconnectedLinks, CalibrationError))
                        if isinstance(error, RuntimeError):
                            transient |= str(error).startswith(("Reciprocal calibration did not validate:", "A transmitter restarted during calibration", "A transmitter restarted while applying calibration"))
                        transient |= retry is not None and _replay_preparation_failed(error)
                        if attempt == 0 and transient:
                            self.logger.info("%s retry after %.2f s: %s", label, time.monotonic() - before, error)
                            if retry is not None:
                                operation = lambda error=error: retry(error)
                            continue
                        self.logger.exception("%s calibration failed", label)
                        errors.append(f"{label}: {error}")
                        return False

            def restore_tx_roles():
                candidate.stop()
                candidate.configure()
                prepare_tx()

            rx_measured = False
            if measure_tx:
                self._radar_timing = None
                borrowed_rx = False

                def retry_tx(error):
                    nonlocal borrowed_rx
                    restore_tx_roles()
                    if joint_scan:
                        candidate.calibrate_joint()
                        return
                    if (
                        not mixed
                        and settings["tx_calibration"] == "reciprocity"
                        and len(candidate.antennas) > 1
                        and len({a.host for a in candidate.antennas}) == 1
                        and len(self.pool.hosts) > 1
                        and isinstance(error, (DisconnectedLinks, CalibrationError))
                    ):
                        borrowed_rx = True
                        self.logger.info("Retrying TX with access to reciprocal pilots from RX boards")
                        candidate.calibrate_joint()
                    else:
                        candidate.calibrate_tx()

                tx_valid = measure("Shared TX/RX grid" if joint_scan else "TX phase", candidate.calibrate_joint if joint_scan else candidate.calibrate_tx, retry=retry_tx)
                if not tx_valid:
                    measure("Restore muted TX roles", candidate.configure)
                self._calibrated_tx_setup = setup if tx_valid else None
                if joint_scan or mixed or borrowed_rx:
                    rx_valid = rx_measured = tx_valid and candidate.rx_calibration_valid(capture_valid=True)
                    measure_rx = not joint_scan and group != "tx" and not rx_valid
            elif tx_valid:
                self.logger.info("Reusing TX phase calibration")
            if measure_rx:
                self._radar_timing = None
                rx_valid = measure("RX phase", candidate.calibrate_rx)
            elif rx_valid and not rx_measured:
                self.logger.info("Reusing RX phase calibration")
            if group is None and rx_valid and tx_valid:
                path = settings["timing_path"]
                if self._radar_timing is None or self._timing_path_used != path:
                    self._radar_timing = None

                    def timing():
                        result = calibrate_radar_timing(self.pool, candidate.antennas, path, self.logger)
                        if not candidate.calibration_valid():
                            raise RuntimeError("TX replay changed during range timing")
                        self._radar_timing = result
                        self._timing_path_used = path

                    if not measure("Range zero", timing):
                        # A failed timing probe can still preserve phase. Check
                        # the live states before reporting which fits survived.
                        tx_valid = candidate.calibration_valid()
                        rx_valid = candidate.rx_calibration_valid()
            stage = "restoring capture settings"
            capture_settings.close()
            self._tx_calibration_valid = tx_valid
            if self.iqcontrol is not None:
                self.iqcontrol.capture_valid = rx_valid
            resume = resume and tx_valid and reference is not None and not errors and not self._shutting_down
            if resume:
                candidate.session.mute(False)
            status = (
                "RX: "
                + ("calibrated" if rx_valid else "needs calibration")
                + " · TX: "
                + ("calibrated" if tx_valid else "needs calibration" if candidate.antennas else "unassigned")
                + " · Range zero: "
                + ("calibrated" if self._radar_timing is not None else "unavailable")
            )
            self.logger.info("%s (%.2f s)", status, time.monotonic() - started)
            outcome = status if not errors else status + " · " + " · ".join(errors)
            self._calibration_status = outcome
            self.radarCalibrationDone.emit((reference, cfg, resume, " · ".join(errors) if errors else None))
            return rx_valid
        except Exception as error:
            error.add_note(f"Radar calibration stage: {stage}")
            try:
                self._stop_ping_tx()
            except Exception as stop_error:
                error.add_note(f"Could not confirm TX was muted: {stop_error}")
            try:
                capture_settings.close()
            except Exception as restore_error:
                error.add_note(f"Could not restore the RX triggers: {restore_error}")
            self._calibration_status = f"Calibration failed while {stage}: {error}"
            self.radarCalibrationDone.emit((None, None, False, str(error)))
            raise

    def _finish_radar_calibration(self, outcome):
        reference, cfg, resume, error = outcome
        try:
            if error is None:
                self._ensure_receive_board()
            if resume and reference is not None:
                self._show_radar_replay(reference, cfg)
        except Exception as display_error:
            self.logger.exception("Could not apply calibration to the radar display")
            self._calibration_status = f"Could not apply calibration: {display_error}"
            if resume:
                self._run_tx_operation(self._stop_ping_tx, "Stopping TX after a display error…", failure=str(display_error))
                self.radarConfigChanged.emit()
                return
        self._tx_status = self._calibration_status
        self.txStateChanged.emit()
        self.radarConfigChanged.emit()

    def _start_iq_gui(self):
        """After the framework pool is up: expose the pool's QML adapter,
        subscribe the display to delivered clusters, and synchronize/calibrate IQ."""
        if self._shutting_down:
            return
        hosts = ", ".join(b.host for b in self.receiver.boards)
        self.logger.info(f"IQ capture starting ({len(self.receiver.boards)} board(s): {hosts})")
        self.iqcontrol = self.create_iq_controller(sync_operation=self._synchronize_radar, config_operation=self._configure_receivers)
        self.iqcontrol.syncNeededChanged.connect(self.radarConfigChanged.emit)
        self.iqcontrol.calibrationChanged.connect(self._on_iq_calibration_changed)
        self.iqcontrol.referenceBusyChanged.connect(self.txStateChanged.emit)
        self.iqcontrol.referenceBusyChanged.connect(self.progressChanged.emit)
        self.iqcontrol.configChanged.connect(self._update_display_config)
        self.iqcontrol.set_apply_calibration(bool(self.appconfig.get("apply_calibration")))
        self.engine.rootContext().setContextProperty("iqcontrol", self.iqcontrol)
        self.iqcontrol.get_config_json()
        # Only accept a snapshot after the selected receivers have reported
        # or the acquisition has settled.
        for source in (self.receiver.measurements["interval"], self.receiver.measurements["accumulate"], self.receiver.measurements["signal"].chunks):
            source.subscribe(on_first=self._on_iq_cluster, accept_when=self._receive_cluster_ready)
        self.receiver.measurements["batched_accumulate"].subscribe(self._on_iq_cluster, accept_when=self._receive_cluster_ready)
        for mode in ("accumulate", "batched_accumulate"):
            self.receiver.measurements[mode].subscribe(self.txcontrol.observe_scan_capture)
        self.receiver.measurements["signal"].subscribe(lambda capture: None)

        self._tx_settings["tx_sensors"] = [f"{self.pool.names[b]}.{a}" for b, a in sorted(self.radar_tx.selected)]
        self.txStateChanged.emit()
        self.iqcontrol.sync_async()
        self.start_render()

    def _abort_if_stuck(self):
        """Abort startup if the pool/UI never becomes ready.

        This prevents a silent hang when the board never responds, when QML fails
        to load, or when the app gets stuck in the init path with no way for the
        user to interrupt it from the terminal.
        """
        if getattr(self, "ready", False):
            return
        print("Startup timed out; aborting before the process can hang indefinitely.", file=sys.stderr)
        self.render_running = False
        if hasattr(self, "engine") and not self.engine.rootObjects():
            print("QML UI did not load; aborting execution.", file=sys.stderr)
        self.quit()

    def onAboutToQuit(self):
        if getattr(self, "_shutdown_started", False):
            return
        self._shutdown_started = True
        self._shutting_down = True
        self._live_tx_timer.stop()
        self.txcontrol.timer.stop()
        self.txcontrol.scan_timer.stop()
        self.txcontrol.poll.stop()
        self.txcontrol.executor.shutdown(wait=True)
        self.render_running = False
        init_worker = getattr(self, "_init_thread", None)
        if init_worker is not None:
            init_worker.join()
        if self._tx_worker is not None:
            self._tx_worker.join()
        worker = getattr(self, "_render_worker", None)
        if worker is not None:
            worker.join()
        self._maps.close()
        if hasattr(self, "_sample_radar"):
            self._sample_radar.close()
        try:
            super().onAboutToQuit()
        except Exception:
            self.logger.exception("Radar connection cleanup failed")

    def _restore_wifi_mode(self):
        if getattr(self, "_radar_boards_restored", False):
            return
        try:
            try:
                if self.radar_tx is not None:
                    self.radar_tx.stop_scan()
            finally:
                reset_radar_boards(self.pool)
        except Exception:
            self.logger.exception("Radar board cleanup incomplete; next startup may require recovery")
        else:
            self._radar_boards_restored = True

    # ---- entry point ----

    def exec(self):
        self.initComplete.connect(self._start_iq_gui)
        self.initComplete.connect(lambda: self._startup_abort_timer.stop())

        # If the pool or the UI never becomes ready, abort instead of waiting forever.
        self._startup_abort_timer.start(int(self._startup_abort_seconds * 1000))

        self.initialize_pool(calibrate=False)
        # iqcontrol is created after pool init; QML needs the name defined from
        # the start (bindings re-evaluate when the real adapter replaces None)
        qml_path = pathlib.Path(__file__).resolve().parent / "pulse-radar-analyzer-ui-espargi.qml"
        if not qml_path.exists():
            print(f"QML UI not found: {qml_path}", file=sys.stderr)
            self._abort_if_stuck()
            return -1

        self.initialize_qml(qml_path, context_props={"iqcontrol": None})
        if not self.engine.rootObjects():
            print("QML UI failed to load; aborting execution.", file=sys.stderr)
            self._abort_if_stuck()
            return -1
        return super().exec()


def main():
    app = EspargosPulseRadarAnalyzer(sys.argv)
    shutdown_signal = None

    def request_shutdown(signum, _frame):
        nonlocal shutdown_signal
        if shutdown_signal is None:
            shutdown_signal = signum
            PyQt6.QtCore.QTimer.singleShot(0, app.quit)

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    try:
        exit_code = app.exec()
    finally:
        # Qt emits aboutToQuit only when its event loop has started. Also
        # clean up failed startup paths that return before entering that loop.
        app.onAboutToQuit()
    return 128 + shutdown_signal if shutdown_signal is not None else exit_code


if __name__ == "__main__":
    sys.exit(main())
