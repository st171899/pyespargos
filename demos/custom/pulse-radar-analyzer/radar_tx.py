"""Hardware setup for the ESPARGOS pulse radar, using the IQ TX demo API."""

import math
import threading
import time
from contextlib import contextmanager

import numpy as np

from demos.custom.common.iq_calibration import DAC_RATE_HZ, ensure_replay_sample_rate
from demos.custom.common.radar_trigger import set_iq_config
from demos.custom.common.iq_tx_controller import beam_delays, beam_direction

from espargos import CalibrationError, CalibrationState, EspargosHTTPStatusError, IQChunkPacket, IQMonitor, IQReciprocity, IQReference, IQTxRxLink, Sensor
from espargos.iq import control as iq_control
from espargos.iq.calibration.reference import _map
from espargos.iq.tx.control import _replay_preparation_failed, _rpc, _wait, _waveform, estimated_playback_sample
from espargos.iq.tx.waveforms import IQSamples
from espargos.iq.rx.packet import IQ_SYNC_INFO_SEQ_MASK
from radar_scan import ScanGridMismatch, ScanTimeline, scan_direction


@contextmanager
def calibration_receive_filters(pool):
    """Temporarily use the live RX rate and filter on dormant pilot receivers."""
    configs = _map(lambda board: read_iq_config(board), pool.boards)
    receiving = [c for c in configs if "iq_rx" in c["modes"]]
    bandwidths = {c["filter_bw_mhz"] for c in receiving}
    if len(bandwidths) != 1:
        raise ValueError("Radar calibration requires matching RX filters across receiving boards")
    rate_keys = ("capture_path", "adc_decimation")
    if receiving[0].get("capture_path") == "bluetooth":
        rate_keys += ("bluetooth_sample_rate_hz", "bluetooth_filter_khz", "bluetooth_filter_mode")
    shared = {key: receiving[0][key] for key in (*rate_keys, "filter_bw_mhz") if key in receiving[0]}
    if any(any(c.get(key) != value for key, value in shared.items()) for c in receiving):
        raise ValueError("Radar calibration requires matching RX capture settings across receiving boards")
    changed = []
    for board, config in zip(pool.boards, configs):
        if "iq_tx" not in config["modes"] or "iq_rx" in config["modes"]:
            continue
        original = {key: config[key] for key, value in shared.items() if key in config and config[key] != value}
        if original:
            changed.append((board, {key: shared[key] for key in original}, original))
    try:
        _map(lambda item: write_iq_config(item[0], item[1]), changed)
        yield
    finally:
        _map(lambda item: write_iq_config(item[0], item[2]), changed)


def format_sensor(board, index):
    return f"{board.host}/[{index}]"


def read_iq_config(board):
    return {**iq_control.get_config(board), "modes": list(board.sensor_modes())}


def write_iq_config(board, config):
    settings = {key: value for key, value in config.items() if key != "modes"}
    if settings:
        iq_control.set_config(board, settings)
    if "modes" in config:
        board.set_sensor_modes(enumerate(config["modes"]))


@contextmanager
def steady_radar_capture(pool):
    """Use sparse Interval for role changes and calibration, then restore the trigger."""
    configs = _map(iq_control.get_config, pool.boards)
    saved = []
    for board, config in zip(pool.boards, configs):
        trigger = config.get("trigger", {})
        mode = trigger.get("mode")
        # A previous IQ demo can leave gaps between vectors. Our replay,
        # accumulation fingerprints and steering boundaries assume contiguous IQ.
        if mode in ("accumulate", "batched_accumulate") and (trigger.get("vector_period_chunks") or trigger.get("vector_offset_chunks")):
            trigger = dict(trigger, vector_period_chunks=0, vector_offset_chunks=0)
        elif mode not in ("batched_accumulate", "radar", "signal"):
            continue
        saved.append((board, trigger))
    interval = {"mode": "interval", "interval_chunks": 16384, "burst_chunks": 1}
    try:
        _map(lambda pair: iq_control.set_config(pair[0], {"trigger": interval}), saved)
        yield
    finally:
        _map(lambda pair: iq_control.set_config(pair[0], {"trigger": pair[1]}), saved)


def air_path_delays(transmitters, receivers):
    """Establish range zero from direct coupling, neglecting propagation time."""
    return {(tx, rx): 0.0 for tx in transmitters for rx in receivers}


def prepare_silent_replay(board, antennas, timeout, *, wait=_wait):
    """Wait for every replay engine to release TX before resizing its buffer."""
    antennas = list(antennas)
    recipe = dict(type="cw", frequency_hz=0, samples=1024, amplitude=0, antennas=antennas)
    deadline = time.monotonic() + timeout

    def idle(state):
        return all(sensor.get("available", True) and sensor["applied_mode"] == "iq_rx" and not sensor["enabled"] for sensor in (state["sensors"][a] for a in antennas))

    wait(board, idle, max(0, deadline - time.monotonic()))
    try:
        _waveform(board, recipe, max(0, deadline - time.monotonic()), wait=wait)
    except EspargosHTTPStatusError as error:
        if not _replay_preparation_failed(error) or time.monotonic() >= deadline:
            raise
        # A fresh ADC chunk can arrive before the controller receives the
        # corresponding TX status report. Retry only this replay-state conflict.
        time.sleep(0.1)
        wait(board, idle, max(0, deadline - time.monotonic()))
        _waveform(board, recipe, max(0, deadline - time.monotonic()), wait=wait)


def reset_radar_boards(pool, timeout=10):
    """Replace dormant replays with known silence, then hand every board to WiFi.

    Muting or switching to WiFi alone retains replay buffers. Calibration can
    later need to resize those buffers, including ones on receive-only helpers.
    Reset in RX after fresh chunks prove the engines have finished restarting;
    never temporarily enable TX. Keep connections alive for acknowledgements.
    """

    def reset(board):
        errors = []
        saved_trigger = None

        def attempt(operation, label):
            try:
                operation()
                return True
            except Exception as error:
                error.add_note(f"{board.host}: {label}")
                errors.append(error)
                return False

        def mute():
            _rpc(board, "iq/tx", {"muted": True})
            _wait(board, lambda state: all(not s["enabled"] or s["applied_amplitude"] == 0 for s in state["sensors"]), timeout)

        def wifi():
            board.set_sensor_modes("wifi", timeout=timeout)
            _wait(board, lambda state: all(s["applied_mode"] == "wifi" and not s["enabled"] for s in state["sensors"]), timeout)

        muted = attempt(mute, "could not confirm TX mute")
        attempt(lambda: iq_control.set_reference(board), "could not disable this controller's IQ reference")
        try:
            if muted and any(mode != "wifi" for mode in board.applied_sensor_modes()):
                saved_trigger = iq_control.get_config(board)["trigger"]
                # Use Interval before bringing TX lanes back into RX. A quiet
                # Signal trigger can otherwise block the replay transition.
                generation = None
                seen, ready = set(), threading.Event()

                def receive(message):
                    if message.payload.config_generation == generation:
                        seen.add(message.sensor_index)
                        if len(seen) == 8:
                            ready.set()

                subscription = board.subscribe(IQChunkPacket, receive)
                try:
                    write_iq_config(board, {"modes": ["iq_rx"] * 8, "trigger": dict(mode="interval", interval_chunks=8192, burst_chunks=1)})
                    generation = iq_control.get_rx_status(board)["config_generation"]
                    if not ready.wait(timeout):
                        missing = ", ".join(format_sensor(board, a) for a in sorted(set(range(8)) - seen))
                        raise TimeoutError(f"Sensors {missing} did not become ready for shutdown replay reset")
                    prepare_silent_replay(board, range(8), timeout)
                finally:
                    board.unsubscribe(subscription)
        except Exception as error:
            error.add_note(f"{board.host}: shutdown replay reset failed")
            errors.append(error)
        finally:
            # Also attempt the controller transition if a sensor missed its
            # first role request, then give the sensor transition one retry.
            wifi_error = len(errors)
            wifi_ready = attempt(wifi, "could not confirm WiFi shutdown")
            attempt(lambda: board.set_controller_mode("wifi"), "could not restore the WiFi controller profile")
            if not wifi_ready:
                wifi_ready = attempt(wifi, "WiFi shutdown retry failed")
                if wifi_ready:
                    del errors[wifi_error]
            if saved_trigger is not None and wifi_ready:
                attempt(lambda: iq_control.set_config(board, {"trigger": saved_trigger}), "could not restore the saved RX trigger")
        return errors

    def disable_reference(group):
        try:
            iq_control.set_reference(pool.master_for(group))
        except Exception as error:
            error.add_note(f"{group.master_host}: could not disable the reference-only controller's IQ output")
            return [error]
        return []

    actions = [(reset, board) for board in pool.boards] + [(disable_reference, group) for group in pool.clock_groups if group.reference_controller is not None]
    errors = [error for result in _map(lambda action: action[0](action[1]), actions) for error in result]
    if errors:
        raise ExceptionGroup("Radar board shutdown incomplete", errors)


def calibrate_radar_timing(pool, transmitters, path, logger):
    """Measure range zero using the configured reference or direct air path."""
    transmitters = set(transmitters)
    receivers = set(pool.sensors) - transmitters
    delays = None if path == "reference" else air_path_delays(transmitters, receivers)
    result = pool.calibrate(IQTxRxLink(path=path, known_delays_s=delays, simultaneous=min(len(transmitters), 8)))
    measured = result.diagnostics.get("delays_s", {})
    repaired = result.diagnostics.get("repaired_s", {})
    if set(measured) != transmitters:
        raise CalibrationError("Range zero did not cover every transmitter")
    logger.info("Range zero verified for %d transmitters", len(measured))
    return tuple(delay + repaired.get(sensor, 0) for sensor, delay in measured.items())


def configure_receivers(pool, config):
    """Apply the RX drawer to receiving sensors, preserving all TX settings.

    The native capture API applies lane settings and the pulse trigger in
    one request. This keeps those changes on the same capture generation.
    """
    config = dict(config)
    if "mode" in config or "modes" in config:
        raise ValueError("Change radar sensor roles in the app sidebar")
    settings = {key: config.pop(key) for key in ("rf_freq_hz", "gain_mode", "rx_gain", "expert_gain_words") if key in config}
    if settings and "receivers" in config:
        raise ValueError("Cannot combine receiver lists with array-wide RX settings")
    if isinstance(settings.get("gain_mode"), int):
        settings["gain_mode"] = ("auto", "manual", "expert")[settings["gain_mode"]]
    sensitive = {"rf_switch", "adc_decimation", "adc_source_sel", "bw_mhz", "second_chan", "filter_bw_mhz", "loopback", "tx_tone_enable"}
    with pool._lock:
        plans, invalid = [], set()
        for board in pool.boards:
            old = read_iq_config(board)
            ids = [a for a, mode in enumerate(old["modes"]) if mode == "iq_rx"]
            if not ids:
                continue
            payload = dict(config)
            if settings:
                payload["receivers"] = [dict(antid=a, **settings) for a in ids]
            elif "receivers" in payload:
                payload["receivers"] = [r for r in payload["receivers"] if r["antid"] in ids]
            if any(key in payload and payload[key] != old.get(key) for key in sensitive):
                invalid.update(Sensor(board.host, a) for a in ids)
            for receiver in payload.get("receivers", []):
                a = receiver["antid"]
                if "rf_freq_hz" in receiver and receiver["rf_freq_hz"] != old["receivers"][a]["rf_freq_hz"]:
                    invalid.add(Sensor(board.host, a))
            plans.append((board, payload))
        if invalid:
            pool.calibrations.forget(invalid, mode="iq_rx")
            pool.iq_rx._invalidate_rx_phases(invalid)
        for board, payload in plans:
            set_iq_config(board, payload)


class RadarTransmitter:
    # These are RF filter selections, independent of the 80 MSa/s DAC rate
    # and the digital chirp sweep. Match the transmit beamforming demo.
    RF_BANDWIDTHS = (0, 13, 20, 40, 60)

    def __init__(self, pool, args):
        self.pool, self.args = pool, args
        self.session = None
        self.scan_run = None
        self.scan_revision = None
        self.scan_timeline = None
        self._restore_trigger = None
        self._beam_signals = ()
        self._beam_directions = ()
        self._beam_squint = ()
        selected = set()
        for token in args.tx_sensors:
            if token in pool.names:
                board, ids = pool.names.index(token), range(8)
            else:
                name, separator, number = token.rpartition(".")
                if not separator or name not in pool.names or not number.isdigit() or not 0 <= int(number) < 8:
                    raise ValueError(f"Unknown TX sensor {token!r}; use BOARD or BOARD.ID (0–7)")
                board, ids = pool.names.index(name), [int(number)]
            selected.update((board, a) for a in ids)
        if len(selected) == len(pool.names) * 8:
            raise ValueError("Keep at least one sensor in IQ RX mode")
        self.selected = selected
        self.antennas = [Sensor(pool.hosts[b], a) for b, a in sorted(selected)]

    @property
    def selected(self):
        return self._selected

    @selected.setter
    def selected(self, value):
        self._selected = frozenset(value)
        self._receivers = tuple(tuple(a for a in range(8) if (b, a) not in self._selected) for b in range(len(self.pool.names)))

    def receivers(self, board):
        return self._receivers[board]

    @property
    def calibration_setup(self):
        """Radio and replay settings that bind a stored TX fit."""
        from radar_waveform import replay_samples

        args = self.args
        return (args.frequency_mhz, args.tx_bandwidth, args.tx_output, self.selected, replay_samples(vars(args), getattr(args, "samples", 256)))

    def configure(self):
        args = self.args
        if not math.isfinite(args.frequency_mhz) or not all(math.isfinite(x) for x in (args.tx_azimuth, args.tx_elevation)):
            raise ValueError("Frequency and steering angles must be finite")
        if not 2310 <= args.frequency_mhz <= 2640:
            raise ValueError("Frequency must be between 2310 and 2640 MHz")
        if args.tx_gain_a not in range(8) or args.tx_gain_b not in range(8):
            raise ValueError("Use RF gains A/B 0–7")
        if args.tx_bandwidth not in self.RF_BANDWIDTHS:
            raise ValueError(f"Unsupported TX RF filter {args.tx_bandwidth} MHz. " "Choose Open (0), 13, 20, 40, or 60 MHz; " "80 MSa/s is the replay rate, not an RF filter selection.")
        if args.tx_output not in ("antenna_l", "antenna_r", "reference", "isolated"):
            raise ValueError("Unknown TX output")
        if args.tx_calibration not in ("monitor", "reciprocity") or args.calibration_path not in ("reference", "antenna_l", "antenna_r"):
            raise ValueError("Unknown calibration method or path")
        if args.tx_calibration == "monitor" and args.calibration_path != "reference":
            raise ValueError("Monitor calibration requires the reference path")
        from radar_waveform import replay_samples

        replay_samples(vars(args), getattr(args, "samples", 256))
        center = round(args.frequency_mhz * 1e6)
        configs = _map(lambda b: read_iq_config(b), self.pool.boards)
        # The RX drawer skips TX-only boards. A board returning to RX must
        # adopt the aperture's current capture settings before it joins.
        receiving_boards = [b for b in range(len(configs)) if self.receivers(b)]
        surviving = [b for b in receiving_boards if any(configs[b]["modes"][a] == "iq_rx" for a in self.receivers(b))]
        prior = [b for b, config in enumerate(configs) if "iq_rx" in config["modes"]]
        receive_config = configs[(surviving or prior or receiving_boards)[0]]
        decimation = receive_config["adc_decimation"]

        # Avoid re-firing RX/TX on Start after a calibration. In particular,
        # rewriting every sensor through RX destroys the measured TX origins.
        def configure_rx(entry):
            bi, (board, config) = entry
            receivers = [dict(antid=a, rf_freq_hz=center) for a, r in enumerate(config["receivers"]) if r["rf_freq_hz"] != center]
            update = {"receivers": receivers} if receivers else {}
            if bi in receiving_boards:
                if config["adc_decimation"] != decimation:
                    update["adc_decimation"] = decimation
                if bi not in surviving and "iq_tx" in config["modes"]:
                    keys = ("capture_path", "filter_bw_mhz", "trigger")
                    update.update({k: receive_config[k] for k in keys if k in receive_config and receive_config[k] != config.get(k)})
            if "wifi" in config["modes"]:
                update["modes"] = ["iq_rx"] * 8
            elif not self.antennas and config["modes"] != ["iq_rx"] * 8:
                update["modes"] = ["iq_rx"] * 8
            if update:
                write_iq_config(board, update)

        _map(configure_rx, enumerate(zip(self.pool.boards, configs)))
        if self.antennas:
            self.session = self.pool.iq_tx
            if not all(self.session.authorization):
                raise PermissionError("Enable TX authorization in each connected board's web Settings")
            modes = [["iq_tx" if (b, a) in self.selected else "iq_rx" for a in range(8)] for b in range(len(self.pool.names))]
            rf = dict(
                frequency_hz=round(args.frequency_mhz * 1e6),
                rf_gain=dict(a=args.tx_gain_a, b=args.tx_gain_b),
                bandwidth_mhz=args.tx_bandwidth,
                output=args.tx_output,
                amplitude=1.0,
                steering=dict(phase_deg=[0] * 8, delay_samples=[0] * 8),
            )
            try:
                states = self.session.modes(modes) if any(c["modes"] != m for c, m in zip(configs, modes)) else self.session.read()
                if ensure_replay_sample_rate(self.pool, states):
                    states = self.session.read()

                def apply(pair):
                    bi, board = pair
                    changes = []
                    for a, mode in enumerate(modes[bi]):
                        if mode != "iq_tx":
                            continue
                        sensor = states[bi]["sensors"][a]
                        changed = {k: v for k, v in rf.items() if k != "steering" and sensor.get(k) != v}
                        if changed:
                            changes.append(dict(antid=a, **changed))
                    payload = {"transmitters": changes} if changes else {}
                    if states[bi]["steering"] != rf["steering"]:
                        payload["steering"] = rf["steering"]
                    if payload:
                        _rpc(board, "iq/tx", payload)
                    return bool(payload)

                if any(_map(apply, enumerate(self.pool.boards))):
                    self.session.read()
            except EspargosHTTPStatusError as error:
                raise RuntimeError(f"Applying TX RF settings failed: frequency={args.frequency_mhz} MHz, " f"RF filter={args.tx_bandwidth} MHz, gains A/B={args.tx_gain_a}/{args.tx_gain_b}, " f"output={args.tx_output}. {error}") from error

    def prepare(self, waveform=None, gain_db=None, *, mute=True):
        """Prepare muted replay from the same recipes used by the preview."""
        if self.session is None:
            raise ValueError("Choose transmit sensors in the app sidebar")
        from radar_waveform import prepare_beam, prepare_source, replay_samples

        beams = getattr(self.args, "beams", None)
        if not beams:
            # UI azimuth is positive screen-right; library u is positive screen-left.
            az, el = np.radians([self.args.tx_azimuth, self.args.tx_elevation])
            amplitude = 10 ** (gain_db / 20) if gain_db is not None else 1.0
            if not math.isfinite(amplitude) or not 0 <= amplitude <= 1.0:
                raise ValueError("TX digital gain must be at most 0 dB (amplitude ≤ 1)")
            beams = [dict(u=-np.sin(az) * np.cos(el), v=np.sin(el), squint=self.args.tx_squint, amplitude=amplitude)]
        samples = getattr(self.args, "samples", 256)
        config = vars(self.args)
        hardware_samples = replay_samples(config, samples)
        groups = getattr(self.pool, "apertures", {})
        selected = set(self.antennas)
        apertures = [[a for a in aperture.sensors if a in selected] for aperture in groups.values()] if groups else [self.antennas]
        if groups and set().union(*apertures) != selected:
            raise ValueError("Selected transmit sensors must belong to a configured aperture")
        sources = []
        reference = None
        directions = tuple(map(beam_direction, beams))
        for beam, direction in zip(beams, directions):
            if "type" in beam:
                source, _ = prepare_beam(beam, config, samples)
            else:
                source, _ = prepare_source(IQSamples(waveform), config, samples)
            if reference is None:
                reference = source.synthesize(hardware_samples)
            level = beam["amplitude"] / len(beams)
            for aperture in filter(None, apertures):
                delays = beam_delays(self.session, aperture, direction) if beam["squint"] else None
                sources.append(dict(waveform=source, amplitude=level, sensors=aperture, steering=direction, delay_samples=delays))
        signals = []
        try:
            if mute:
                self.session.mute(True)
            with self.session.update(samples=hardware_samples):
                # Update existing signals so steering retains the replay origins.
                while len(self.session.signals) > len(sources):
                    self.session.signals[-1].remove()
                for i, settings in enumerate(sources):
                    if i < len(self.session.signals):
                        signal = self.session.signals[i]
                        signal.update(**settings)
                    else:
                        signal = self.session.signals.add(**settings)
                    signals.append(signal)
        except Exception:
            self.session.mute(True)
            raise
        per_beam = len(sources) // len(beams)
        self._beam_signals = tuple(tuple(signals[start : start + per_beam]) for start in range(0, len(signals), per_beam)) if per_beam else ()
        self._beam_directions = directions
        self._beam_squint = tuple(beam["squint"] for beam in beams)
        # Beam 1 supplies the common, unsteered receive correlation reference.
        return reference

    def steer_live(self, beams):
        """Apply carrier-phase changes to the prepared signals without rebuilding replay."""
        directions = tuple(map(beam_direction, beams))
        if len(directions) != len(self._beam_signals) or tuple(beam["squint"] for beam in beams) != self._beam_squint:
            return False
        changed = [(i, direction) for i, direction in enumerate(directions) if direction != self._beam_directions[i]]
        if not changed:
            return True
        # Interactive steering updates complex weights. Squint correction also
        # changes each antenna's time delay and needs the normal waveform update.
        if any(self._beam_squint[i] for i, _ in changed):
            return False
        if any(self.pool.boards[bi].api_version < (6, 2) for bi, _ in self.selected):
            return False
        changes = {signal: direction for i, direction in changed for signal in self._beam_signals[i]}
        self.session.steer(changes).wait(timeout=0.25)
        self._beam_directions = directions
        return True

    def start(self, waveform=None, gain_db=None):
        """Start immediately; the central Sync + Calibration action measures TX/RX."""
        reference = self.prepare(waveform, gain_db, mute=False)
        self.session.mute(False)
        return reference

    def stop_scan(self):
        if self.scan_run is not None:
            self.scan_run.stop()
            self.scan_run = None
            # The last hardware direction may have advanced since the last poll.
            self._beam_directions = (None, *self._beam_directions[1:])
        if self._restore_trigger is not None:
            trigger, notify = self._restore_trigger
            configure_receivers(self.pool, {"trigger": trigger})
            notify({"trigger": trigger})
            self._restore_trigger = None
        self.scan_revision = None
        self.scan_timeline = None

    def start_scan(self, boundary, points, revision, trigger, notify):
        """Upload beam 1 once. No host command is needed between batches."""

        def generation_matches(entry):
            board, expected = entry
            return iq_control.get_rx_status(self.pool.boards[board])["config_generation"] == expected

        if not all(_map(generation_matches, boundary.generations)):
            return
        if boundary.gap_chunks == 0:
            # One extra profile interval is the smallest representable gap.
            # Wait for the new RX generation before arming the table.
            if self._restore_trigger is not None:
                raise RuntimeError("The receivers did not accept the scan gap")
            self._restore_trigger = trigger.copy(), notify
            self.scan_revision = revision
            adjusted = dict(trigger, cycle_windows=boundary.profiles + 1)
            configure_receivers(self.pool, {"trigger": adjusted})
            notify({"trigger": adjusted})
            return

        rows = ((boundary.dwell, dict.fromkeys(self._beam_signals[0], beam_direction(scan_direction(point)))) for point in points)
        program = self.session.prepare_steering(rows)
        for attempt in range(2):
            states = self.session.read()
            sensors = [states[b]["sensors"][a] for b, a in self.selected]
            if not all(s["enabled"] and s["sync_seq"] & IQ_SYNC_INFO_SEQ_MASK == boundary.sync and s["applied_sample_rate_hz"] == DAC_RATE_HZ for s in sensors):
                raise ScanGridMismatch("TX and RX do not share the scan sample grid")
            sample = boundary.target(max(map(estimated_playback_sample, sensors)) + attempt * DAC_RATE_HZ)
            if sample is None:
                raise RuntimeError("No unused samples between accumulations")
            try:
                self.scan_run = program.start(at_sample=sample, passes=None)
                break
            except RuntimeError as error:
                # The SDK cancels a partially armed run. Reuse its uploaded
                # table once with extra setup time only after confirmed cleanup.
                if attempt or not str(error).endswith("steering request rejected (0x107)") or getattr(error, "__notes__", None):
                    raise
        self.scan_revision = revision
        self.scan_timeline = ScanTimeline(boundary, sample, tuple(points))

    def scan_position(self):
        """Report only rows confirmed by all transmitters, including on table repeats."""
        run = self.scan_run
        states = run.check()
        counts = []
        for b, a in self.selected:
            sensor = states[self.pool.boards[b]]["sensors"][a]
            if not sensor["enabled"] or sensor["steer_id"] != run.id:
                raise RuntimeError(f"{self.pool.hosts[b]}/[{a}] lost the steering program")
            count = sensor["steer_applied"]
            if count and abs(sensor["applied_sample"] - (run.start_sample + (count - 1) * self.scan_timeline.boundary.dwell)) >= 64:
                raise RuntimeError(f"{self.pool.hosts[b]}/[{a}] switched outside the scheduled sample tolerance")
            counts.append(count)
        if min(counts) != max(counts) or not counts[0]:
            return None
        index = counts[0] - 1
        return index % run.program.rows, run.start_sample + index * self.scan_timeline.boundary.dwell

    def prepare_calibration_helpers(self, timeout=10):
        """Give RX-only pilot helpers a known silent source before calibration.

        Controller reboot loses its saved waveform recipes while sensors can
        retain dormant replay buffers. Such an unknown buffer cannot be resized
        for a temporary pilot. The demo owns these inactive sources and prepares
        silence explicitly in RX; selected TX waveforms remain untouched.
        """
        if self.args.tx_calibration != "reciprocity" or len(self.pool.boards) < 2 or len(self.selected) < 2 or len({bi for bi, _ in self.selected}) != 1:
            return
        logger = self.pool.iq_rx._logger

        def prepare(pair):
            bi, board = pair
            antennas = self.receivers(bi)
            if not antennas or any(tx_bi == bi for tx_bi, _ in self.selected):
                return
            saved_trigger = read_iq_config(board)["trigger"]
            # Accumulation emits different packets, and Signal can remain
            # quiet indefinitely. Calibration readiness must not depend on
            # the user's capture schedule.
            generation = None
            seen, ready = set(), threading.Event()

            def receive(message):
                if message.sensor_index in antennas and message.payload.config_generation == generation:
                    seen.add(message.sensor_index)
                    if len(seen) == len(antennas):
                        ready.set()

            subscription = board.subscribe(IQChunkPacket, receive)
            try:
                write_iq_config(board, {"trigger": dict(mode="interval", interval_chunks=8192, burst_chunks=1)})
                generation = iq_control.get_rx_status(board)["config_generation"]
                initial_wait = min(timeout, 0.8)
                if not ready.wait(initial_wait) and not seen and timeout > initial_wait:
                    self.pool.reconnect()
                if not ready.wait(min(timeout - initial_wait, 1.5)):
                    missing = ", ".join(format_sensor(board, a) for a in sorted(set(antennas) - seen))
                    raise TimeoutError(f"RX helpers {missing} did not supply current-generation interval chunks (generation {generation})")
                prepare_silent_replay(board, antennas, timeout, wait=self.session.capture.wait)
            finally:
                try:
                    board.unsubscribe(subscription)
                finally:
                    write_iq_config(board, {"trigger": saved_trigger})

        _map(prepare, enumerate(self.pool.boards))

    @property
    def rx_antennas(self):
        return [Sensor(host, a) for bi, host in enumerate(self.pool.hosts) for a in self.receivers(bi)]

    @property
    def mixed_boards(self):
        return {a.host for a in self.antennas} & {a.host for a in self.rx_antennas}

    def rx_calibration_valid(self, *, capture_valid=None):
        antennas = set(self.rx_antennas)
        center = round(self.args.frequency_mhz * 1e6)
        groups = self.pool.calibrations.select(mode="iq_rx", frequency_hz=center).groups
        coverage = {correction.state.sensor: correction.state for group in groups for correction in group.corrections}
        if not antennas or not antennas <= coverage.keys() or len(groups) != 1:
            return False
        retained = antennas < coverage.keys()
        rx_hosts = {a.host for a in antennas}
        boards = [board for board in self.pool.boards if board.host in rx_hosts]
        reports = _map(lambda board: (board.host, iq_control.get_rx_status(board)), boards)
        by_host = dict(reports)
        if not all(by_host[a.host]["boot_ids"][a.index] == coverage[a].boot_id and by_host[a.host]["coarse_synced_mask"] & (1 << a.index) for a in antennas):
            return False
        if not retained and capture_valid is True:
            return True
        return self._verify_retained_rx(boards, antennas, coverage, by_host)

    def _verify_retained_rx(self, boards, antennas, coverage, reports):
        """Check the actual sample epochs when formerly receiving lanes become TX."""
        from espargos.iq.calibration.capture import _Captures
        from espargos.iq.rx.packet import IQ_SYNC_INFO_FIRE_TIME_VALID, IQ_SYNC_INFO_GRID_SYNCED

        configs = _map(lambda b: read_iq_config(b), boards)
        changed = [(b, c["trigger"]) for b, c in zip(boards, configs) if c["trigger"]["mode"] != "interval"]

        def verify_trigger(pair):
            board, _ = pair
            write_iq_config(board, {"trigger": {"mode": "interval", "interval_chunks": 8192, "offset_chunks": 0, "burst_chunks": 1}})
            return board.host, iq_control.get_rx_status(board)["config_generation"]

        lanes = {8 * bi + a.index: a for bi, board in enumerate(boards) for a in antennas if a.host == board.host}
        capture = _Captures(boards)
        try:
            latest = dict(_map(verify_trigger, changed))
            generations = {i: latest.get(a.host, configs[i // 8]["config_generation"]) for i, a in lanes.items()}
            frames = capture.collect(list(lanes), 256, 1, 0.6, generations)
        except RuntimeError:
            return False
        finally:
            try:
                capture.close()
            finally:
                _map(lambda pair: write_iq_config(pair[0], {"trigger": pair[1]}), changed)
        synced = IQ_SYNC_INFO_FIRE_TIME_VALID | IQ_SYNC_INFO_GRID_SYNCED
        for i, a in lanes.items():
            packet = frames[i][0][0]
            if packet.sync_info & synced != synced:
                return False
            try:
                state = CalibrationState.from_iq_packet(a.host, a.index, packet, reports[a.host]["boot_ids"][a.index])
            except ValueError:
                return False
            saved = coverage[a]
            wrap_ns = round((1 << 24) * 256e9 / state.sample_rate_hz)
            if state != saved or saved.sample_origin_ns is None or (state.sample_origin_ns - saved.sample_origin_ns) % wrap_ns:
                return False
        return True

    def calibration_valid(self):
        """Check TX replay origins independently of RX and range zero."""
        if self.session is None or not self.antennas:
            return False
        states = self.session.read()
        try:
            selected = [CalibrationState.from_tx_status(self.pool.hosts[bi], states[bi]["sensors"][a]) for bi, a in sorted(self.selected)]
            self.pool.calibrations.require(selected, {"FT"})
        except (CalibrationError, KeyError, ValueError):
            return False
        return True

    def rx_grid_valid(self):
        from espargos.iq.calibration.scope import CalibrationScope

        scope = CalibrationScope(self.pool.iq_rx, self.rx_antennas)
        configs = _map(read_iq_config, scope.boards)
        sequences = {configs[bi].get("sync_seq") for bi in scope.active}
        return scope.has_grid(configs) and len(sequences) == 1

    def scan_grid_valid(self):
        configs = _map(iq_control.get_config, self.pool.boards)
        states = self.session.read()
        sequences = {c.get("sync_seq", 0) for b, c in enumerate(configs) if self.receivers(b)}
        sequences.update(states[b]["sensors"][a]["sync_seq"] for b, a in self.selected)
        return len(sequences) == 1 and bool(next(iter(sequences)))

    def calibrate_rx(self):
        """Measure receive phase without replacing TX calibration."""
        self.pool.calibrations.forget(self.rx_antennas, mode="iq_rx")
        self.pool.select(sensors=self.rx_antennas).calibrate(IQReference())

    def calibrate_joint(self):
        """Measure both apertures from one shared reference onset."""
        self.prepare_calibration_helpers()
        procedure = IQMonitor() if self.args.tx_calibration == "monitor" else IQReciprocity(path=self.args.calibration_path)
        with calibration_receive_filters(self.pool):
            self.pool.calibrate(procedure)

    def calibrate_tx(self):
        """Measure TX only, except on boards with mixed sensor roles."""
        if self.mixed_boards:
            return self.calibrate_joint()
        procedure = IQMonitor() if self.args.tx_calibration == "monitor" else IQReciprocity(path=self.args.calibration_path)
        self.pool.select(sensors=self.antennas).calibrate(procedure)

    def stop(self):
        if self.session is not None and not self.session.closed:
            try:
                self.stop_scan()
            finally:
                self.session.mute(True)
