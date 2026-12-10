"""Hardware setup for the ESPARGOS pulse radar, using the IQ TX demo API."""

import copy
import math
import threading
import time
from contextlib import contextmanager

import numpy as np

from demos.custom.common.iq_calibration import ensure_replay_sample_rate, measure_tx_rx_timing
from demos.custom.common.radar_trigger import set_iq_config

from espargos import Antenna
from espargos.board import EspargosHTTPStatusError
from espargos.calibration import CalibrationState
from espargos._iq_calibration.reference import _map, reconnect_stream
from espargos.iq_tx_control import _replay_preparation_failed, _rpc, _wait, _waveform
from espargos.sensor import format_sensor
from espargos.steering import Beamspace
from espargos.waveforms import IQSamples


@contextmanager
def calibration_receive_filters(pool):
    """Temporarily use the live RX rate and filter on dormant pilot receivers."""
    configs = _map(lambda board: board.iq.get_config(), pool.boards)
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
        _map(lambda item: item[0].iq.set_config(item[1]), changed)
        yield
    finally:
        _map(lambda item: item[0].iq.set_config(item[2]), changed)


def air_path_delays(transmitters, receivers):
    """Establish range zero from direct coupling, neglecting propagation time."""
    return {(tx, rx): 0.0 for tx in transmitters for rx in receivers}


def beam_direction(beam):
    u, v = beam["u"], beam["v"]
    azimuth = np.degrees(np.arctan2(u, np.sqrt(max(0, 1 - u * u - v * v))))
    elevation = np.degrees(np.arcsin(np.clip(v, -1, 1)))
    return Beamspace(azimuth_deg=float(azimuth), elevation_deg=float(elevation), squint=beam["squint"])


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
        subscription = None
        saved_trigger = None
        try:
            _rpc(board, "iq/tx", {"muted": True})
            board.iq.set_reference()
            saved_trigger = board.iq.get_config()["trigger"]
            generation = None
            seen, ready = set(), threading.Event()

            def receive(message):
                if message.payload.config_generation == generation:
                    seen.add(message.antenna_id)
                    if seen.issuperset(range(8)):
                        ready.set()

            subscription = board.iq.subscribe_chunks(receive)
            board.iq.set_config({"modes": ["iq_rx"] * 8, "trigger": dict(mode="interval", interval_chunks=8192, burst_chunks=1)})
            generation = board.iq.get_config()["config_generation"]
            if not ready.wait(timeout):
                missing = ", ".join(format_sensor(board, a) for a in sorted(set(range(8)) - seen))
                raise TimeoutError(f"Sensors {missing} did not become ready for shutdown replay reset")
            prepare_silent_replay(board, range(8), timeout)
        except Exception as error:
            error.add_note(f"{board.host}: shutdown replay reset failed")
            errors.append(error)
        finally:
            # Each cleanup is independent: one unreachable board or failed
            # unsubscribe must not prevent the others from returning to WiFi.
            if subscription is not None:
                try:
                    board.iq.unsubscribe(subscription)
                except Exception as error:
                    errors.append(error)
            try:
                config = {"modes": ["wifi"] * 8}
                if saved_trigger is not None:
                    config["trigger"] = saved_trigger
                board.iq.set_config(config)
                _wait(board, lambda state: all(s["applied_mode"] == "wifi" and not s["enabled"] for s in state["sensors"]), timeout)
            except Exception as error:
                error.add_note(f"{board.host}: could not confirm WiFi shutdown")
                errors.append(error)
        return errors

    errors = [error for result in _map(reset, pool.boards) for error in result]
    if errors:
        raise ExceptionGroup("Radar board shutdown incomplete", errors)


def calibrate_radar_timing(pool, transmitters, path, logger):
    """Measure range zero using the configured reference or direct air path."""
    transmitters = set(transmitters)
    delays = None if path == "reference" else air_path_delays(transmitters, set(pool.antennas) - transmitters)
    return measure_tx_rx_timing(pool, len(transmitters), path=path, reference_delays_s=delays, logger=logger)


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
            old = board.iq.get_config()
            ids = [a for a, mode in enumerate(old["modes"]) if mode == "iq_rx"]
            if not ids:
                continue
            payload = dict(config)
            if settings:
                payload["receivers"] = [dict(antid=a, **settings) for a in ids]
            elif "receivers" in payload:
                payload["receivers"] = [r for r in payload["receivers"] if r["antid"] in ids]
            if any(key in payload and payload[key] != old.get(key) for key in sensitive):
                invalid.update(Antenna(board.host, a) for a in ids)
            for receiver in payload.get("receivers", []):
                a = receiver["antid"]
                if "rf_freq_hz" in receiver and receiver["rf_freq_hz"] != old["receivers"][a]["rf_freq_hz"]:
                    invalid.add(Antenna(board.host, a))
            plans.append((board, payload))
        if invalid:
            pool.calibrations = pool.calibrations.without(invalid)
            pool.iq._invalidate_rx_phases(invalid)
        for board, payload in plans:
            set_iq_config(board, payload)


class RadarTransmitter:
    # These are RF filter selections, independent of the 80 MSa/s DAC rate
    # and the digital chirp sweep. Match the transmit beamforming demo.
    RF_BANDWIDTHS = (0, 13, 20, 40, 60)

    def __init__(self, pool, args):
        self.pool, self.args = pool, args
        self.session = None
        self._beam_signals = ()
        self._beam_directions = ()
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
        self.antennas = [Antenna(pool.hosts[b], a) for b, a in sorted(selected)]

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
        configs = _map(lambda b: b.iq.get_config(), self.pool.boards)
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
                board.iq.set_config(update)

        _map(configure_rx, enumerate(zip(self.pool.boards, configs)))
        if self.antennas:
            self.session = self.pool.tx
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
        apertures = [[a for a in aperture.antennas if a in selected] for aperture in groups.values()] if groups else [self.antennas]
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
            sources.extend(dict(waveform=source, amplitude=level, antennas=aperture, steering=direction) for aperture in apertures if aperture)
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
        # Beam 1 supplies the common, unsteered receive correlation reference.
        return reference

    def steer_live(self, beams):
        """Apply carrier-phase changes to the prepared signals without rebuilding replay."""
        directions = tuple(map(beam_direction, beams))
        if len(directions) != len(self._beam_signals):
            return False
        changed = [(i, direction) for i, direction in enumerate(directions) if direction != self._beam_directions[i]]
        if not changed:
            return True
        # Interactive steering updates complex weights. Squint correction also
        # changes each antenna's time delay and needs the normal waveform update.
        if any(direction.squint or self._beam_directions[i].squint for i, direction in changed):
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

    def prepare_calibration_helpers(self, timeout=10):
        """Give RX-only pilot helpers a known silent source before calibration.

        Controller reboot loses its saved waveform recipes while sensors can
        retain dormant replay buffers. Such an unknown buffer cannot be resized
        for a temporary pilot. The demo owns these inactive sources and prepares
        silence explicitly in RX; selected TX waveforms remain untouched.
        """
        if self.args.tx_calibration != "reciprocity" or len(self.pool.boards) < 2 or len(self.selected) < 2 or len({bi for bi, _ in self.selected}) != 1:
            return
        logger = self.pool.iq._logger

        def prepare(pair):
            bi, board = pair
            antennas = self.receivers(bi)
            if not antennas or any(tx_bi == bi for tx_bi, _ in self.selected):
                return
            saved_trigger = board.iq.get_config()["trigger"]
            # Accumulation emits different packets, and Signal can remain
            # quiet indefinitely. Calibration readiness must not depend on
            # the user's capture schedule.
            generation = None
            seen, ready = set(), threading.Event()

            def receive(message):
                if message.antenna_id in antennas and message.payload.config_generation == generation:
                    seen.add(message.antenna_id)
                    if len(seen) == len(antennas):
                        ready.set()

            subscription = board.iq.subscribe_chunks(receive)
            try:
                board.iq.set_config({"trigger": dict(mode="interval", interval_chunks=8192, burst_chunks=1)})
                generation = board.iq.get_config()["config_generation"]
                initial_wait = min(timeout, 0.8)
                if not ready.wait(initial_wait) and not seen and timeout > initial_wait:
                    reconnect_stream(board, self.pool._transports, logger)
                if not ready.wait(min(timeout - initial_wait, 1.5)):
                    missing = ", ".join(format_sensor(board, a) for a in sorted(set(antennas) - seen))
                    raise TimeoutError(f"RX helpers {missing} did not supply current-generation interval chunks (generation {generation})")
                prepare_silent_replay(board, antennas, timeout, wait=self.session.capture.wait)
            finally:
                try:
                    board.iq.unsubscribe(subscription)
                finally:
                    board.iq.set_config({"trigger": saved_trigger})

        _map(prepare, enumerate(self.pool.boards))

    @property
    def rx_antennas(self):
        return [Antenna(host, a) for bi, host in enumerate(self.pool.hosts) for a in self.receivers(bi)]

    @property
    def mixed_boards(self):
        return {a.host for a in self.antennas} & {a.host for a in self.rx_antennas}

    def rx_calibration_valid(self, *, capture_valid=None):
        receiver = self.pool.iq
        if receiver.calibration is None or receiver.calibration_center_frequency != round(self.args.frequency_mhz * 1e6):
            return False
        antennas = set(self.rx_antennas)
        groups = self.pool.calibrations.select(direction="rx").groups
        coverage = {correction.state.antenna: correction.state for group in groups for correction in group.corrections}
        if not antennas or not antennas <= coverage.keys() or len(groups) != 1:
            return False
        retained = antennas < coverage.keys()
        rx_hosts = {a.host for a in antennas}
        boards = [board for board in self.pool.boards if board.host in rx_hosts]
        reports = _map(lambda board: (board.host, board.iq.get_rx_status()), boards)
        by_host = dict(reports)
        if not all(by_host[a.host]["boot_ids"][a.antid] == coverage[a].boot_id and by_host[a.host]["coarse_synced_mask"] & (1 << a.antid) for a in antennas):
            return False
        if not retained and capture_valid is True:
            return True
        return self._verify_retained_rx(boards, antennas, coverage, by_host)

    def _verify_retained_rx(self, boards, antennas, coverage, reports):
        """Check the actual sample epochs when formerly receiving lanes become TX."""
        from espargos._iq_calibration.capture import _Captures
        from espargos.iq_packet import IQ_SYNC_INFO_FIRE_TIME_VALID, IQ_SYNC_INFO_GRID_SYNCED

        configs = _map(lambda b: b.iq.get_config(), boards)
        changed = [(b, c["trigger"]) for b, c in zip(boards, configs) if c["trigger"]["mode"] != "interval"]

        def verify_trigger(pair):
            board, _ = pair
            board.iq.set_config({"trigger": {"mode": "interval", "interval_chunks": 8192, "offset_chunks": 0, "burst_chunks": 1}})
            return board.host, board.iq.get_rx_status()["config_generation"]

        lanes = {8 * bi + a.antid: a for bi, board in enumerate(boards) for a in antennas if a.host == board.host}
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
                _map(lambda pair: pair[0].iq.set_config({"trigger": pair[1]}), changed)
        synced = IQ_SYNC_INFO_FIRE_TIME_VALID | IQ_SYNC_INFO_GRID_SYNCED
        for i, a in lanes.items():
            packet = frames[i][0][0]
            if packet.sync_info & synced != synced:
                return False
            try:
                state = CalibrationState.from_iq_packet(a.host, a.antid, packet, reports[a.host]["boot_ids"][a.antid])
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
            self.pool.calibrations.require_coherent(selected)
        except (KeyError, ValueError):
            return False
        return True

    def rx_grid_valid(self):
        from espargos._iq_calibration.scope import CalibrationScope

        scope = CalibrationScope(self.pool.iq, self.rx_antennas)
        configs = _map(lambda board: board.iq.get_config(), scope.boards)
        sequences = {configs[bi].get("sync_seq") for bi in scope.active}
        return scope.has_grid(configs) and len(sequences) == 1

    def calibrate_rx(self):
        """Measure the receive aperture without changing the TX aperture."""
        with self.pool._lock:
            self.pool.calibrations = self.pool.calibrations.select(direction="tx")
            if self.mixed_boards:
                from espargos.iq_rx_refinement import calibrate_receivers
                from espargos._iq_calibration.orchestration import snapshot
                from espargos._iq_calibration.scope import CalibrationScope

                receiver = self.pool.iq
                scope = CalibrationScope(receiver, self.rx_antennas)
                if not self.rx_grid_valid():
                    raise ValueError("Run Sync + Calibration first to establish the mixed-board grid")
                calibrate_receivers(receiver, round(self.args.frequency_mhz * 1e6), scope=scope, **self.pool.reference_cables)
                self.pool.calibrations = self.pool.calibrations.merge(snapshot(receiver, scope=scope))
                return
            self.pool.select(antennas=self.rx_antennas).calibrate()

    def calibrate_joint(self):
        """Measure both apertures from one shared reference onset."""
        with self.pool._lock:
            self.pool.calibrations = self.pool.calibrations.without(self.pool.antennas)
            self.prepare_calibration_helpers()
            with calibration_receive_filters(self.pool):
                self.pool.calibrate(tx_method="reciprocity", path=self.args.calibration_path, reference_attempts=2)

    def calibrate_tx(self):
        """Measure the transmit aperture, retaining the independent RX model."""
        with self.pool._lock:
            receiver = self.pool.iq
            self.pool.calibrations = self.pool.calibrations.select(direction="rx")
            args = dict(tx_method=self.args.tx_calibration, path=self.args.calibration_path)
            if self.mixed_boards:
                # The firmware cannot acquire a new board-wide grid while
                # other lanes on that board remain in TX/RX.
                self.pool.calibrations = self.pool.calibrations.without(self.pool.antennas)
                self.prepare_calibration_helpers()
                with calibration_receive_filters(self.pool):
                    self.pool.calibrate(**args)
                return

            clock_group = self.pool._operation_clock()
            rx_model = copy.copy(receiver._fit(clock_group))
            # The TX scope temporarily uses its own antennas as RX pilots.
            # Widen their dormant filters without changing the live RX aperture.
            tx_hosts = {a.host for a in self.antennas}
            boards = [board for board in self.pool.boards if board.host in tx_hosts]
            configs = _map(lambda board: board.iq.get_config(), boards)
            changes = [(board, config["filter_bw_mhz"]) for board, config in zip(boards, configs) if 0 < config["filter_bw_mhz"] < 40]
            try:
                _map(lambda pair: pair[0].iq.set_config({"filter_bw_mhz": 40}), changes)
                self.pool.select(antennas=self.antennas).calibrate(**args)
            finally:
                receiver._fits[clock_group] = rx_model
                _map(lambda pair: pair[0].iq.set_config({"filter_bw_mhz": pair[1]}), changes)

    def stop(self):
        if self.session is not None and not self.session.closed:
            self.session.mute(True)
