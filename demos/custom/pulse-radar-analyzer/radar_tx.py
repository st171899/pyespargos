"""Hardware setup for the ESPARGOS pulse radar, using the IQ TX demo API."""

import math
import threading
import time
from contextlib import contextmanager

import numpy as np

from demos.custom.common.radar_trigger import set_iq_config

from espargos import Antenna
from espargos.board import EspargosHTTPStatusError
from espargos.calibration import CalibrationState
from espargos._iq_calibration.reference import _map
from espargos.iq_tx_control import _rpc, _wait, _waveform
from espargos.steering import Beamspace
from espargos.waveforms import IQSamples
from espargos.iq_tx_rx_delay import TxRxDelayCalibration, TxRxDelayMeasurementError


@contextmanager
def calibration_receive_filters(pool):
    """Match dormant TX-board RX filters for reciprocal pilot reception.

    The reference master participates regardless of its radar role. Preserve
    active RX filters and restore dormant settings even on failure. TX RF
    filters and the reference-master selection are never changed.
    """
    configs = _map(lambda board: board.iq.get_config(), pool.boards)
    bandwidths = {c["filter_bw_mhz"] for c in configs if "iq_rx" in c["modes"]}
    if len(bandwidths) != 1:
        raise ValueError("Radar calibration requires matching RX filters across receiving boards")
    bandwidth = next(iter(bandwidths))
    changed = []
    try:
        for board, config in zip(pool.boards, configs):
            if "iq_tx" in config["modes"] and "iq_rx" not in config["modes"] and config["filter_bw_mhz"] != bandwidth:
                changed.append((board, config["filter_bw_mhz"]))
                board.iq.set_config({"filter_bw_mhz": bandwidth})
        yield
    finally:
        _map(lambda pair: pair[0].iq.set_config({"filter_bw_mhz": pair[1]}), changed)


def air_path_delays(transmitters, receivers):
    """Establish range zero from direct coupling, neglecting propagation time."""
    return {(tx, rx): 0.0 for tx in transmitters for rx in receivers}


def prepare_silent_replay(board, antennas, timeout, *, wait=_wait):
    """Wait for every replay engine to release TX before resizing its buffer."""
    antennas = list(antennas)
    recipe = dict(type="cw", frequency_hz=0, samples=1024, amplitude=0, antennas=antennas)
    deadline = time.monotonic() + timeout

    def idle(state):
        return all(sensor.get("available", True) and sensor["applied_mode"] == "iq_rx" and not sensor["enabled"]
                   for sensor in (state["sensors"][a] for a in antennas))

    wait(board, idle, max(0, deadline - time.monotonic()))
    try:
        _waveform(board, recipe, max(0, deadline - time.monotonic()), wait=wait)
    except EspargosHTTPStatusError as error:
        if error.status != 409 or "prepare the user waveform in IQ RX" not in (error.body or "") or time.monotonic() >= deadline:
            raise
        # A fresh ADC chunk can arrive before the controller receives the
        # corresponding TX status report. Retry only this replay-state conflict.
        time.sleep(.1)
        wait(board, idle, max(0, deadline - time.monotonic()))
        _waveform(board, recipe, max(0, deadline - time.monotonic()), wait=wait)


def aperture_range_zero(pool, transmitters, receivers, **kwargs):
    """Measure representative antennas and verify agreement after TX correction."""
    by_host = {}
    for antenna in sorted(transmitters):
        by_host.setdefault(antenna.host, []).append(antenna)
    probes = [antennas[len(antennas) // 2] for antennas in by_host.values()]
    if len(probes) < 3:
        probes.extend(a for a in sorted(transmitters) if a not in probes)
        probes = probes[:3]
    measured = pool.select(antennas=set(receivers) | set(probes)).calibrate_tx_rx_delay(rx_gain=24, **kwargs)
    calibration = measured.calibration.select(direction="rx").merge(
        pool.calibrations.select(antennas=transmitters, direction="tx"))
    corrections = {c.state.antenna: c for group in calibration.select(direction="tx").groups for c in group.corrections}
    if corrections.keys() != transmitters:
        raise ValueError("Range zero requires calibration for the complete transmit aperture")
    # The pilot bypasses TX corrections. Compare delays only after applying
    # them and account for estimates that fall on opposite sides of a wrap.
    periods = {dict(c.state.settings)["samples"] / c.state.sample_rate_hz for c in corrections.values()}
    if len(periods) != 1 or any(dict(c.state.settings)["samples"] > 1024 for c in corrections.values()):
        raise TxRxDelayMeasurementError("No common pilot period for the transmit aperture", reason="group_disagreement")
    period = periods.pop()
    samples = np.array([measured.delays_s[a] + corrections[a].delay_s for a in probes])
    relative = (samples - samples[0] + period / 2) % period - period / 2
    rx_rate = calibration.select(direction="rx").groups[0].corrections[0].state.sample_rate_hz
    median = np.median(relative)
    deviation = float(np.max(np.abs(relative - median)) * rx_rate)
    if deviation > 1:
        raise TxRxDelayMeasurementError(f"Corrected range-zero probe differs from the median by {deviation:.2f} RX samples", reason="group_disagreement")
    zero = samples[0] + median
    delays = {a: float((zero - c.delay_s) % period) for a, c in corrections.items()}
    return TxRxDelayCalibration(calibration, delays)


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
                raise TimeoutError(f"{board.host}: sensors {sorted(set(range(8)) - seen)} did not become ready for shutdown replay reset")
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
    """Use independent agreeing probes to find range zero, with a per-TX fallback."""
    kwargs = {"path": path}
    transmitters = set(transmitters)
    if path != "reference":
        receivers = set(pool.antennas) - transmitters
        kwargs["reference_delays_s"] = air_path_delays(transmitters, receivers)
        representative = False
        if len(transmitters) > 3:
            started = time.monotonic()
            try:
                result = pool.calibrate_tx_rx_delay(**kwargs, method="interleaved", rx_gain=24)
            except TxRxDelayMeasurementError as error:
                logger.info("Interleaved range zero unavailable after %.2f s [%s]: %s",
                            time.monotonic() - started, error.reason, error)
                # The representative-antenna check also needs short replay
                # buffers. Skip it when replay settings ruled out interleaving.
                representative = (error.reason != "unsupported"
                                  and not ({a.host for a in transmitters} & {a.host for a in receivers}))
            else:
                logger.info("Range zero verified with interleaved pilots on all %d transmitters", len(transmitters))
                return result
        if representative:
            started = time.monotonic()
            try:
                result = aperture_range_zero(pool, transmitters, receivers, **kwargs)
            except TxRxDelayMeasurementError as error:
                logger.info("Aperture range-zero probes failed after %.2f s [%s]: %s",
                            time.monotonic() - started, error.reason, error)
            else:
                logger.info("Range zero verified across the transmit apertures")
                return result
    elif len(transmitters) > 3:
        started = time.monotonic()
        try:
            return pool.calibrate_tx_rx_delay(
                **kwargs, method="group", rx_gain=24, max_probes=8,
            )
        except TxRxDelayMeasurementError as error:
            if error.reason != "group_disagreement":
                raise
            logger.info("Group range zero did not agree after %.2f s: %s", time.monotonic() - started, error)
    logger.info("Measuring range zero individually for %d transmitters", len(transmitters))
    gain, attempted = 24, set()
    while gain not in attempted:
        attempted.add(gain)
        try:
            return pool.calibrate_tx_rx_delay(**kwargs, rx_gain=gain)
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


def configure_receivers(pool, config):
    """Apply the RX drawer to receiving sensors, preserving all TX settings.

    Pool.configure requires an exclusively RX selection for gain/sample rate,
    and whole boards for routing/rate. Mixed boards therefore use the native
    capture API, whose rate and RF switch configure the receive path only.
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
            pool.iq._calibration = None
        for board, payload in plans:
            set_iq_config(board, payload)


class RadarTransmitter:
    # These are RF filter selections, independent of the 80 MSa/s DAC rate
    # and the digital chirp sweep. Match the transmit beamforming demo.
    RF_BANDWIDTHS = (0, 13, 20, 40, 60)

    def __init__(self, pool, args):
        self.pool, self.args = pool, args
        self.session = None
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
        self._receivers = tuple(tuple(a for a in range(8) if (b,a) not in self._selected)
                                for b in range(len(self.pool.names)))

    def receivers(self, board):
        return self._receivers[board]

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
        # A TX-only board can retain a different ADC rate because the RX
        # drawer correctly skips it. When it rejoins RX, use the rate of the
        # first existing receiver that remains RX (or the first new receiver
        # at startup). This demo calibrates all receiving boards together.
        receiving_boards = [b for b in range(len(configs)) if self.receivers(b)]
        rate_board = next((b for b in receiving_boards if any(
            configs[b]["modes"][a] == "iq_rx" for a in self.receivers(b))), receiving_boards[0])
        decimation = configs[rate_board]["adc_decimation"]
        # Avoid re-firing RX/TX on Start after a calibration. In particular,
        # rewriting every sensor through RX destroys the measured TX origins.
        for bi, (board, config) in enumerate(zip(self.pool.boards, configs)):
            receivers = [dict(antid=a, rf_freq_hz=center) for a, r in enumerate(config["receivers"]) if r["rf_freq_hz"] != center]
            update = {"receivers": receivers} if receivers else {}
            if bi in receiving_boards and config["adc_decimation"] != decimation:
                update["adc_decimation"] = decimation
            if "wifi" in config["modes"]:
                update["modes"] = ["iq_rx"] * 8
            if update:
                board.iq.set_config(update)
        if self.antennas:
            self.session = self.pool.tx
            if not all(self.session.authorization):
                raise PermissionError("Enable TX authorization in each connected board's web Settings")
            modes = [["iq_tx" if (b, a) in self.selected else "iq_rx" for a in range(8)] for b in range(len(self.pool.names))]
            if any(c["modes"] != m for c, m in zip(configs, modes)):
                self.session.modes(modes)
            rf = dict(
                frequency_hz=round(args.frequency_mhz * 1e6),
                rf_gain=dict(a=args.tx_gain_a, b=args.tx_gain_b),
                bandwidth_mhz=args.tx_bandwidth,
                output=args.tx_output,
                amplitude=1.0,
                steering=dict(phase_deg=[0] * 8, delay_samples=[0] * 8),
            )
            try:
                states = self.session.read()

                def apply(pair):
                    bi, board = pair
                    changes = []
                    for b, a in sorted(self.selected):
                        if b != bi:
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

                _map(apply, enumerate(self.pool.boards))
                self.session.read()
            except EspargosHTTPStatusError as error:
                raise RuntimeError(f"Applying TX RF settings failed: frequency={args.frequency_mhz} MHz, " f"RF filter={args.tx_bandwidth} MHz, gains A/B={args.tx_gain_a}/{args.tx_gain_b}, " f"output={args.tx_output}. {error}") from error
        else:
            for board, config in zip(self.pool.boards, configs):
                if config["modes"] != ["iq_rx"] * 8:
                    board.iq.set_config({"modes": ["iq_rx"] * 8})

    def prepare(self, waveform, gain_db, *, mute=True):
        """Prepare a muted replay without measuring or invalidating its timing."""
        if self.session is None:
            raise ValueError("Choose transmit sensors in the app sidebar")
        amplitude = 10 ** (gain_db / 20)
        if not math.isfinite(amplitude) or not 0 < amplitude <= 1.0:
            raise ValueError("TX digital gain must be at most 0 dB (amplitude ≤ 1)")
        from demos.custom.common.iq_tx_waveform import synthesized_waveform

        beams = getattr(self.args, "beams", None)
        if not beams:
            # UI azimuth is positive screen-right; library u is positive screen-left.
            az, el = np.radians([self.args.tx_azimuth, self.args.tx_elevation])
            beams = [dict(u=-np.sin(az)*np.cos(el), v=np.sin(el), squint=self.args.tx_squint, amplitude=1)]
        editor = getattr(self.args, "waveform_editor", False)
        samples = getattr(self.args, "samples", 256)
        from radar_waveform import replay_samples, prepare_source
        hardware_samples = replay_samples(vars(self.args), samples)
        sources = []
        reference = None
        for beam in beams:
            if hasattr(self.args, "chirp_frames") and getattr(self.args, "beams", None):
                from radar_waveform import beam_source
                source = beam_source(beam, vars(self.args), samples)
            else:
                source = (IQSamples.from_file(beam["file"], normalize=True) if beam["type"] == "file" else synthesized_waveform(beam)) if editor else IQSamples(waveform)
            source, native = prepare_source(source, vars(self.args), samples)
            if reference is None:
                reference = native
            u, v = beam["u"], beam["v"]
            az = float(np.degrees(np.arctan2(u, np.sqrt(max(0, 1-u*u-v*v)))))
            el = float(np.degrees(np.arcsin(np.clip(v, -1, 1))))
            sources.append(dict(waveform=source, amplitude=(beam["amplitude"] if getattr(self.args, "beams", None) else amplitude)/len(beams),
                                antennas=self.antennas, steering=Beamspace(azimuth_deg=az, elevation_deg=el, squint=beam["squint"])))
        try:
            if mute:
                self.session.mute(True)
            with self.session.update(samples=hardware_samples):
                # Update existing signals so steering retains the replay origins.
                while len(self.session.signals) > len(sources):
                    self.session.signals[-1].remove()
                for i, settings in enumerate(sources):
                    if i < len(self.session.signals):
                        self.session.signals[i].update(**settings)
                    else:
                        self.session.signals.add(**settings)
        except Exception:
            self.session.mute(True)
            raise
        # Beam 1 supplies the common, unsteered receive correlation reference.
        return reference

    def start(self, waveform, gain_db):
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
                if not ready.wait(timeout):
                    missing = sorted(set(antennas) - seen)
                    raise TimeoutError(f"{board.host}: RX helpers {missing} did not supply current-generation " f"interval chunks (generation {generation})")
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
        if (receiver.calibration is None or capture_valid is False
                or receiver.calibration_center_frequency != round(self.args.frequency_mhz * 1e6)):
            return False
        antennas = self.rx_antennas
        groups = self.pool.calibrations.select(direction="rx").groups
        coverage = {correction.state.antenna: correction.state for group in groups for correction in group.corrections}
        if set(coverage) != set(antennas) or len(groups) != 1:
            return False
        rx_hosts = {a.host for a in antennas}
        boards = [board for board in self.pool.boards if board.host in rx_hosts]
        reports = _map(lambda board: (board.host, board.iq.get_rx_status()), boards)
        by_host = dict(reports)
        return all(by_host[a.host]["boot_ids"][a.antid] == coverage[a].boot_id
                   and by_host[a.host]["coarse_synced_mask"] & (1 << a.antid) for a in antennas)

    def calibration_valid(self):
        """Check TX replay origins independently of RX and range zero."""
        if self.session is None or not self.antennas:
            return False
        states = self.session.read()
        try:
            selected = [CalibrationState.from_tx_status(self.pool.hosts[bi], states[bi]["sensors"][a]) for bi, a in sorted(self.selected)]
        except ValueError:
            return False
        return self.pool.calibrations.covers(selected)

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
                configs = _map(lambda board: board.iq.get_config(), self.pool.boards)
                if not scope.has_grid(configs):
                    raise ValueError("Run Sync + Calibration first to establish the mixed-board grid")
                calibrate_receivers(receiver, round(self.args.frequency_mhz * 1e6),
                                    scope=scope, **self.pool.reference_cables)
                self.pool.calibrations = self.pool.calibrations.merge(snapshot(receiver, scope=scope))
                return
            self.pool.select(antennas=self.rx_antennas).calibrate(per_board=False)

    def calibrate_joint(self):
        """Measure both apertures from one shared reference onset."""
        with self.pool._lock:
            self.pool.calibrations = self.pool.calibrations.without(self.pool.antennas)
            self.prepare_calibration_helpers()
            with calibration_receive_filters(self.pool):
                self.pool.calibrate(tx_method="reciprocity", path=self.args.calibration_path, per_board=False)

    def calibrate_tx(self):
        """Measure the transmit aperture, retaining the independent RX model."""
        with self.pool._lock:
            receiver = self.pool.iq
            self.pool.calibrations = self.pool.calibrations.select(direction="rx")
            args = dict(tx_method=self.args.tx_calibration, path=self.args.calibration_path, per_board=False)
            if self.mixed_boards:
                # The firmware cannot acquire a new board-wide grid while
                # other lanes on that board remain in TX/RX.
                self.pool.calibrations = self.pool.calibrations.without(self.pool.antennas)
                self.prepare_calibration_helpers()
                with calibration_receive_filters(self.pool):
                    self.pool.calibrate(**args)
                return

            attributes = ("_calibration", "_calibration_epoch", "_calibration_grid_origin",
                          "_calibration_center_frequency", "_calibration_sample_rate")
            rx_model = {key: getattr(receiver, key) for key in attributes}
            # The TX scope temporarily uses its own antennas as RX pilots.
            # Widen their dormant filters without changing the live RX aperture.
            tx_hosts = {a.host for a in self.antennas}
            boards = [board for board in self.pool.boards if board.host in tx_hosts]
            configs = _map(lambda board: board.iq.get_config(), boards)
            changes = [(board, config["filter_bw_mhz"]) for board, config in zip(boards, configs)
                       if 0 < config["filter_bw_mhz"] < 40]
            try:
                _map(lambda pair: pair[0].iq.set_config({"filter_bw_mhz": 40}), changes)
                self.pool.select(antennas=self.antennas).calibrate(**args)
            finally:
                for key, value in rx_model.items():
                    setattr(receiver, key, value)
                _map(lambda pair: pair[0].iq.set_config({"filter_bw_mhz": pair[1]}), changes)

    def stop(self):
        if self.session is not None:
            self.session.mute(True)
