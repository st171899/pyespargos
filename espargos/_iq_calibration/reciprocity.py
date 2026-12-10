"""TX calibration using reciprocal links between sensors.

After RX synchronization, sensors take turns transmitting and receiving pilots.
Ratios of RX-corrected measurements in both directions cancel the reciprocal
propagation response and determine relative TX phase and delay corrections.
Pilots use REF by default, or ``antenna_l`` / ``antenna_r`` for over-the-air links.

Unlike ``monitor``, this method uses sensor receivers rather
than the controller's monitor. REF signals travel between splitter outputs,
so no reverse RF path through the amplifier to the controller is needed.
The sensor links must provide sufficient reciprocal connectivity.

Configure IQ TX roles and source waveforms before calling ``IQReceiver.calibrate_tx``.
The boards must share their sample clock and REF source.
"""

import copy
import time
import numpy as np

from .reference import _map, sensor_label
from . import tx_settings
from .reciprocity_fit import DisconnectedLinks, additional_reference, fit_links, validate_links
from .capture import _Captures, _grid_origin
from .. import gain_phase_calibration
from ..iq_tx_control import CalibrationMeasurementError, CalibrationReplayError, _rpc, _wait, _waveform

_OTA_PHASE_SHIFT_DEG = 3.0
_OTA_MAX_LINK_SHIFT_DEG = 8.0
_OTA_CAPTURE_ATTEMPTS = 4


class _RetryWithMoreHelpers(RuntimeError):
    def __init__(self, message, helper_scope):
        super().__init__(message)
        self.helper_scope = helper_scope


def _aperture_helpers(owner, tx_board, helpers):
    for aperture in owner.apertures.values():
        hosts = {a.host for a in aperture.antennas}
        if owner.hosts[tx_board] in hosts:
            nearby = [helper for helper in helpers if owner.hosts[helper[0]] in hosts]
            return nearby or helpers
    return helpers


def _restore_pilots(board, board_index, pilots, saved_tx, timeout, wait):
    """Restore prepared replay sources, including RX helpers' dormant buffers.

    Calibration pilots use a temporary buffer. A helper without a saved replay
    source stays in RX; it has no source waveform to restore.
    """
    groups = {}
    for bi, antenna in sorted(pilots):
        if bi == board_index:
            samples = saved_tx[bi]["sensors"][antenna]["samples"]
            if samples:
                groups.setdefault(samples, []).append(antenna)
    for samples, antennas in groups.items():
        _waveform(board, {"type": "restore", "samples": samples, "antennas": antennas}, timeout, wait=wait)


def _round_phase_shift_deg(first, second, valid):
    """Measure common phase movement over the overlapping pilot tones."""
    cross = np.sum(second[valid] * np.conj(first[valid]))
    return float(abs(np.angle(cross, deg=True)))


def _stable_pilot_links(first, second, valid):
    """Screen individual links using only the two pre-validation capture sets."""
    cross = np.sum(np.where(valid, second * first.conj(), 0), axis=0)
    return (np.count_nonzero(valid, axis=0) >= 6) & (abs(cross) > 0) & (abs(np.angle(cross, deg=True)) <= _OTA_MAX_LINK_SHIFT_DEG)


def _pilot_retry_pairs(groups, participants, response, valid, validation, validation_valid):
    """Locate a changed pilot direction so recovery can keep the reference grid."""
    shared = valid & validation_valid
    cross = np.sum(np.where(shared, validation * response.conj(), 0), axis=0)
    shifts = np.where(np.count_nonzero(shared, axis=0) >= 6, abs(np.angle(cross, deg=True)), 0)
    receivers = {}
    for i, (bi, _) in enumerate(participants):
        receivers.setdefault(bi, []).append(i)
    pairs = []
    for group in groups:
        for bi, lanes in receivers.items():
            residual = shifts[np.ix_(lanes, group)]
            score = float(residual.max(initial=0))
            if score > _OTA_PHASE_SHIFT_DEG:
                pairs.append((score, group, bi))
    return sorted(pairs, key=lambda pair: pair[0], reverse=True)[:2]


def _pilot_spectra(frames, period, repeats, bins, reference_ns, phase, frequencies, *, compensate_gain=False):
    """Reduce disjoint groups of pilot captures to coherent spectra."""
    starts = [frame[0] for frame in frames]
    samples = np.stack([np.concatenate([packet.decode_iq() for packet in frame]) for frame in frames])
    clean = np.maximum(abs(samples.real).max(axis=-1), abs(samples.imag).max(axis=-1)) < 500
    clean &= [all(packet.fire_time_ns == start.fire_time_ns for packet in frame) for start, frame in zip(starts, frames)]
    if compensate_gain and getattr(starts[0], "capture_path", "wifi") == "wifi":
        gains = np.stack([np.concatenate([packet.sample_rx_gain() for packet in frame]) for frame in frames])
        known = gains.max(axis=-1) < len(gain_phase_calibration.GAIN_PHASE_SHIFT_BY_GAIN_RAD)
        samples[known] = gain_phase_calibration.apply(samples[known], gains[known])
    delta_ns = np.array([start.fire_time_ns - reference_ns + (start.chunk_counter % (period // 256)) * 3200 for start in starts])
    delta = (delta_ns + period * 6.25) % (period * 12.5) - period * 6.25
    spectra = np.fft.fft(samples, axis=-1)[:, bins % period] / period
    spectra = spectra * np.exp(-1j * (phase + 2 * np.pi * frequencies * delta[:, None] * 1e-9))
    for start in range(0, len(frames), repeats):
        window = slice(start, start + repeats)
        if not clean[window].all():
            yield None
            continue
        half = spectra[window]
        mean = half.mean(axis=0)
        yield mean, abs(mean) ** 2 > 0.9 * np.mean(abs(half) ** 2, axis=0)


def calibrate(pool, **kwargs):
    """Measure TX reciprocity, broadening the helper aperture if needed."""
    helper_scope = "direct"
    while True:
        try:
            return _calibrate(pool, helper_scope=helper_scope, **kwargs)
        except _RetryWithMoreHelpers as error:
            helper_scope = error.helper_scope
            pool._logger.info("Retrying reciprocal calibration with %s helper boards: %s", helper_scope, error)


def _calibrate(pool, *, rx_gain=None, cable_lengths=None, cable_velocity_factors=None, timeout=10.0, pilot_output="reference", scope=None, helper_scope, reference_attempts=None):
    """Calibrate the currently selected transmitters and restore RX/TX operation.

    Selected transmitters need a waveform with a common replay length and
    center frequency. Active receivers must use that frequency too. This
    preserves uploaded/synthesized waveforms, gain, steering and mute settings.
    With one transmitter it verifies the grid and running replay, which define
    the relative phase and delay reference without a reciprocal exchange.
    On failure transmitters become silent receivers, and calibration is invalid.

    Returns per-board calibration dictionaries and link-fit residuals. The
    corrections are already applied. RX calibration remains available on the
    pool for sensors restored to IQ RX mode.

    Pilots use REF by default. Select ``antenna_l`` or ``antenna_r`` explicitly
    for over-the-air calibration. Both directions use the selected RF path.
    """
    started = time.monotonic()
    routes = {"reference": 1, "antenna_r": 2, "antenna_l": 3}
    if pilot_output not in routes:
        raise ValueError(f"pilot_output must be one of {tuple(routes)}")
    if pool._calibrating:
        raise RuntimeError("Calibration is already running")
    from .scope import CalibrationScope

    scope = scope or CalibrationScope(pool)
    boards = pool.boards
    saved_rx, saved_tx = tx_settings.snapshot(boards)
    targets = [(bi, a) for bi, a in scope.pairs if saved_rx[bi]["modes"][a] == "iq_tx"]
    if not targets:
        raise ValueError("Select at least one IQ TX sensor")
    source = [saved_tx[bi]["sensors"][a] for bi, a in targets]
    if any(s.get("sample_rate_hz", 80000000) != 80000000 for s in source):
        # Half-rate replay starts have an unresolved sample ambiguity after
        # RX/TX transitions. A good reciprocal fit cannot detect the later jump.
        raise ValueError("Reciprocity calibration requires 80 MSa/s. Use tx_method='monitor' at lower playback rates, including 16 MSa/s for TX streaming.")
    length = source[0]["samples"]
    center = source[0]["frequency_hz"]
    if not length or any(s["samples"] != length for s in source):
        raise ValueError("Prepare TX waveforms with one common sample count before calibrating")
    if any(s["frequency_hz"] != center for s in source):
        raise ValueError("Selected transmitters must use one common frequency")
    receivers = [(bi, a) for bi, a in scope.pairs if saved_rx[bi]["modes"][a] == "iq_rx"]
    if any(saved_rx[bi]["receivers"][a]["rf_freq_hz"] != center for bi, a in receivers):
        raise ValueError("Active receivers and transmitters must use one common frequency")
    if len({saved_rx[bi]["adc_decimation"] for bi, _ in receivers}) > 1:
        raise ValueError("Active receivers must use one common sample rate")
    # Pilot density must not depend on the user's replay length. Short combs
    # leave too few coherent tones on weak inter-board REF links. Pilots use a
    # temporary RX-mode buffer; the original source is restored afterwards.
    period = 1024
    bins = np.array([k for k in range(-period * 3 // 16, period * 3 // 16 + 1) if abs(k) >= 8])
    owners = np.where(abs(bins) == period // 16 + 1, 0, abs(bins) % 8)
    frequencies = bins * 80e6 / period
    # One TX board may have no usable same-board reciprocal REF links.
    # Borrow receivers on other boards to bridge those links when needed.
    tx_boards = {bi for bi, _ in targets}
    helpers = [receiver for receiver in receivers if receiver[0] not in tx_boards] if len(tx_boards) == 1 and len(targets) > 1 else []
    wider_scope = None
    owner = getattr(pool, "_owner", None)
    if helpers and pilot_output != "reference" and getattr(owner, "apertures", None) and helper_scope != "all":
        local = _aperture_helpers(owner, targets[0][0], helpers)
        if len(local) < len(helpers):
            wider_scope = "aperture" if helper_scope == "direct" else "all"
            helpers = [] if helper_scope == "direct" else local
            pool._logger.info("TX calibration: using %d helper sensors for the %s pilot fit", len(helpers), helper_scope)
    participants = targets + helpers
    target_ids = [8 * bi + a for bi, a in participants]
    positions = [(bi, *boards[bi].revision.antenna_id_to_row_col(a)) for bi, a in participants]

    def label_participant(index):
        bi, a = participants[index]
        return sensor_label(boards[bi], a)

    initial_corrections = [copy.deepcopy(s["calibration"]) for s in saved_tx]
    steering = [copy.deepcopy(s["steering"]) for s in saved_tx]
    for bi, a in participants:
        for table in (initial_corrections[bi], steering[bi]):
            for values in table.values():
                values[a] = 0
    rx_modes = [scope.modes(bi, c["modes"]) for bi, c in enumerate(saved_rx)]
    pilots = set()
    monitors = _map(lambda b: _rpc(b, "iq/monitor"), boards)
    capture = _Captures(boards)
    success = False
    expand_helpers = False
    try:

        def prepare(bi):
            b = boards[bi]
            selected = [a for j, a in participants if j == bi]
            silence = [a for a, mode in enumerate(saved_rx[bi]["modes"]) if mode == "iq_tx" and a not in scope.ids[bi]]
            tx_settings.prepare_board(b, rx_modes[bi], selected, bandwidth_mhz=40, silence=silence, calibration=initial_corrections[bi], steering=steering[bi], frequency_hz=center if helpers else None)

        _map(prepare, scope.active)
        if rx_gain is None:
            rx_gain = 42 if pilot_output != "reference" or pool.master_board.wifi_rx.get_config()["calib-source"] else 30
        # Short OTA rounds limit phase movement without changing how many
        # independent samples are used for the fit and the held-out check.
        interval_chunks = 4096 if pilot_output != "reference" else 8192
        if len(participants) <= 24:
            interval_chunks = 4096
            if pilot_output != "reference" and len(scope.pairs) <= 48:
                interval_chunks = 2048
        scope.apply_rx(
            {
                "mode": "iq",
                "rf_freq_hz": center,
                "adc_decimation": 1,
                "gain_mode": "manual",
                "rx_gain": rx_gain,
                "rf_switch": routes[pilot_output],
                "trigger": {"mode": "interval", "interval_chunks": interval_chunks, "burst_chunks": 4},
            }
        )
        attempts = {} if reference_attempts is None else {"attempts": reference_attempts}
        rx_cal = pool._sync(
            center_hz=center,
            # REF onset detection uses its own path-dependent gain.
            # The pilot receiver gain is restored by sync before measurements.
            cable_lengths=cable_lengths,
            cable_velocity_factors=cable_velocity_factors,
            scope=scope,
            publish=False,
            **attempts,
        )
        synchronized = time.monotonic()
        pool._calibrating = True
        # Keep the established RX grid but avoid streaming full-rate bursts
        # from boards that never send or receive a reciprocal pilot.
        pilot_boards = {bi for bi, _ in participants}
        quiet_boards = [bi for bi in scope.active if len(participants) > 1 and bi not in pilot_boards and len(scope.ids[bi]) == 8]
        _map(
            lambda bi: boards[bi].iq.set_config(
                {
                    "trigger": {"mode": "interval", "interval_chunks": 65536, "burst_chunks": 1},
                }
            ),
            quiet_boards,
        )
        rx_origins = pool._fit().grid_origin.copy()
        pool._fit().model = None
        reference = np.array([rx_origins[p] for p in positions], dtype=np.int64)
        phases = np.array([rx_cal.phase_offsets[p] for p in positions])
        timing = np.array([rx_cal.timing_offsets[p] for p in positions])
        paths = np.array([rx_cal.reference_path_delays[p] for p in positions])
        paths -= paths[0]
        omega = 2 * np.pi * frequencies
        rx_phase = phases[:, None] - timing[:, None] * omega + 2 * np.pi * (center + frequencies) * paths[:, None]
        boot_ids = [[x["boot_id"] for x in state["sensors"]] for state in saved_tx]
        count = len(participants)
        response = np.zeros((len(bins), count, count), complex)
        valid = np.zeros(response.shape, bool)
        validation = np.zeros_like(response)
        validation_valid = np.zeros_like(valid)
        # Two reference sensors provide redundant reciprocal paths. A whole
        # board's remaining sensors transmit orthogonal combs in one capture.
        hubs, groups = [], []
        if count > 1:
            hubs = [0, next((i for i, (bi, _) in enumerate(participants) if bi != participants[0][0]), 1)]
            groups = [[i] for i in hubs]
            groups += [[i for i, (j, _) in enumerate(participants) if j == bi and i not in hubs] for bi in scope.active]
            groups = [sorted(g, key=lambda i: participants[i][1]) for g in groups if g]
        compensate_gain = getattr(pool, "gain_phase_compensation", False)

        def prepare_group(group, dense):
            bi = participants[group[0]][0]
            ants = [participants[i][1] for i in group]
            pilots.update((bi, a) for a in ants)
            # Dense pilots spread their power over eight times as many tones.
            amplitude = 0.1
            if len(boards) > 1:
                amplitude = 0.4 if pilot_output == "reference" else (0.2 if dense else 0.1)
            _waveform(
                boards[bi],
                {"type": "calibration", "samples": period, "amplitude": amplitude, "pilot_mask": 255 if dense else 0, "antennas": ants},
                timeout,
                wait=capture.wait,
            )

        def prepare_pilots(bi):
            board_groups = [group for group in groups if participants[group[0]][0] == bi]
            if not board_groups:
                return
            antennas = [participants[i][1] for group in board_groups for i in group]

            def ready(state):
                return all(sensor["applied_mode"] == "iq_rx" and not sensor["enabled"] and sensor["samples"] for sensor in (state["sensors"][a] for a in antennas))

            # REF setup may have restarted the IQ engine. A temporary pilot
            # requires the saved user buffer to be present in applied IQ RX.
            try:
                capture.wait(boards[bi], ready, min(timeout, 1.0), antennas=antennas)
            except TimeoutError as error:
                names = ", ".join(sensor_label(boards[bi], a) for a in antennas)
                raise CalibrationReplayError(f"Saved replay or IQ RX state unavailable before loading calibration pilots on {names}") from error
            for group in board_groups:
                prepare_group(group, group[0] in hubs)

        if helpers:
            generations = _map(lambda b: b.iq.get_config()["config_generation"], boards)
            capture.collect(target_ids, 256, 1, timeout, {8 * bi + a: generations[bi] for bi, a in participants})
        _map(prepare_pilots, scope.active)

        def measure(group, dense, receiver_boards=None):
            bi = participants[group[0]][0]
            board = boards[bi]
            ants = [participants[i][1] for i in group]
            receiving = [i for i, (bi, _) in enumerate(participants) if i not in group and (receiver_boards is None or bi in receiver_boards)]
            pilot_labels = ", ".join(map(label_participant, group))
            pool._logger.info("TX calibration: simultaneous sensors %s", pilot_labels)
            _rpc(
                board,
                "iq/tx",
                {
                    "muted": False,
                    "transmitters": [{"antid": a, "output": pilot_output, "amplitude": 1} for a in ants],
                    "modes": ["iq_tx" if a in ants else mode for a, mode in enumerate(rx_modes[bi])],
                },
            )
            # Mode/enable status can precede the first synchronized replay.
            # Wait for the origin too instead of rejecting that transient state.
            state = capture.wait(
                board,
                lambda s: all(s["sensors"][a]["enabled"] and s["sensors"][a]["applied_mode"] == "iq_tx" and s["sensors"][a].get("origin_ns", 0) for a in ants),
                timeout,
            )
            origins = [state["sensors"][a].get("origin_ns", 0) for a in ants]

            def identity(status):
                sensors = status["sensors"]
                return [s["boot_id"] for s in sensors], [sensors[a].get("origin_ns") for a in ants]

            def verify_replay(status):
                expected = boot_ids[bi], origins
                if identity(status) != expected:
                    actual = identity(_rpc(board, "iq/tx"))
                    if actual == expected:
                        return
                    error = RuntimeError("A transmitter restarted during calibration")
                    error.add_note(f"Pilot sensors {pilot_labels}: replay origins {origins} → {actual[1]}, " f"boot IDs {boot_ids[bi]} → {actual[0]}")
                    raise error

            verify_replay(state)
            earliest = {target_ids[rx]: max(int(reference[rx]) + origin - int(reference[tx]) for tx, origin in zip(group, origins)) + period * 12.5 for rx in receiving}
            repeats = 8
            latency_ns = np.asarray(origins, np.int64) - reference[group]
            latency = ((latency_ns + period * 6.25) % (period * 12.5) - period * 6.25) * 1e-9
            tx_rotation = np.exp(1j * omega[:, None] * latency)
            selected = np.ones((len(bins), len(group)), bool) if dense else owners[:, None] == np.arange(len(group))
            receiving_boards = {k: [i for i in receiving if participants[i][0] == k] for k in {participants[i][0] for i in receiving}}
            receiver_slices = {k: np.ix_(np.arange(len(bins)), lanes, group) for k, lanes in receiving_boards.items()}
            attempts = _OTA_CAPTURE_ATTEMPTS if pilot_output != "reference" else 1
            best = {}
            outputs = [(response, valid, group), (validation, validation_valid, group)]
            # Use two sets to choose fit captures. Reserve the third set from
            # the chosen attempt for validation without using it to rank fits.
            if attempts > 1:
                check_response = np.zeros((len(bins), count, len(group)), complex)
                check_valid = np.zeros(check_response.shape, bool)
                check_slots = np.arange(len(group))
                outputs.insert(1, (check_response, check_valid, check_slots))
            active_receivers = receiving_boards
            for attempt in range(attempts):
                active_lanes = [rx for lanes in active_receivers.values() for rx in lanes]
                ids = [target_ids[rx] for rx in active_lanes]
                frames = capture.collect(ids, period, len(outputs) * repeats, min(timeout, 1.5), not_before=earliest, allow_missing=True)
                for rx in active_lanes:
                    for _, accepted, slots in outputs:
                        accepted[:, rx, slots] = False
                    if target_ids[rx] not in frames:
                        continue
                    spectra = _pilot_spectra(frames[target_ids[rx]], period, repeats, bins, int(reference[rx]), rx_phase[rx], frequencies, compensate_gain=compensate_gain)
                    for measurement, (output, accepted, slots) in zip(spectra, outputs):
                        if measurement is None:
                            continue
                        mean, coherent = measurement
                        output[:, rx, slots] = mean[:, None] * tx_rotation
                        accepted[:, rx, slots] = coherent[:, None] & selected
                if attempts == 1:
                    break
                shifts = {}
                for receiver_board in active_receivers:
                    ix = receiver_slices[receiver_board]
                    check_ix = ix[:2] + (check_slots,)
                    first, first_valid = response[ix], valid[ix]
                    second, second_valid = check_response[check_ix], check_valid[check_ix]
                    shared = first_valid & second_valid
                    shift = _round_phase_shift_deg(first, second, shared)
                    shifts[receiver_board] = shift
                    stable = _stable_pilot_links(first, second, shared)
                    coverage = np.count_nonzero(np.any(stable, axis=-1))
                    score = (coverage, np.count_nonzero(stable), -shift)
                    if receiver_board not in best or score > best[receiver_board][0]:
                        best[receiver_board] = score, first, first_valid & stable, validation[ix], validation_valid[ix] & stable
                # Missing directions contribute no links. The independent
                # fit and validation must still connect every transmitter.
                unstable = {bi: lanes for bi, lanes in active_receivers.items() if shifts[bi] > _OTA_PHASE_SHIFT_DEG or (not attempt and any(target_ids[rx] not in frames for rx in lanes))}
                if not unstable or attempt + 1 == attempts:
                    break
                active_receivers = unstable
                worst = max(shifts.values(), default=0)
                pool._logger.info(
                    "TX pilot %s phase shift up to %.1f°, %d/%d complete; recapturing %s",
                    pilot_labels,
                    worst,
                    len(frames),
                    len(ids),
                    ", ".join(boards[bi].host for bi in active_receivers),
                )
                for sensor, batches in frames.items():
                    last = batches[-1][-1]
                    earliest[sensor] = last.fire_time_ns + round((last.chunk_counter + 1) * 256e9 / last.sample_rate_hz)
            for receiver_board, (_, first, first_valid, holdout, holdout_valid) in best.items():
                ix = receiver_slices[receiver_board]
                response[ix], valid[ix] = first, first_valid
                validation[ix], validation_valid[ix] = holdout, holdout_valid
            verify_replay(capture.wait(board, lambda s: True, timeout))
            _rpc(board, "iq/tx", {"muted": True, "modes": rx_modes[bi]})
            capture.wait(board, lambda s: all(s["sensors"][a]["applied_mode"] == "iq_rx" for a in scope.ids[bi]), timeout)

        for group in groups:
            measure(group, group[0] in hubs)
        extra_references = 0
        repairs_left = 2

        def repair_pilots():
            nonlocal repairs_left
            if not repairs_left or pilot_output == "reference":
                return False
            repairs = {}
            for drift, group, bi in _pilot_retry_pairs(groups, participants, response, valid, validation, validation_valid):
                repairs.setdefault(tuple(group), {})[bi] = drift
            for indices, affected_boards in repairs.items():
                group = list(indices)
                affected = ", ".join(f"{boards[bi].host} ({drift:.1f}°)" for bi, drift in affected_boards.items())
                pool._logger.info("Rechecking TX pilot %s at %s on the same REF grid", ", ".join(map(label_participant, group)), affected)
                measure(group, group[0] in hubs, receiver_boards=affected_boards)
            if repairs:
                repairs_left -= 1
            return bool(repairs)

        def add_reference(candidate):
            nonlocal extra_references
            pool._logger.info("TX calibration: adding dense reference %s", label_participant(candidate))
            hubs.append(candidate)
            i = next(i for i, group in enumerate(groups) if candidate in group)
            peers = [p for p in groups[i] if p != candidate]
            groups[i : i + 1] = [[candidate]] + ([peers] if peers else [])
            prepare_group([candidate], True)
            measure([candidate], True)
            # Former simultaneous peers can now receive the dense pilot.
            if peers:
                prepare_group(peers, False)
                measure(peers, False)
            extra_references += 1

        while True:
            try:
                phase, delay, quality = fit_links(frequencies, response, valid)
                checked = validate_links(frequencies, validation, validation_valid, phase, delay, target_count=len(targets))
            except DisconnectedLinks as error:
                if repair_pilots():
                    continue
                # Usually no extra measurements are needed. If a fixed pilot
                # cannot reach a sensor, complete reciprocal links elsewhere.
                candidate = additional_reference(error.components, hubs, valid & validation_valid)
                if candidate is None or extra_references >= 2:
                    raise DisconnectedLinks(error.components, label_sensor=label_participant) from None
                add_reference(candidate)
                continue
            quality.update({"validation_" + key: value for key, value in checked.items()})
            quality["additional_references"] = extra_references
            if wider_scope == "aperture" and checked["minimum_sensor_links"] < min(2, len(targets) - 1):
                raise CalibrationMeasurementError(f"Reciprocal calibration needs redundant direct links: {quality}")
            if (
                quality["phase_residual_deg"] <= 5
                and quality["delay_residual_samples"] <= 0.3
                and checked["phase_residual_deg"] <= 5
                and checked["delay_residual_samples"] <= 0.3
                and checked["worst_sensor_phase_residual_deg"] <= 8
                and checked["worst_sensor_delay_residual_samples"] <= 0.45
            ):
                break
            if repair_pilots():
                continue
            hub_boards = {participants[i][0] for i in hubs}
            alternate = next((g[0] for g in groups if len(g) > 1 and g[0] < len(targets) and participants[g[0]][0] not in hub_boards), None)
            if alternate is None or extra_references >= 2 or pilot_output == "reference":
                raise CalibrationMeasurementError(f"Reciprocal calibration did not validate: {quality}")
            add_reference(alternate)
        if count == 1:
            pool._logger.info("One TX antenna provides the relative phase and delay reference")
        else:
            pool._logger.info(
                "TX reciprocity holdout: %d links, %.2f° phase and %.3f samples delay RMS " "(worst TX: %.2f°, %.3f samples)",
                checked["links"],
                checked["phase_residual_deg"],
                checked["delay_residual_samples"],
                checked["worst_sensor_phase_residual_deg"],
                checked["worst_sensor_delay_residual_samples"],
            )
        validated = time.monotonic()

        def restore(pair):
            bi, b = pair
            capture.wait(b, lambda s: all(s["sensors"][a]["applied_mode"] == "iq_rx" for a in scope.ids[bi]), timeout)
            ants = [a for j, a in pilots if j == bi]
            if ants:
                _restore_pilots(b, bi, pilots, saved_tx, timeout, capture.wait)
            tx_settings.restore_tx(b, saved_tx[bi])
            s = saved_rx[bi]
            # Restore receiver preferences and roles atomically. Retuning a
            # still-receiving TX sensor to its saved RX frequency would lose
            # the PLL phase measured above.
            b.iq.set_config(
                {
                    "modes": s["modes"],
                    "receivers": [s["receivers"][a] for a in scope.ids[bi]],
                    "rf_switch": s["rf_switch"],
                    "adc_decimation": s["adc_decimation"],
                    "trigger": {"mode": "interval", "interval_chunks": 8192, "burst_chunks": 1},
                }
            )

        _map(restore, [(bi, boards[bi]) for bi in scope.active])
        final = dict(
            zip(
                scope.active,
                _map(
                    lambda pair: capture.wait(
                        pair[1],
                        lambda s: all(x["applied_mode"] == saved_rx[pair[0]]["modes"][a] and (x["applied_mode"] != "iq_tx" or x["enabled"] and x.get("origin_ns")) for a, x in enumerate(s["sensors"])),
                        timeout,
                    ),
                    [(bi, boards[bi]) for bi in scope.active],
                ),
            )
        )
        latency = np.array([((final[bi]["sensors"][a]["origin_ns"] - int(reference[i]) + length * 6.25) % (length * 12.5) - length * 6.25) / 12.5 for i, (bi, a) in enumerate(targets)])
        delay = delay[: len(targets)].copy()
        delay -= latency - latency[0]
        corrections = [copy.deepcopy(s["calibration"]) for s in saved_tx]
        for i, (bi, a) in enumerate(targets):
            corrections[bi]["phase_deg"][a] = float(phase[i])
            corrections[bi]["delay_samples"][a] = float(delay[i])

        def apply(pair):
            bi, b = pair
            _rpc(b, "iq/tx", {"calibration": corrections[bi]})
            ants = [a for j, a in targets if j == bi]
            state = capture.wait(
                b,
                lambda s: all(
                    abs(s["sensors"][a]["phase_deg"] - corrections[bi]["phase_deg"][a] - saved_tx[bi]["steering"]["phase_deg"][a]) < 0.02
                    and abs(s["sensors"][a]["delay_samples"] - corrections[bi]["delay_samples"][a] - saved_tx[bi]["steering"]["delay_samples"][a]) < 1e-4
                    for a in ants
                ),
                timeout,
            )
            if [s["boot_id"] for s in state["sensors"]] != boot_ids[bi] or any(state["sensors"][a]["origin_ns"] != final[bi]["sensors"][a]["origin_ns"] for a in ants):
                raise RuntimeError("A transmitter restarted while applying calibration")

        _map(apply, [(bi, boards[bi]) for bi in scope.active])
        # Retain valid RX calibration when restoring a lower receive sample rate.
        generations = _map(lambda b: b.iq.get_config()["config_generation"], boards)
        packets = capture.collect([8 * bi + a for bi, a in receivers], 256, 1, timeout, {8 * bi + a: generations[bi] for bi, a in receivers})
        epoch = np.zeros(rx_cal.sensor_shape, np.uint64)
        grid = np.zeros(rx_cal.sensor_shape, np.int64)
        changes = []
        for bi, a in receivers:
            p = packets[8 * bi + a][0][0]
            pos = (bi, *boards[bi].revision.antenna_id_to_row_col(a))
            epoch[pos] = p.fire_time_ns
            grid[pos] = _grid_origin(p)
            changes.append((pos, ((int(grid[pos]) - int(rx_origins[pos]) + 26843545600) % 53687091200 - 26843545600) * 1e-9))
        reference_change = changes[0][1] if changes else 0
        for pos, change in changes:
            rx_cal.timing_offsets[pos] -= change - reference_change

        def resume(pair):
            bi, b = pair
            b.iq.set_config({"trigger": saved_rx[bi]["trigger"]})
            _rpc(b, "iq/tx", {"muted": saved_tx[bi]["muted"]})

        _map(resume, [(bi, boards[bi]) for bi in scope.active])
        fit = pool._fit()
        fit.epoch = epoch.tobytes()
        fit.grid_origin = grid
        if receivers:
            from ..iq_packet import DECIM_TO_FS

            fit.sample_rate = DECIM_TO_FS[saved_rx[receivers[0][0]]["adc_decimation"]]
        fit.model = rx_cal if receivers else None
        success = True
        return {"calibration": corrections, **quality, "_center_hz": center, "_refine_rx": bool(helpers), "_tx_states": {(bi, a): (final[bi]["sensors"][a]["boot_id"], final[bi]["sensors"][a]["epoch"]) for bi, a in targets}}
    except (DisconnectedLinks, CalibrationMeasurementError) as error:
        if wider_scope is not None:
            expand_helpers = True
            raise _RetryWithMoreHelpers(str(error), wider_scope) from error
        raise
    finally:
        errors = []
        if not success:
            pool._fit().model = None

            def restore_failed(bi):
                b = boards[bi]
                try:
                    _rpc(
                        b,
                        "iq/tx",
                        {"muted": True, "modes": rx_modes[bi]},
                    )
                    ants = [a for j, a in pilots if j == bi]
                    if ants:
                        _wait(b, lambda state: all(state["sensors"][a]["applied_mode"] == "iq_rx" for a in ants), timeout)
                        _restore_pilots(b, bi, pilots, saved_tx, timeout, _wait)
                    tx_settings.restore_tx(b, saved_tx[bi])
                    config = saved_rx[bi]
                    b.iq.set_config(
                        {
                            **{k: config[k] for k in ("rf_switch", "adc_decimation", "trigger")},
                            "receivers": [config["receivers"][a] for a in scope.ids[bi]],
                            **({"modes": config["modes"]} if expand_helpers else {}),
                        }
                    )
                    if expand_helpers:
                        _wait(b, lambda state: all(state["sensors"][a]["applied_mode"] == config["modes"][a] for a in scope.ids[bi]), timeout)
                except Exception as error:
                    errors.append(f"{b.host}: {error}")

            _map(restore_failed, scope.active)
        try:
            pool.master_board.iq.set_reference()
        except Exception as error:
            errors.append(str(error))

        def restore_monitor(bi):
            b, monitor = boards[bi], monitors[bi]
            try:
                tx_settings.restore_monitor(b, monitor)
            except Exception as error:
                errors.append(f"{b.host}: {error}")

        _map(restore_monitor, scope.active)
        capture.close()
        pool._calibrating = False
        if errors:
            pool._fit().model = None
            for b in [boards[bi] for bi in scope.active]:
                try:
                    _rpc(b, "iq/tx", {"muted": True})
                except Exception as error:
                    errors.append(f"{b.host}: could not mute TX ({error})")
            raise RuntimeError("Calibration settings could not be restored: " + "; ".join(errors))
        if success:
            pool._logger.info("TX reciprocity timing (setup and reference %.2f s, pilots and validation %.2f s, restore %.2f s)", synchronized - started, validated - synchronized, time.monotonic() - validated)
