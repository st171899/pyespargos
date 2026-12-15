"""Bounded, timestamp-validated observations with optional array loss tolerance."""

from functools import lru_cache
import numpy as np

IQ_ACCUM_BATCHED = 1 << 9
IQ_ACCUM_SKIP_LAST = 1 << 10
# Positive skip values mean "omit the last of N". This host-only code
# identifies the separate 40 MSa/s single-lane pattern after hash validation.
THREE_OF_EIGHT = -1


def source_group(ordinal, skip):
    """Map a retained repetition to its original position in a skipped group."""
    if skip == THREE_OF_EIGHT:
        return ordinal * 8 // 3
    return ordinal + ordinal // (skip - 1) if skip else ordinal


@lru_cache(maxsize=1024)
def coverage_fingerprint(start, span, count, step, skip=0):
    if step < 1 or count < 1 or skip == 1 or source_group(count - 1, skip) * step >= span:
        return None
    fingerprint = 2166136261
    for ordinal in range(count):
        source = (start + source_group(ordinal, skip) * step) & 0xFFFFFFFF
        fingerprint = ((fingerprint ^ source) * 16777619) & 0xFFFFFFFF
    return fingerprint


def show_batch_message(message, last_frame, now, cycle_seconds):
    """Routine acquisition is not a warning while valid pictures are fresh.

    Keep configuration/integrity errors immediate. Allow two capture cycles
    (at least two seconds) before incomplete acquisition replaces map status.
    """
    if not message:
        return False
    routine = message.startswith(("Radar batch waiting", "Radar batch incomplete"))
    return not routine or last_frame is None or now - last_frame >= max(2.0, 2 * cycle_seconds)


class RadarBatchGate:
    def __init__(self, allow_partial_array=False, allow_partial_single=False):
        self.allow_partial_array = allow_partial_array
        self.allow_partial_single = allow_partial_single
        self.spatial = False
        self.reset()

    def reset(self):
        self.key = None
        self.pending = {}
        self.last = -1
        self.newest = -1
        self.last_arrival = float("-inf")
        self.message = None

    def usable_cells(self, cluster, cells, trigger):
        """Validate every vector section against the actual source schedule."""
        automatic = not int(trigger.get("cycle_windows", 0))
        count = int(trigger.get("accumulation_chunks", cluster.nominal_chunks))
        if not cells or count <= 0:
            return ()
        indices = tuple(zip(*cells))
        flags = cluster.flags[indices]
        valid = cluster.section_completion[indices] & (cluster.counts[indices] == count) & ((flags & 3) == 0)
        hashes = cluster.coverage_hashes[indices]
        if automatic:
            valid &= (flags & IQ_ACCUM_BATCHED) != 0
        verified = np.zeros_like(valid)
        schedule_mask = (255 << 16) | IQ_ACCUM_BATCHED | IQ_ACCUM_SKIP_LAST
        schedule = flags & schedule_mask
        span = (cluster.source_chunk_end - cluster.source_chunk_start) & 0xFFFFFFFF
        for code in map(int, np.unique(schedule[valid])):
            stride = (code >> 16) & 255
            skip = stride if code & IQ_ACCUM_SKIP_LAST else 0
            if skip and (skip < 2 or cluster.vector_chunks != 1):
                continue
            step = cluster.vector_chunks if skip else (stride * cluster.vector_chunks if code & IQ_ACCUM_BATCHED else 1)
            fingerprint = coverage_fingerprint(cluster.source_chunk_start, span, count, step, skip)
            if fingerprint is not None:
                verified |= (schedule == code) & (hashes == fingerprint)
        return tuple(cell for cell, good in zip(cells, (valid & verified).all(axis=1)) if good)

    def feed(self, arrived, cluster, board, positions, trigger):
        n = int(trigger["pulses"])
        automatic = not int(trigger.get("cycle_windows", 0))
        cycle = n if automatic else int(trigger["cycle_windows"])
        count = int(cluster.nominal_chunks) if "accumulation_chunks" not in trigger else int(trigger["accumulation_chunks"])
        interval, offset = int(trigger["interval_chunks"]), int(trigger.get("offset_chunks", 0))
        if not 2 <= n <= 1024 or cycle < n or not 1 <= count <= interval or not positions:
            self.message = "Invalid radar batch configuration."
            return None
        grouped = isinstance(board, tuple)
        positions = tuple(positions)
        cells = positions if grouped else tuple((board, r, c) for r, c in positions)
        boards = board if grouped else (board,)
        completion = cluster.section_completion
        relaxed = (grouped and self.allow_partial_array) or (not grouped and self.allow_partial_single)
        if relaxed:
            cells = self.usable_cells(cluster, cells, trigger)
            if not cells:
                return None
        if cluster.vector_chunks != int(trigger.get("vector_chunks", 1)) or not all(completion[b, r, c, lane] for b, r, c in cells for lane in range(cluster.vector_chunks)):
            return None
        if automatic:
            periods = {int(cluster.flags[b, r, c, 0]) >> 24 for b, r, c in cells}
            if len(periods) != 1:
                self.message = "Radar batch rejected: controllers disagree on the batch period."
                return None
            cycle = n * (periods.pop() or 1)
        sync = getattr(cluster, "sync_info", None)
        sync_epochs = {int(sync[b, r, c]) & 0xFFFF for b, r, c in cells} if sync is not None else {None}
        if len(sync_epochs) != 1:
            self.message = "Radar batch rejected: receive grids are not synchronized."
            return None
        sync_epoch = next(iter(sync_epochs))
        generations = [{int(cluster.config_generation[b, r, c]) for bb, r, c in cells if bb == b} for b in boards]
        if relaxed and self.key and self.key[:2] == (board, positions):
            previous = self.key[2] if grouped else (self.key[2],)
            for i, g in enumerate(generations):
                if not g and previous[i] is not None:
                    g.add(previous[i])
        if any(len(g) > 1 if relaxed else len(g) != 1 for g in generations):
            return None
        generation = tuple(next(iter(g), None) for g in generations) if grouped else next(iter(generations[0]), None)
        # Firmware window numbers restart when the 24-bit source counter
        # wraps. IQReceiver already unwraps chunk_index, including delayed
        # packets from the previous epoch. Keep observations on either side
        # separate without mistaking the new, lower window numbers for old
        # batches. The unmasked sync-grid offset cancels in this difference.
        epoch = (cluster.chunk_index - cluster.source_chunk_start) // (1 << 24)
        key = (board, tuple(positions), generation, n, cycle, interval, offset, count, cluster.sample_rate_hz, cluster.center_freq_hz, sync_epoch, epoch)
        if self.key != key:
            # Reject delayed older generations instead of resetting to old data.
            same_selection = self.key and self.key[:2] == key[:2]
            changed = True
            if same_selection:
                old = self.key[2] if grouped else (self.key[2],)
                new = generation if grouped else (generation,)
                comparable = [(a, b) for a, b in zip(new, old) if a is not None and b is not None]
                older_wrap = sync_epoch == self.key[-2] and epoch < self.key[-1]
                if older_wrap or any(((a - b) & 0xFFFFFFFF) >= 0x80000000 for a, b in comparable):
                    return None
                changed = self.key[3:] != key[3:] or any(a != b for a, b in comparable)
            if changed:
                self.reset()
            self.key = key
        batch, slot = divmod(cluster.window_index, cycle)
        if batch <= self.last or slot >= n:
            return None
        hashes = {int(cluster.coverage_hashes[b, r, c, 0]) for b, r, c in cells}
        valid = (
            cluster.nominal_chunks == count
            and len(hashes) == 1
            and all(int(cluster.counts[b, r, c, 0]) == count and not int(cluster.flags[b, r, c, 0]) & 3 for b, r, c in cells)
            and ((cluster.source_chunk_end - cluster.source_chunk_start) & 0xFFFFFFFF) == interval
            and cluster.source_chunk_start == ((offset + cluster.window_index * interval) & 0xFFFFFFFF)
        )
        if valid and not relaxed:
            valid = len(self.usable_cells(cluster, cells, trigger)) == len(cells)
        new_batch = batch > self.newest
        self.newest = max(self.newest, batch)
        self.last_arrival = max(self.last_arrival, arrived)
        bucket = self.pending.setdefault(batch, {})
        if valid or not relaxed:
            bucket[slot] = (arrived, cluster) if valid else None
        # Preserve out-of-order arrivals for at most three observation cycles.
        for old in sorted(self.pending)[:-3]:
            del self.pending[old]
            self.message = "Radar batch incomplete; holding previous observation."
        if relaxed:
            # Missing coverage lowers quality without blocking publication.
            for candidate in sorted(self.pending):
                values = self.pending[candidate]
                if values and ((candidate < batch and new_batch) or len(values) == n):
                    return self._take_partial(candidate, interval)
            self.message = "Radar batch waiting for valid IQ or end of burst."
            return None
        if len(bucket) != n:
            return None
        self.last = batch
        self.pending = {k: v for k, v in self.pending.items() if k > batch}
        if any(v is None for v in bucket.values()):
            self.message = "Radar batch rejected: partial or inconsistent source coverage."
            return None
        rows = [bucket[i] for i in range(n)]
        indices = [c.chunk_index for _, c in rows]
        if any(b - a != interval for a, b in zip(indices, indices[1:])):
            self.message = "Radar batch rejected: discontinuous source timestamps."
            return None
        self.message = None
        return rows

    def flush_partial(self, now, settle, interval):
        """Publish a final truncated burst after transport goes quiet."""
        if self.key is None or not (self.allow_partial_array if isinstance(self.key[0], tuple) else self.allow_partial_single):
            return None
        quiet_for = now - self.last_arrival
        for batch, values in sorted(self.pending.items()):
            deadline = min(0.1, settle) if self.key[3] - 1 in values else settle
            if values and quiet_for >= deadline:
                return self._take_partial(batch, interval)
        return None

    def _take_partial(self, batch, interval):
        # Keep one timestamp lattice if an inconsistent pulse reached the buffer.
        lattices = {}
        for slot, row in sorted(self.pending[batch].items()):
            origin = row[1].chunk_index - slot * interval
            lattices.setdefault(origin, []).append(row)
        self.last = batch
        self.pending = {key: values for key, values in self.pending.items() if key > batch}
        self.message = None
        return max(lattices.values(), key=len)
