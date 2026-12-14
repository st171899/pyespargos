"""Slow TX steering on the shared RX chunk and DAC playback grid."""

from dataclasses import dataclass
from math import ceil, cos, radians, sin

import numpy as np

from demos.custom.common.iq_calibration import DAC_RATE_HZ
from espargos import CHUNK_SAMPLES
from espargos.iq.rx.packet import IQ_SYNC_INFO_GRID_SYNCED, IQ_SYNC_INFO_SEQ_MASK
from radar_batch import source_group
from range_doppler import accumulation_layout, unbatched_accumulation_skip

CHUNK_WRAP = 1 << 24
STEERING_LEAD = int(0.15 * DAC_RATE_HZ)
STEERING_HORIZON = int(0.4 * DAC_RATE_HZ)
RADAR_GAP_MARGIN = int(0.002 * DAC_RATE_HZ)
SCAN_DWELL_SECONDS = 0.35


class ScanGridMismatch(RuntimeError):
    """The active transmitters and the observed capture have different anchors."""


def scan_points(az_min, az_max, el_min, el_max):
    """Sweep both bounds, reversing each row and then retracing the scan."""
    az = np.linspace(az_min, az_max, ceil((az_max - az_min) / 5) + 1).tolist()
    elevation_steps = ceil((el_max - el_min) / 5)
    if az_min != az_max and elevation_steps:
        elevation_steps = max(4, elevation_steps)
    el = np.linspace(el_max, el_min, elevation_steps + 1).tolist()
    outward = [(a, e) for i, e in enumerate(el) for a in (az if i % 2 == 0 else reversed(az))]
    return outward + outward[-2:0:-1]


def scan_direction(point):
    az, el = map(radians, point)
    return dict(u=-sin(az) * cos(el), v=sin(el))


@dataclass(frozen=True)
class ScanBoundary:
    start: int
    interval: int
    dac_per_chunk: int
    sync: int
    generations: tuple
    gap_chunks: int | None = None
    tail_chunks: int = 0

    @classmethod
    def from_capture(cls, capture, trigger):
        mode = trigger.get("mode")
        if mode not in ("radar", "accumulate") or capture.is_batched != (mode == "radar") or not capture.expected_sensors_present:
            return None
        interval = int(trigger["interval_chunks"])
        start = capture.source_chunk_start
        end = capture.source_chunk_end
        offset = int(trigger.get("offset_chunks", 0))
        if (end - start) & 0xFFFFFFFF != interval or capture.vector_chunks != trigger["vector_chunks"] or start % CHUNK_WRAP != (offset + capture.window_index * interval) % CHUNK_WRAP:
            return None
        dac_per_chunk, remainder = divmod(DAC_RATE_HZ * CHUNK_SAMPLES, capture.sample_rate_hz)
        if remainder:
            return None
        expected = capture.expected
        sync = np.unique(capture.sync_info[expected] & (IQ_SYNC_INFO_GRID_SYNCED | IQ_SYNC_INFO_SEQ_MASK))
        if len(sync) != 1 or not sync[0] & IQ_SYNC_INFO_GRID_SYNCED:
            return None
        gap = None
        tail = 0
        if mode == "radar":
            pulses = int(trigger["pulses"])
            cycle = int(trigger.get("cycle_windows", 0))
            if not cycle:
                strides = np.unique(capture.flags[..., 0][expected] >> 24)
                if len(strides) != 1 or not strides[0]:
                    return None
                cycle = pulses * int(strides[0])
            if cycle < pulses or capture.window_index % cycle != pulses - 1:
                return None
            gap = (cycle - pulses) * interval
        else:
            if not capture.coverage_consistent or np.any(capture.counts[expected] != capture.nominal_chunks) or np.any(capture.flags[expected] & 3):
                return None
            # Leave margin on both sides of the physical TX bank switch. The
            # firmware often leaves unsummed chunks at the end of each window.
            # Prove which samples were folded before using that tail.
            used = []
            count, vector = capture.nominal_chunks, capture.vector_chunks
            for lane, fingerprint in enumerate(capture.coverage_hashes[expected][0]):
                layout = accumulation_layout(start, end, vector, count, lane, int(fingerprint))
                skip = unbatched_accumulation_skip(start, end, vector, count, int(fingerprint)) if layout is None and capture.sample_rate_hz == 20e6 else 0
                if layout is None and not skip:
                    return None
                offset, step = layout if layout is not None else (0, 1)
                used.append(offset + source_group(count - 1, skip) * step + 1)
            tail = interval - max(used)
        generations = tuple((b, int(capture.config_generation[b][mask][0])) for b, mask in enumerate(expected) if mask.any())
        return cls(start % CHUNK_WRAP, interval, dac_per_chunk, int(sync[0]) & IQ_SYNC_INFO_SEQ_MASK, generations, gap, tail)

    def target(self, now):
        """Choose a near-future boundary, or the remaining gap of the observed batch."""
        now_chunk = now // self.dac_per_chunk
        delta = (self.start - now_chunk + CHUNK_WRAP // 2) % CHUNK_WRAP - CHUNK_WRAP // 2
        start = (now_chunk + delta) * self.dac_per_chunk
        end = start + self.interval * self.dac_per_chunk
        wrap = start + (CHUNK_WRAP - self.start) * self.dac_per_chunk
        earliest = now + STEERING_LEAD
        if self.gap_chunks is None:
            if not self.tail_chunks:
                return None
            step = self.interval * self.dac_per_chunk
            center = end - self.tail_chunks * self.dac_per_chunk // 2
            target = center + max(1, (earliest - center + step - 1) // step) * step
        else:
            target = (max(earliest, end + RADAR_GAP_MARGIN) + 31) & ~31
            if target + RADAR_GAP_MARGIN > end + self.gap_chunks * self.dac_per_chunk:
                return None
        return target if target < wrap and target - now <= STEERING_HORIZON else None
