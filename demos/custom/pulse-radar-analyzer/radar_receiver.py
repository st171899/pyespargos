"""IQ receiver buffering and housekeeping for the custom radar analyzer."""
from dataclasses import replace
import time


class RadarReceiverMaintenance:
    """Avoid rescanning every pending pulse after each tiny network batch.

    Expiry is housekeeping, not delivery: complete clusters still publish on
    arrival. A 20 ms cadence bounds the added latency for incomplete clusters.
    Check on this cadence even if the selected board is in Interval. Other
    boards can keep streaming Radar profiles. Calibration uses full cadence.
    """
    def __init__(self, receiver):
        self.receiver = receiver
        self.original = receiver._expire_cluster_caches
        self.next_scan = 0.0

    def expire(self):
        now = time.monotonic()
        if self.receiver.calibrating or now >= self.next_scan:
            self.next_scan = now + .02
            return self.original()


def install_radar_maintenance(receiver):
    maintenance = getattr(receiver, '_radar_maintenance', None)
    if maintenance is None:
        maintenance = RadarReceiverMaintenance(receiver)
        receiver._radar_maintenance = maintenance
        receiver._expire_cluster_caches = maintenance.expire
        # A synchronized multi-board burst can exceed the library's 4096
        # pending reports before the shared worker catches up.
        policy = receiver.buffer_policy
        receiver.configure_buffering(replace(
            policy, capacity=None if policy.capacity is None else max(policy.capacity, 16384),
            batch_size=max(policy.batch_size, 512)))
