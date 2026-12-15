"""Isolate expensive radar maps from the Python packet reception threads."""

from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, TimeoutError
import multiprocessing
import threading


def compute_map(records, channels, args, kwargs):
    from range_doppler import SampleRadar

    radar = SampleRadar(len(records))
    radar.records, radar.channels = records, channels
    return radar.maps(*args, **kwargs)


class RadarMapWorker:
    """One bounded in-flight map; no growing background observation queue."""

    def __init__(self):
        self.executor = None

    def maps(self, radar, args, kwargs, cancelled):
        if self.executor is None:
            self.executor = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context("spawn"))
        future = self.executor.submit(compute_map, radar.records.copy(), radar.channels, args, kwargs)
        discard = False
        while True:
            try:
                result = future.result(timeout=0.05)
                return None if discard or (cancelled is not None and cancelled()) else result
            except TimeoutError:
                discard = discard or (cancelled is not None and cancelled())

    def close(self):
        if self.executor is not None:
            self.executor.shutdown(wait=True, cancel_futures=True)
            self.executor = None


class LatestMap:
    """One running computation and only the newest waiting observation."""

    def __init__(self):
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="radar-map")
        self.ready = threading.Event()
        self.pending = self.running = None
        self.version = 0

    def clear(self):
        self.version += 1
        self.pending = None

    def offer(self, compute, publish):
        self.pending = self.version, compute, publish

    def poll(self):
        """Called only by the render thread, after draining the available IQ."""
        self.ready.clear()
        if self.running is not None:
            version, future, publish = self.running
            if not future.done():
                return
            self.running = None
            if version == self.version:
                publish(future.result())
        pending, self.pending = self.pending, None
        if pending is not None and pending[0] == self.version:
            version, compute, publish = pending
            future = self.executor.submit(compute)
            self.running = version, future, publish
            future.add_done_callback(lambda _: self.ready.set())

    def close(self):
        self.clear()
        self.executor.shutdown(wait=True, cancel_futures=True)
