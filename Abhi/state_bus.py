#
# Thread-safe shared state between the comms / perception / control threads.
#
# The SDK skeleton passed a bare dict ("shared_data") between threads and never
# wrote to it. StateBus replaces that dict with locked latest-value slots: RX
# and perception threads write, the 250 Hz controller reads the newest value
# without ever blocking on a producer.
#

import threading
import time


class StateBus:
    def __init__(self):
        self._lock = threading.Lock()
        self._slots = {}

    def set(self, key, value):
        with self._lock:
            self._slots[key] = (value, time.monotonic())

    def get(self, key, default=None):
        with self._lock:
            entry = self._slots.get(key)
        return entry[0] if entry is not None else default

    def age(self, key):
        """Seconds since `key` was last written, or None if never written."""
        with self._lock:
            entry = self._slots.get(key)
        if entry is None:
            return None
        return time.monotonic() - entry[1]

    def snapshot(self):
        with self._lock:
            return {k: v[0] for k, v in self._slots.items()}
