#
# Perception thread.
#
# Reads the latest camera frame off the StateBus, runs the configured gate
# detector, and publishes the detection back to the bus under "gate_detection".
# Runs in its own thread at ~PERCEPTION_HZ so heavy inference never blocks the
# 250 Hz controller, which only ever reads the newest detection.
#

import threading
import time

import config
from detector_cv import CVGateDetector


def build_detector():
    """Construct the configured detector, falling back to CV on any problem."""
    backend = config.DETECTOR_BACKEND.lower()
    if backend == "rfdetr":
        try:
            from detector_rfdetr import RFDETRGateDetector, RFDETRUnavailable

            try:
                det = RFDETRGateDetector()
                print(f"Perception: using RF-DETR detector ({config.RFDETR_WEIGHTS})", flush=True)
                return det
            except RFDETRUnavailable as exc:
                print(f"Perception: RF-DETR unavailable ({exc}); falling back to CV.", flush=True)
        except Exception as exc:  # pragma: no cover - defensive
            print(f"Perception: RF-DETR import failed ({exc}); falling back to CV.", flush=True)

    print("Perception: using classical CV detector.", flush=True)
    return CVGateDetector()


class Perception:
    def __init__(self, data):
        self.data = data
        self.detector = build_detector()
        self.is_running = False
        self.thread = None
        self._last_frame_id = None

    @classmethod
    def create(cls, data):
        p = cls(data)
        p.is_running = True
        p.thread = threading.Thread(target=p._loop, daemon=True)
        p.thread.start()
        return p

    def get_thread_for_join(self):
        self.is_running = False
        return self.thread

    def _loop(self):
        period = 1.0 / config.PERCEPTION_HZ
        while self.is_running:
            frame = self.data.get("latest_frame")
            if frame is None:
                time.sleep(period)
                continue

            frame_id, img, frame_ts_ns = frame
            # Skip re-processing the same frame.
            if frame_id == self._last_frame_id:
                time.sleep(period)
                continue
            self._last_frame_id = frame_id

            try:
                detection = self.detector.detect(img)
            except Exception as exc:  # never let perception kill the pilot
                print(f"Perception: detect() error: {exc}", flush=True)
                detection = None

            if detection is not None:
                detection["frame_id"] = frame_id
                detection["frame_ts_ns"] = frame_ts_ns
                self.data.set("gate_detection", detection)

            time.sleep(period)
