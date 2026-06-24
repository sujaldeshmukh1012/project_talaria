#
# RF-DETR (Roboflow) gate detector — the primary perception backend.
#
# Loads a fine-tuned RF-DETR checkpoint and returns the highest-confidence gate
# detection per frame in the shared detection format. Imports of `rfdetr` /
# `torch` are lazy so the rest of the pilot runs without the (large) ML stack
# installed; if the package or the weights file are missing, construction raises
# RFDETRUnavailable and the perception thread falls back to the CV detector.
#
# Training the model:
#   1. Collect frames from the sim (run the pilot with the CV detector, dump
#      vision_rx frames, or use the TRACK_INFO + ODOMETRY auto-label trick).
#   2. Label the gate inner square in Roboflow; fine-tune RF-DETR.
#   3. Export the checkpoint to config.RFDETR_WEIGHTS (default models/rfdetr_gate.pth).
#

import os

import config
from detector_base import GateDetector, make_detection


class RFDETRUnavailable(RuntimeError):
    pass


class RFDETRGateDetector(GateDetector):
    name = "rfdetr"

    def __init__(self, weights=None, gate_class_id=None, conf=None):
        self.weights = weights or config.RFDETR_WEIGHTS
        self.gate_class_id = (
            config.RFDETR_GATE_CLASS_ID if gate_class_id is None else gate_class_id
        )
        self.conf = config.DETECTION_CONF_THRESHOLD if conf is None else conf

        try:
            from rfdetr import RFDETRBase  # noqa: F401  (lazy, heavy import)
        except ImportError as exc:
            raise RFDETRUnavailable(
                "rfdetr package not installed (pip install rfdetr)"
            ) from exc

        if not os.path.exists(self.weights):
            raise RFDETRUnavailable(
                f"RF-DETR weights not found at {self.weights}. Train a model and "
                "export it there, or set AIGP_RFDETR_WEIGHTS."
            )

        # RFDETRBase loads the architecture and the fine-tuned weights.
        self.model = RFDETRBase(pretrain_weights=self.weights)
        # Optimise for repeated single-image inference; safe to skip if absent.
        if hasattr(self.model, "optimize_for_inference"):
            try:
                self.model.optimize_for_inference()
            except Exception:
                pass

    def detect(self, bgr):
        # RF-DETR / supervision expect RGB; the vision stream decodes to BGR.
        import cv2

        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        detections = self.model.predict(rgb, threshold=self.conf)

        # `detections` is a supervision.Detections: .xyxy (N,4), .confidence (N,),
        # .class_id (N,). Pick the most confident gate.
        if detections is None or len(detections) == 0:
            return None

        best_i = -1
        best_conf = -1.0
        for i in range(len(detections)):
            cls = detections.class_id[i] if detections.class_id is not None else self.gate_class_id
            if cls != self.gate_class_id:
                continue
            c = float(detections.confidence[i]) if detections.confidence is not None else 1.0
            if c > best_conf:
                best_conf, best_i = c, i

        if best_i < 0:
            return None

        x1, y1, x2, y2 = (float(v) for v in detections.xyxy[best_i])
        return make_detection(x1, y1, x2, y2, best_conf)
