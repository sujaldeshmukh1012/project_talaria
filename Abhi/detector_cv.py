#
# Classical OpenCV gate detector — the runnable fallback for Round 1.
#
# Round 1 gates are high-contrast, desaturated square outlines (red wireframe
# on a dark scene). This finds the largest convex quad via edge + contour
# fitting. It is good enough to fly Round 1 today and to bootstrap data
# collection for training RF-DETR; swap to detector_rfdetr once a model exists.
#

import cv2
import numpy as np

import config
from detector_base import GateDetector, make_detection


class CVGateDetector(GateDetector):
    name = "cv"

    def __init__(self, min_area_frac=0.01):
        self.min_area = min_area_frac * config.IMG_W * config.IMG_H

    def detect(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(gray, 60, 160)
        edges = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)

        contours, _ = cv2.findContours(
            edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        best_quad = None
        best_area = 0.0
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area or area <= best_area:
                continue
            peri = cv2.arcLength(c, True)
            quad = cv2.approxPolyDP(c, 0.04 * peri, True)
            if len(quad) == 4 and cv2.isContourConvex(quad):
                best_quad = quad.reshape(4, 2)
                best_area = area

        if best_quad is None:
            return None

        x1, y1 = best_quad.min(axis=0)
        x2, y2 = best_quad.max(axis=0)

        # Confidence proxy: how square the quad is (gates are ~1:1). Cheap, but
        # filters obvious non-gate rectangles. Clamped to a sane band.
        w = max(1.0, x2 - x1)
        h = max(1.0, y2 - y1)
        squareness = min(w, h) / max(w, h)
        confidence = float(np.clip(squareness, 0.0, 1.0))

        return make_detection(x1, y1, x2, y2, confidence)
