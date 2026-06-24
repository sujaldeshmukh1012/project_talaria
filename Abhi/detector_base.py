#
# Shared gate-detection interface and result format.
#
# Every detector (RF-DETR, classical CV, future models) implements:
#     detect(bgr_frame) -> dict | None
# and returns the SAME dict shape so the perception thread and controller are
# agnostic to the backend.
#

import config


def make_detection(x1, y1, x2, y2, confidence):
    """Build the canonical gate-detection dict from a pixel bbox.

    Keys:
      bbox              (x1, y1, x2, y2) pixel corners
      center_px         (cx, cy) gate centre in image pixels
      confidence        detector confidence 0..1
      apparent_width_px gate width in pixels (range proxy)
      err_x             normalised lateral error (-1..1), +ve = gate right of centre
      err_y             normalised vertical error (-1..1), +ve = gate below centre
                        (raw image error; the camera up-tilt is corrected later
                         in geometry.pixel_to_body_ray, not here)
    """
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    return {
        "bbox": (float(x1), float(y1), float(x2), float(y2)),
        "center_px": (float(cx), float(cy)),
        "confidence": float(confidence),
        "apparent_width_px": float(abs(x2 - x1)),
        "err_x": (cx - config.CX) / config.CX,
        "err_y": (cy - config.CY) / config.CY,
    }


class GateDetector:
    """Detector interface. Subclasses implement detect()."""

    name = "base"

    def detect(self, bgr_frame):
        raise NotImplementedError
