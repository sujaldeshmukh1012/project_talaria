#
# Central configuration for the AI-GP pilot.
#
# All tunable constants live here so perception / control / geometry stay
# free of magic numbers. Values come from the Technical Specification
# (VADR-TS-002, Issue 00.02) unless noted as a tuning parameter.
#

import math
import os

# --------------------------------------------------------------------------------------
# Network (UDP transport)
# --------------------------------------------------------------------------------------
# The pilot runs natively on macOS; the simulator runs in Parallels (Windows 11).
# Bind to 0.0.0.0 so we receive on whatever interface Parallels delivers packets on.
# The SIMULATOR (Windows side) must be told to SEND to the Mac's reachable IP,
# e.g. 192.168.1.230 (bridged en0). See MAC_PARALLELS.md.
MAVLINK_BIND_IP = os.environ.get("AIGP_MAVLINK_BIND_IP", "0.0.0.0")
MAVLINK_UDP_PORT = int(os.environ.get("AIGP_MAVLINK_UDP_PORT", "14550"))
VISION_BIND_IP = os.environ.get("AIGP_VISION_BIND_IP", "0.0.0.0")
VISION_UDP_PORT = int(os.environ.get("AIGP_VISION_UDP_PORT", "5600"))

# --------------------------------------------------------------------------------------
# Camera intrinsics (spec 3.8) — pinhole, no distortion
# --------------------------------------------------------------------------------------
IMG_W = 640
IMG_H = 360
CX = 320.0
CY = 180.0
FX = 320.0
FY = 320.0

# Camera is rigidly mounted to the body, tilted UPWARD by 20 degrees (spec 3.8).
# Consequence: an object straight ahead in the body-forward direction projects
# BELOW the image centre. Centring a gate in the image would therefore command a
# dive. geometry.pixel_to_body_ray() undoes this tilt so we steer toward the
# gate's true 3-D bearing instead.
CAMERA_TILT_UP_RAD = math.radians(20.0)

# Camera intrinsic matrix (for PnP / projection / auto-labelling).
# NOTE: with these intrinsics HFoV == 90 deg and VFoV ~= 58.7 deg; the spec's
# "VFoV=90" appears to be a typo for HFoV. We trust the explicit fx/fy/cx/cy.
K = [
    [FX, 0.0, CX],
    [0.0, FY, CY],
    [0.0, 0.0, 1.0],
]

# --------------------------------------------------------------------------------------
# Gate geometry (spec 3.7) — metres
# --------------------------------------------------------------------------------------
GATE_OUTER_M = 2.7
GATE_INNER_M = 1.5  # the flyable opening

# --------------------------------------------------------------------------------------
# Perception
# --------------------------------------------------------------------------------------
# Which detector the perception thread uses: "rfdetr" (Roboflow RF-DETR) or "cv"
# (classical OpenCV fallback). If "rfdetr" is selected but the package or the
# trained weights are unavailable, perception falls back to "cv" with a warning,
# so the full control loop is runnable before a model has been trained.
DETECTOR_BACKEND = os.environ.get("AIGP_DETECTOR", "rfdetr")

# Path to the fine-tuned RF-DETR checkpoint exported for this track.
RFDETR_WEIGHTS = os.environ.get(
    "AIGP_RFDETR_WEIGHTS",
    os.path.join(os.path.dirname(__file__), "models", "rfdetr_gate.pth"),
)
# Class id in the trained model that corresponds to a race gate.
RFDETR_GATE_CLASS_ID = int(os.environ.get("AIGP_RFDETR_GATE_CLASS", "0"))

# Minimum detection confidence to act on.
DETECTION_CONF_THRESHOLD = 0.40

# Perception loop target rate. Camera streams at 30 Hz (spec 4.6); no point
# inferring faster than frames arrive.
PERCEPTION_HZ = 30

# --------------------------------------------------------------------------------------
# Control (tuning parameters — completion-first, tune speed up later)
# --------------------------------------------------------------------------------------
CONTROL_HZ = 250  # command TX rate (spec: command rate < 100 Hz applied; sim inner loop is fast)

CRUISE_SPEED_MPS = 4.0      # nominal forward speed while a gate is tracked
SEARCH_SPEED_MPS = 1.0      # gentle creep while no gate is visible
MAX_VERTICAL_MPS = 2.0      # clamp climb/descent to avoid diving/zooming
MAX_LATERAL_MPS = 3.0       # clamp strafe

K_YAW = 1.5                 # yaw-rate gain on horizontal bearing error (rad/s per rad)
MIN_FORWARD_FRAC = 0.35     # never drop forward speed below this fraction of cruise

# --------------------------------------------------------------------------------------
# Safety FSM
# --------------------------------------------------------------------------------------
LOST_GATE_TIMEOUT_S = 0.5   # no detection for this long -> LOST_GATE
YAW_SEARCH_RATE = 0.6       # rad/s gentle yaw while searching
COLLISION_BRAKE_S = 0.3     # hold zero velocity after a hard collision
