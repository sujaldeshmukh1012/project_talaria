#
# Camera <-> body geometry for the AI-GP pilot.
#
# Frames (spec 3.8, MAVLink NED convention):
#   BODY:   X forward, Y right, Z down.
#   CAMERA: standard image convention x right, y down, z forward (optical axis),
#           rigidly mounted but tilted UP by CAMERA_TILT_UP_RAD relative to body.
#

import math

import numpy as np

import config


def _rot_y(theta):
    """Rotation about the body Y (right) axis by +theta.

    Applied to the body-forward unit vector [1,0,0] this yields
    [cos, 0, -sin] -> forward-and-up (negative Z is up in NED), i.e. a
    positive theta tilts the pointing direction upward. That is exactly the
    camera's 20-degree up-tilt.
    """
    c, s = math.cos(theta), math.sin(theta)
    return np.array([
        [c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c],
    ])


# Precompute the camera-up-tilt rotation (camera optical axis -> body direction).
_R_TILT = _rot_y(config.CAMERA_TILT_UP_RAD)


def pixel_to_body_ray(u, v):
    """Map an image pixel (u, v) to a unit direction vector in the BODY frame.

    Returns np.array([forward, right, down]) (NED body axes), normalised.

    Because the camera is tilted up 20deg, a gate centred in the image
    (u=CX, v=CY) maps to a body direction that points 20deg above forward,
    which is the correct thing to fly toward.
    """
    # Ray in camera frame (x right, y down, z forward), pinhole model.
    x = (u - config.CX) / config.FX
    y = (v - config.CY) / config.FY
    d_cam = np.array([x, y, 1.0])

    # Reorder camera axes -> body-aligned axes (no tilt yet):
    #   cam z (forward) -> body X (forward)
    #   cam x (right)   -> body Y (right)
    #   cam y (down)    -> body Z (down)
    d_body_aligned = np.array([d_cam[2], d_cam[0], d_cam[1]])

    # Apply the camera's upward tilt to get the true body-frame bearing.
    d_body = _R_TILT @ d_body_aligned

    n = np.linalg.norm(d_body)
    if n < 1e-9:
        return np.array([1.0, 0.0, 0.0])
    return d_body / n


def estimate_range_m(apparent_width_px, gate_width_m=config.GATE_INNER_M):
    """Rough range to a gate from its apparent width in pixels (pinhole).

    range ~= f * real_width / pixel_width. Monocular, single-frame, so this is
    only a proxy; good enough for speed scheduling near gates.
    """
    if apparent_width_px <= 1.0:
        return float("inf")
    return config.FX * gate_width_m / apparent_width_px
