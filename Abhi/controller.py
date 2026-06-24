import time

import numpy as np
from pymavlink import mavutil

import config
import geometry

# --------------------------------------------------------------------------------------
# RESET COMMAND
MAVLINK_CMD_SIM_RESET = 31000

# --------------------------------------------------------------------------------------
# POSITION / VELOCITY CONTROL
# --------------------------------------------------------------------------------------
# Body-frame velocity setpoint: ignore position + acceleration + absolute yaw,
# but COMMAND yaw_rate (so we can turn the nose toward the next gate). This is
# the key difference from the SDK example, which ignored yaw_rate too.
VELOCITY_YAWRATE_MASK = (
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)


def send_body_velocity(mavlink_conn, system_boot_ms, vx, vy, vz, yaw_rate):
    """Send a body-frame NED velocity + yaw-rate setpoint to the sim autopilot."""
    now_ms = int(time.time() * 1000)
    mavlink_conn.mav.set_position_target_local_ned_send(
        now_ms - system_boot_ms,
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        VELOCITY_YAWRATE_MASK,
        0.0, 0.0, 0.0,            # position (ignored)
        float(vx), float(vy), float(vz),
        0.0, 0.0, 0.0,            # acceleration (ignored)
        0.0,                      # yaw (ignored)
        float(yaw_rate),
    )


# --------------------------------------------------------------------------------------
# PURSUIT: detection -> body-frame velocity command
# --------------------------------------------------------------------------------------
def pursuit_velocity(detection):
    """Turn a gate detection into a body-frame (vx, vy, vz, yaw_rate) command.

    Uses geometry.pixel_to_body_ray to convert the gate's image position into a
    true body-frame bearing, which correctly accounts for the 20-degree camera
    up-tilt (so a gate at flight level is flown toward, not dived at).
    """
    cx_px, cy_px = detection["center_px"]
    bearing = geometry.pixel_to_body_ray(cx_px, cy_px)  # [forward, right, down] unit
    fwd, right, down = float(bearing[0]), float(bearing[1]), float(bearing[2])

    cruise = config.CRUISE_SPEED_MPS

    # Forward speed: full cruise when the gate is dead ahead, backed off when it
    # is far off-axis so we have time to line up.
    off_axis = min(1.0, (right ** 2 + down ** 2) ** 0.5)
    vx = cruise * max(config.MIN_FORWARD_FRAC, 1.0 - off_axis)

    # Strafe + vertical follow the bearing, clamped for safety.
    vy = float(np.clip(cruise * right, -config.MAX_LATERAL_MPS, config.MAX_LATERAL_MPS))
    vz = float(np.clip(cruise * down, -config.MAX_VERTICAL_MPS, config.MAX_VERTICAL_MPS))

    # Yaw toward the gate (horizontal bearing angle) so it stays in frame and the
    # next gate comes into view as we pass through.
    yaw_rate = config.K_YAW * np.arctan2(right, fwd)

    return vx, vy, vz, float(yaw_rate)


# --------------------------------------------------------------------------------------
# Control Loop
# --------------------------------------------------------------------------------------
class Controller:
    def __init__(self, sim_conn, data, system_boot_ms, fsm=None):
        self.sim_conn = sim_conn
        self.data = data
        self.system_boot_ms = system_boot_ms
        self.fsm = fsm
        self._last_status = 0.0

    def update(self):
        # 1) Safety FSM first: it may force an override (collision brake / search).
        state, override = (None, None)
        if self.fsm is not None:
            state, override = self.fsm.update()

        if override is not None:
            vx, vy, vz, yaw_rate = override
        else:
            detection = self.data.get("gate_detection")
            if detection is not None and detection.get("confidence", 0.0) >= config.DETECTION_CONF_THRESHOLD:
                vx, vy, vz, yaw_rate = pursuit_velocity(detection)
            else:
                # No FSM and no usable detection: gentle forward creep.
                vx, vy, vz, yaw_rate = config.SEARCH_SPEED_MPS, 0.0, 0.0, 0.0

        send_body_velocity(self.sim_conn, self.system_boot_ms, vx, vy, vz, yaw_rate)
        self._maybe_log(state, vx, vy, vz, yaw_rate)

        time.sleep(1.0 / config.CONTROL_HZ)

    def _maybe_log(self, state, vx, vy, vz, yaw_rate):
        now = time.monotonic()
        if now - self._last_status < 1.0:
            return
        self._last_status = now
        det = self.data.get("gate_detection")
        race = self.data.get("race_status")
        gate_idx = race.get("active_gate_index") if race else "?"
        conf = f"{det['confidence']:.2f}" if det else "--"
        print(
            f"[{state or 'FLYING'}] gate#{gate_idx} conf={conf} "
            f"cmd v=({vx:.1f},{vy:.1f},{vz:.1f}) yaw={yaw_rate:.2f}",
            flush=True,
        )

    # -------------------------------
    # Arm the drone
    # -------------------------------
    def arm(self):
        self.sim_conn.mav.command_long_send(
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,  # arm
            0, 0, 0, 0, 0, 0
        )

    def send_sim_reset_command(self):
        self.sim_conn.mav.command_long_send(
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            MAVLINK_CMD_SIM_RESET,
            0,  # confirmation
            0, 0, 0, 0, 0, 0, 0
        )
