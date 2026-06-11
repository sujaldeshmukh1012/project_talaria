import time

from pymavlink import mavutil

# --------------------------------------------------------------------------------------
# RESET COMMAND
MAVLINK_CMD_SIM_RESET = 31000

# --------------------------------------------------------------------------------------
# MOTOR CONTROLS
# --------------------------------------------------------------------------------------

MOTOR_FRONT_LEFT = 0
MOTOR_FRONT_RIGHT = 1
MOTOR_BACK_LEFT = 0
MOTOR_BACK_RIGHT = 0

def update_motor_control(mavlink_conn, system_boot_ms):
    motor_rpms = [MOTOR_FRONT_LEFT, MOTOR_FRONT_RIGHT, MOTOR_BACK_LEFT, MOTOR_BACK_RIGHT, 0, 0, 0, 0]
    mavlink_conn.mav.set_actuator_control_target_send(
        int(time.time() * 1e6),
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        0,
        motor_rpms
    )

# --------------------------------------------------------------------------------------
# ATTITUDE CONTROLS
# --------------------------------------------------------------------------------------
PITCH_RATE = -0.3   # rad/s (negative = pitch forward)
ROLL_RATE  = 0.0
YAW_RATE   = 0.0
THRUST     = 0.6    # 0.0 - 1.0

RATES_ATTITUDE_MASK = (
    mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE
)

def update_attitude_flight_control(mavlink_conn, system_boot_ms):
    now_ms = int(time.time() * 1000)

    """
    Sets a desired vehicle attitude. Used by an external controller to
    command the vehicle (manual controller or other system).
    
    time_boot_ms              : Timestamp (time since system boot). [ms] (type:uint32_t)
    target_system             : System ID (type:uint8_t)
    target_component          : Component ID (type:uint8_t)
    type_mask                 : Bitmap to indicate which dimensions should be ignored by the vehicle. (type:uint8_t, values:ATTITUDE_TARGET_TYPEMASK)
    q                         : Attitude quaternion (w, x, y, z order, zero-rotation is 1, 0, 0, 0) (type:float)
    body_roll_rate            : Body roll rate [rad/s] (type:float)
    body_pitch_rate           : Body pitch rate [rad/s] (type:float)
    body_yaw_rate             : Body yaw rate [rad/s] (type:float)
    thrust                    : Collective thrust, normalized to 0 .. 1 (-1 .. 1 for vehicles capable of reverse trust) (type:float)
    """
    mavlink_conn.mav.set_attitude_target_send(
        now_ms - system_boot_ms,
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        RATES_ATTITUDE_MASK,
        [1, 0, 0, 0],  # dummy quaternion (ignored)
        ROLL_RATE,
        PITCH_RATE,
        YAW_RATE,
        THRUST
    )

# --------------------------------------------------------------------------------------
# POSITION / VELOCITY CONTROLS
# --------------------------------------------------------------------------------------
VELOCITY_POSITION_MASK = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |

        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |

        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
)

def clamp(value, min_value, max_value):
    return max(min_value, min(max_value, value))

def update_velocity_flight_control(mavlink_conn, system_boot_ms, vx, vy, vz, yaw_rate):
    now_ms = int(time.time() * 1000)

    """
    Sets a desired vehicle position in a local north-east-down coordinate
    frame. Used by an external controller to command the vehicle
    (manual controller or other system).

    time_boot_ms              : Timestamp (time since system boot). [ms] (type:uint32_t)
    target_system             : System ID (type:uint8_t)
    target_component          : Component ID (type:uint8_t)
    coordinate_frame          : Valid options are: MAV_FRAME_LOCAL_NED = 1, MAV_FRAME_LOCAL_OFFSET_NED = 7, MAV_FRAME_BODY_NED = 8, MAV_FRAME_BODY_OFFSET_NED = 9 (type:uint8_t, values:MAV_FRAME)
    type_mask                 : Bitmap to indicate which dimensions should be ignored by the vehicle. (type:uint16_t, values:POSITION_TARGET_TYPEMASK)
    x                         : X Position in NED frame [m] (type:float)
    y                         : Y Position in NED frame [m] (type:float)
    z                         : Z Position in NED frame (note, altitude is negative in NED) [m] (type:float)
    vx                        : X velocity in NED frame [m/s] (type:float)
    vy                        : Y velocity in NED frame [m/s] (type:float)
    vz                        : Z velocity in NED frame [m/s] (type:float)
    afx                       : X acceleration or force (if bit 10 of type_mask is set) in NED frame in meter / s^2 or N [m/s/s] (type:float)
    afy                       : Y acceleration or force (if bit 10 of type_mask is set) in NED frame in meter / s^2 or N [m/s/s] (type:float)
    afz                       : Z acceleration or force (if bit 10 of type_mask is set) in NED frame in meter / s^2 or N [m/s/s] (type:float)
    yaw                       : yaw setpoint [rad] (type:float)
    yaw_rate                  : yaw rate setpoint [rad/s] (type:float)
    """
    mavlink_conn.mav.set_position_target_local_ned_send(
        now_ms - system_boot_ms,
        mavlink_conn.target_system,
        mavlink_conn.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        VELOCITY_POSITION_MASK,
        0.0, 0, 0.0,    # ignored position NED
        vx, vy, vz,
        0.0, 0, 0.0,    # ignored acceleration
        0,              # ignored yaw
        yaw_rate
    )

# --------------------------------------------------------------------------------------
# Control Loop
# --------------------------------------------------------------------------------------

CONTROL_HZ = 50

MAX_FORWARD_SPEED = 2.0
SEARCH_FORWARD_SPEED = 0.25
SEARCH_YAW_RATE = 0.35
MAX_LATERAL_SPEED = 1.0
MAX_VERTICAL_SPEED = 0.7
MAX_YAW_RATE = 0.9

GATE_DETECTION_TIMEOUT_S = 0.35
LATERAL_GAIN = 0.9
VERTICAL_GAIN = 0.45
YAW_GAIN = 0.7

class Controller:
    def __init__(self, sim_conn, data, system_boot_ms):
        self.sim_conn = sim_conn
        self.data = data
        self.system_boot_ms = system_boot_ms
        self.last_debug_print = 0.0

    def update(self):
        command = self.compute_gate_follow_command()
        update_velocity_flight_control(
            self.sim_conn,
            self.system_boot_ms,
            command["vx"],
            command["vy"],
            command["vz"],
            command["yaw_rate"],
        )

        time.sleep(1.0 / CONTROL_HZ)

    def compute_gate_follow_command(self):
        detection = self.data.get("gate_detection", {})
        now = time.time()
        visible = (
            detection.get("visible", False)
            and now - detection.get("updated_at", 0.0) <= GATE_DETECTION_TIMEOUT_S
        )

        if not visible:
            self._debug_status("searching", None)
            return {
                "vx": SEARCH_FORWARD_SPEED,
                "vy": 0.0,
                "vz": 0.0,
                "yaw_rate": SEARCH_YAW_RATE,
            }

        error_x, error_y = detection.get("center_error", (0.0, 0.0))
        bbox = detection.get("bbox", (0, 0, 0, 0))
        frame = self.data.get("latest_frame", {})
        frame_shape = frame.get("shape", (360, 640, 3))
        frame_area = max(1, frame_shape[0] * frame_shape[1])
        bbox_area_ratio = (bbox[2] * bbox[3]) / float(frame_area)

        forward_speed = clamp(MAX_FORWARD_SPEED * (1.0 - 0.45 * abs(error_x)), 0.6, MAX_FORWARD_SPEED)
        if bbox_area_ratio > 0.45:
            forward_speed = 1.0

        # BODY_NED: +Y is right, +Z is down. Positive image x error means the
        # gate is right of center; positive image y error means it is lower.
        lateral_speed = clamp(error_x * LATERAL_GAIN, -MAX_LATERAL_SPEED, MAX_LATERAL_SPEED)
        vertical_speed = clamp(error_y * VERTICAL_GAIN, -MAX_VERTICAL_SPEED, MAX_VERTICAL_SPEED)
        yaw_rate = clamp(error_x * YAW_GAIN, -MAX_YAW_RATE, MAX_YAW_RATE)

        command = {
            "vx": forward_speed,
            "vy": lateral_speed,
            "vz": vertical_speed,
            "yaw_rate": yaw_rate,
        }
        self._debug_status("tracking", command)
        return command

    def _debug_status(self, mode, command):
        now = time.time()
        if now - self.last_debug_print < 1.0:
            return
        self.last_debug_print = now
        race_status = self.data.get("race_status", {})
        gate_index = race_status.get("active_gate_index", "?")
        if command is None:
            print(f"Control: {mode}, active_gate={gate_index}", flush=True)
        else:
            print(
                "Control: %s, active_gate=%s, vx=%.2f vy=%.2f vz=%.2f yaw_rate=%.2f"
                % (mode, gate_index, command["vx"], command["vy"], command["vz"], command["yaw_rate"]),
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
