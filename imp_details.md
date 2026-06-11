# AI Grand Prix (AI-GP) Virtual Qualifier
## Drone AI Development Reference

Source: AI Grand Prix Technical Specification VADR-TS-002 Issue 00.02 (2026-05-08)

---

# 1. Mission Objective

Develop fully autonomous software capable of navigating a racing drone through a sequence of gates.

Requirements:

- No human intervention during run
- Navigate:
  - Start Gate
  - Intermediate Gates
  - Finish Gate
- Complete course as quickly as possible
- Maximum run duration: 8 minutes

---

# 2. What Your AI Must Do

Input:

- Camera stream
- IMU data
- Vehicle attitude
- Vehicle velocity
- Telemetry

Processing:

- Perception
- Localization
- Planning
- Control

Output:

- MAVLink control commands

---

# 3. Intended System Architecture

```text
Vision + Telemetry
        ↓
   Perception
        ↓
     Planning
        ↓
      Control
        ↓
 Pilot Commands
        ↓
Stabilized Controller
```

Suggested implementation:

```text
Camera
  ↓
Gate Detection
  ↓
Pose Estimation
  ↓
Trajectory Planning
  ↓
Controller
  ↓
MAVLink Commands
```

---

# 4. Simulator Characteristics

## Physics

- High-fidelity drone simulation
- Rigid body dynamics
- Aerodynamics
- Gravity
- Collision physics

Physics Update Rate:

```text
120 Hz
```

---

# 5. Environment

Contains:

- Start gate
- Intermediate gates
- Finish gate
- Obstacles
- Boundaries
- Terrain structures

---

# 6. Determinism

Important:

All competitors receive:

- Same course
- Same physics
- Same environment

Environment is deterministic.

Meaning:

```text
Same input
=
Same result
```

This enables:

- Automated testing
- Massive simulation
- Reinforcement learning
- Controller tuning

---

# 7. Drone Dimensions

| Parameter | Value |
|------------|---------|
| Width | 280 mm |
| Length | 280 mm |
| Height | 160 mm |

---

# 8. Gate Dimensions

## Outer Gate

| Parameter | Value |
|------------|---------|
| Width | 2700 mm |
| Height | 2700 mm |
| Depth | 260 mm |

## Inner Flyable Opening

| Parameter | Value |
|------------|---------|
| Width | 1500 mm |
| Height | 1500 mm |
| Depth | 260 mm |

---

# 9. Coordinate System

Convention:

```text
NED
```

Meaning:

```text
X = North (Forward)
Y = East (Right)
Z = Down
```

---

## MAV_FRAME_LOCAL_NED

Origin:

```text
Drone arm location
```

Axes:

```text
X Forward
Y Right
Z Down
```

---

## MAV_FRAME_BODY_NED

Origin:

```text
Drone body center
```

Axes:

```text
X Forward
Y Right
Z Down
```

---

# 10. Camera Model

Camera Type:

```text
Pinhole Camera
```

Lens Distortion:

```text
None
```

---

## Resolution

```text
640 × 360
```

---

## Camera Intrinsics

Principal Point:

```text
cx = 320
cy = 180
```

Focal Length:

```text
fx = 320
fy = 320
```

---

## Field of View

```text
Vertical FoV = 90°
```

---

## Camera Orientation

Camera is tilted:

```text
20° upward
```

relative to body frame.

---

# 11. Body → Camera Transform

Camera origin:

```text
Same as body origin
```

Rotation:

```text
+20° pitch
```

---

# 12. Body → IMU Transform

Identity Transform:

```text
Body Frame == IMU Frame
```

No offsets.

---

# 13. GPS Availability

GPS:

```text
NOT AVAILABLE
```

Absolute Position:

```text
NOT AVAILABLE
```

Geographic Coordinates:

```text
NOT AVAILABLE
```

Your AI must operate entirely using:

- Vision
- IMU
- Telemetry

---

# 14. MAVLink Communication

Protocol:

```text
MAVLink 2
```

Transport:

```text
UDP
```

---

# 15. Supported MAVLink Messages

## Simulator → Client

### HEARTBEAT

Purpose:

```text
Connection status
```

---

### ATTITUDE

Provides:

```text
Roll
Pitch
Yaw
```

---

### HIGHRES_IMU

Provides:

```text
Accelerometer
Gyroscope
IMU data
```

---

### TIMESYNC

Provides:

```text
Time synchronization
```

---

## Client → Simulator

### SET_POSITION_TARGET_LOCAL_NED

Position control.

---

### SET_ATTITUDE_TARGET

Attitude control.

---

# 16. Command Constraints

Maximum Command Rate:

```text
< 100 Hz
```

Heartbeat Minimum:

```text
2 Hz
```

Physics:

```text
120 Hz
```

Camera:

```text
30 Hz
```

---

# 17. Telemetry Available

Telemetry includes:

- Attitude
- Orientation
- Linear velocity
- System status

---

# 18. Vision Stream

## Stream Rate

```text
30 Hz
```

---

## Resolution

```text
640 × 360
```

---

## Protocol

```text
UDP
```

---

## Default Port

```text
5600
```

---

## Endianness

```text
Little Endian
```

---

# 19. Vision Packet Structure

## Header Size

```text
24 bytes
```

---

## frame_id

Type:

```text
uint32
```

Purpose:

```text
Unique frame number
```

---

## chunk_id

Type:

```text
uint16
```

Purpose:

```text
Packet index
```

---

## total_chunks

Type:

```text
uint16
```

Purpose:

```text
Number of packets in frame
```

---

## jpeg_size

Type:

```text
uint32
```

Purpose:

```text
Final image size
```

---

## payload_size

Type:

```text
uint32
```

Purpose:

```text
Chunk size
```

---

## sim_time_ns

Type:

```text
uint64
```

Purpose:

```text
Simulator timestamp
```

---

# 20. Recommended Perception Pipeline

## Stage 1

Gate Detection

Methods:

- Color thresholding
- Contours
- Deep learning

Output:

```text
Gate corners
Gate center
Confidence
```

---

## Stage 2

Pose Estimation

Use:

```python
cv2.solvePnP()
```

Known dimensions:

```text
1500 mm × 1500 mm
```

Known camera matrix:

```text
fx=320
fy=320
cx=320
cy=180
```

Output:

```text
Relative gate position
Relative gate orientation
Distance
Yaw error
Pitch error
```

---

## Stage 3

State Estimation

Possible methods:

- EKF
- Complementary filter
- Visual-Inertial Odometry

Inputs:

- Camera
- IMU
- Velocity

Outputs:

```text
State estimate
```

---

## Stage 4

Planning

Generate:

```text
Desired trajectory
```

Methods:

- Pure Pursuit
- Splines
- MPC

---

## Stage 5

Control

Methods:

- PID
- LQR
- MPC

Outputs:

```text
SET_ATTITUDE_TARGET
SET_POSITION_TARGET_LOCAL_NED
```

---

# 21. Qualification Phase

Objective:

Successfully complete course.

Course:

```text
Start Gate
↓
Intermediate Gates
↓
Finish Gate
```

Maximum Duration:

```text
8 minutes
```

Human intervention:

```text
Immediate disqualification
```

---

# 22. Most Important Engineering Facts

1. GPS unavailable

2. Camera only 30 Hz

3. Physics 120 Hz

4. Camera tilted +20°

5. Known gate size

6. Known camera intrinsics

7. Deterministic environment

8. MAVLink UDP interface

9. Position and attitude targets supported

10. Round 1 is primarily a gate detection + traversal problem

11. Sim-to-real transfer will matter for later stages

12. Fastest likely architecture:

```text
OpenCV
↓
Gate Detection
↓
PnP Pose Estimation
↓
EKF
↓
PID/MPC
↓
MAVLink
```