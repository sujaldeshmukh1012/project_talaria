#
# Minimal safety state machine for Phase 1.
#
# States:
#   FLYING              gate tracked -> normal pursuit
#   LOST_GATE           no detection for LOST_GATE_TIMEOUT_S -> slow + yaw search
#   COLLISION_RECOVERY  hard collision (threat_level 2) -> brake briefly, then resume
#
# The FSM does not itself command the drone; it returns the current state and an
# optional velocity OVERRIDE that the controller applies in place of the pursuit
# command. This keeps perception->planning->control cleanly separated.
#

import time

import config

FLYING = "FLYING"
LOST_GATE = "LOST_GATE"
COLLISION_RECOVERY = "COLLISION_RECOVERY"


class SafetyFSM:
    def __init__(self, data):
        self.data = data
        self.state = FLYING
        self._collision_until = 0.0
        self._last_collision_seen = None
        self._search_sign = 1.0

    def _check_collision(self):
        """Trip into COLLISION_RECOVERY on a fresh hard (threat_level 2) hit."""
        collision = self.data.get("collision")
        if not collision:
            return
        stamp = collision.get("stamp")
        if stamp == self._last_collision_seen:
            return  # already handled this event
        self._last_collision_seen = stamp
        if collision.get("threat_level", 0) >= 2:
            self._collision_until = time.monotonic() + config.COLLISION_BRAKE_S
            self.state = COLLISION_RECOVERY

    def update(self):
        """Advance the FSM. Returns (state, override_velocity_or_None).

        override is (vx, vy, vz, yaw_rate) in body NED when the FSM takes over,
        else None to let the pursuit controller drive.
        """
        now = time.monotonic()
        self._check_collision()

        # Collision recovery takes priority: hold zero until the brake window ends.
        if self.state == COLLISION_RECOVERY:
            if now < self._collision_until:
                return self.state, (0.0, 0.0, 0.0, 0.0)
            self.state = FLYING  # resume; re-evaluate below

        det_age = self.data.age("gate_detection")
        have_gate = det_age is not None and det_age <= config.LOST_GATE_TIMEOUT_S
        detection = self.data.get("gate_detection")
        if detection is not None and detection.get("confidence", 0.0) < config.DETECTION_CONF_THRESHOLD:
            have_gate = False

        if have_gate:
            self.state = FLYING
            return self.state, None

        # No usable gate -> creep forward and yaw-search toward last-seen side.
        self.state = LOST_GATE
        if detection is not None:
            # Bias the search toward where the gate was last seen.
            self._search_sign = 1.0 if detection.get("err_x", 0.0) >= 0 else -1.0
        yaw_rate = self._search_sign * config.YAW_SEARCH_RATE
        return self.state, (config.SEARCH_SPEED_MPS, 0.0, 0.0, yaw_rate)
