"""
Trot gait generator for Yertle.

Diagonal pairs move together (lf+rb, then rf+lb). Each leg spends half the
cycle in the air (swing) and half on the ground (stance):

  swing   foot lifts on a half-sine arc and travels forward smoothly
  stance  foot stays on the ground and slides back at constant speed, so the
          body is pushed along evenly instead of surging

The drive command is three numbers in -1..1 - forward, sideways and turn -
which are rate-limited so starting, stopping and changing direction never jerk
the legs. When the command returns to zero the feet are set down and the
cycle stops.

All offsets are in the robot protocol frame (see kinematics.py): x forward,
y down (negative = foot up), z to the robot's right.
"""
import math

from kinematics import HIP_POSITIONS, LEGS

PAIR_PHASE = {"lf": 0.0, "rb": 0.0, "rf": 0.5, "lb": 0.5}


class GaitParams:
    def __init__(self):
        self.step_height = 3.0   # cm the foot lifts at the top of the arc
        self.stride = 4.0        # cm, forward/back half-stride at full command
        self.side_stride = 3.0   # cm, sideways half-stride at full command
        self.turn = 10.0         # deg of body yaw per step at full command
        self.frequency = 2.0     # gait cycles per second
        self.max_offset = 6.0    # cm, cap on horizontal foot travel


class TrotGait:
    COMMAND_RATE = 2.5   # how fast the smoothed command may change, per second
    SETTLE_RATE = 3.0    # how fast the step height fades in/out, per second

    def __init__(self, params=None):
        self.params = params or GaitParams()
        self.phase = 0.0
        self.cmd = [0.0, 0.0, 0.0]      # smoothed forward, side, turn
        self.target = [0.0, 0.0, 0.0]
        self.activity = 0.0             # 0 = standing, 1 = full steps

    def set_command(self, forward, side, turn):
        self.target = [max(-1.0, min(1.0, v)) for v in (forward, side, turn)]

    def stop(self):
        self.target = [0.0, 0.0, 0.0]

    def halt(self):
        """Stop immediately - feet straight back to neutral."""
        self.stop()
        self.cmd = [0.0, 0.0, 0.0]
        self.activity = 0.0
        self.phase = 0.0

    @property
    def walking(self):
        return self.activity > 0.0

    def update(self, dt):
        """Advance the gait by dt seconds and return per-leg offsets."""
        step = self.COMMAND_RATE * dt
        for i in range(3):
            delta = self.target[i] - self.cmd[i]
            self.cmd[i] += max(-step, min(step, delta))

        wants_motion = any(abs(v) > 1e-3 for v in self.target) or any(abs(v) > 1e-3 for v in self.cmd)
        settle = self.SETTLE_RATE * dt
        if wants_motion:
            self.activity = min(1.0, self.activity + settle)
        else:
            self.activity = max(0.0, self.activity - settle)

        if self.activity <= 0.0:
            self.phase = 0.0
            return {leg: (0.0, 0.0, 0.0) for leg in LEGS}

        self.phase = (self.phase + self.params.frequency * dt) % 1.0
        return {leg: self._leg_offset(leg) for leg in LEGS}

    def _leg_direction(self, leg):
        """Horizontal travel (x, z) for this leg at full stride, in cm."""
        p = self.params
        fwd, side, turn = self.cmd
        dx = fwd * p.stride
        dz = side * p.side_stride
        if turn:
            # Rotating the body by angle a about its centre moves a hip at
            # (hx, hz) by a * (hz, -hx) in this frame (z points right).
            hx, hz = HIP_POSITIONS[leg]
            a = math.radians(turn * p.turn) / 2.0   # half-stride
            dx += a * hz
            dz += -a * hx
        mag = math.hypot(dx, dz)
        if mag > p.max_offset:
            dx, dz = dx * p.max_offset / mag, dz * p.max_offset / mag
        return dx, dz

    def _leg_offset(self, leg):
        dx, dz = self._leg_direction(leg)
        t = (self.phase + PAIR_PHASE[leg]) % 1.0
        if t < 0.5:
            s = t / 0.5
            travel = -math.cos(math.pi * s)          # -1 -> +1, eased
            lift = self.params.step_height * math.sin(math.pi * s) * self.activity
        else:
            s = (t - 0.5) / 0.5
            travel = 1.0 - 2.0 * s                   # +1 -> -1, constant speed
            lift = 0.0
        return (dx * travel, -lift, dz * travel)
