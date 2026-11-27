"""
Yertle kinematics - the single source of truth for leg maths on the PC side.

Coordinate frame used by the robot protocol (the `f` command), per leg, in cm,
measured from that leg's shoulder:
    x  forward (+) / back (-)
    y  down - how far the foot is below the shoulder. The firmware adds
       FIRMWARE_Y_OFFSET (15 cm) to whatever is sent, so y = 0 in an `f`
       command means "15 cm below the shoulder" and negative y lifts the foot.
    z  sideways

`firmware_ik` is a line-for-line port of ServoClass::Ik and filterLimits in
Software/ESP32/firmware/yertle lib.cpp. The simulator goes through exactly the
same function, so the digital twin moves the way the real robot is told to.
If you change the firmware IK or limits, change them here too - the tests in
test_kinematics.py will tell you if the two drift apart.
"""
import math

FEMUR_CM = 13.0
TIBIA_CM = 13.0
MAX_REACH_CM = FEMUR_CM + TIBIA_CM
FIRMWARE_Y_OFFSET = 15.0

# Joint limits from ServoClass::defaultLimits (degrees).
THETA1_LIMITS = (-45.0, 45.0)
THETA2_LIMITS = (-90.0, 20.0)
THETA3_LIMITS = (13.0, 90.0)

LEGS = ("lf", "rf", "lb", "rb")

# Hip positions relative to the body centre, in the protocol frame
# (cm, x forward, z to the robot's right), taken from the hip joints in
# Simulation/yertle.URDF. Used for turning on the spot.
HIP_POSITIONS = {
    "lf": (11.5, -6.4),
    "rf": (11.5, 6.7),
    "lb": (-12.4, -6.5),
    "rb": (-12.4, 6.7),
}

# Body dimensions used by the original body-pose maths (cm).
BODY_LENGTH = 23.0
BODY_WIDTH = 9.0


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


def _sgn(x):
    return (x > 0) - (x < 0)


class IkResult:
    """Joint angles for one leg plus what had to be corrected to get them."""
    __slots__ = ("theta1", "theta2", "theta3", "out_of_reach", "clamped")

    def __init__(self, theta1, theta2, theta3, out_of_reach, clamped):
        self.theta1 = theta1
        self.theta2 = theta2
        self.theta3 = theta3
        self.out_of_reach = out_of_reach
        self.clamped = clamped

    def angles(self):
        return (self.theta1, self.theta2, self.theta3)


def firmware_ik(x, y, z):
    """Port of ServoClass::Ik + filterLimits. Input is the *absolute* foot
    position (already including FIRMWARE_Y_OFFSET), output in degrees.

    Unlike the firmware, an out-of-reach target is pulled back to the edge of
    the workspace instead of producing NaN; `out_of_reach` reports it."""
    if x == 0:
        x = 0.001
    if y == 0:
        y = 0.001
    if z == 0:
        z = 0.001

    distance = math.sqrt(x * x + y * y + z * z)

    if _sgn(x) == 1:
        dir_xy = -1 * (math.atan(y / x) - math.pi + (math.pi / 2))
    else:
        dir_xy = -1 * (math.atan(y / x) + (math.pi / 2))

    if _sgn(z) == 1:
        dir_zy = -1 * (math.atan(y / z) - math.pi + (math.pi / 2))
    else:
        dir_zy = -1 * (math.atan(y / z) + (math.pi / 2))

    dir_xy = math.degrees(dir_xy)
    dir_zy = math.degrees(dir_zy)

    c, a, b = FEMUR_CM, TIBIA_CM, distance
    cos_ang1 = (b * b + c * c - a * a) / (2 * b * c)
    out_of_reach = cos_ang1 > 1.0 or cos_ang1 < -1.0 or distance > MAX_REACH_CM
    ang1 = math.degrees(math.acos(_clamp(cos_ang1, -1.0, 1.0)))

    theta1 = dir_zy
    theta2 = dir_xy - ang1
    theta3 = -dir_xy + 180 - (ang1 + 90)

    limited = (
        _clamp(theta1, *THETA1_LIMITS),
        _clamp(theta2, *THETA2_LIMITS),
        _clamp(theta3, *THETA3_LIMITS),
    )
    clamped = limited != (theta1, theta2, theta3)
    return IkResult(limited[0], limited[1], limited[2], out_of_reach, clamped)


def protocol_ik(foot):
    """IK for a foot given in `f`-command coordinates (y relative)."""
    x, y, z = foot
    return firmware_ik(x, y + FIRMWARE_Y_OFFSET, z)


def servo_angles_to_sim(theta1, theta2, theta3):
    """Firmware joint angles (deg) -> URDF joint targets (rad) for one leg.

    The tibia servo drives the shin through a linkage, so theta3 sets the
    shin's angle relative to the *body*; the URDF knee joint is relative to the
    thigh, hence the theta2 term."""
    shoulder = -theta1
    thigh = -theta2
    knee = (theta3 - 90.0) + theta2
    return (math.radians(shoulder), math.radians(thigh), math.radians(knee))


def feet_to_sim(feet):
    """{'lf': (x,y,z), ...} in protocol coordinates -> 12 URDF targets (rad)
    plus the list of legs that were out of reach or limit-clamped."""
    targets, problems = [], []
    for leg in LEGS:
        r = protocol_ik(feet[leg])
        if r.out_of_reach or r.clamped:
            problems.append(leg)
        targets.extend(servo_angles_to_sim(*r.angles()))
    return targets, problems


def angles_to_sim(angles):
    """{'lf': (t1,t2,t3), ...} firmware degrees -> 12 URDF targets (rad).
    Applies the same joint limits as the firmware."""
    targets = []
    for leg in LEGS:
        t1, t2, t3 = angles[leg]
        targets.extend(servo_angles_to_sim(
            _clamp(t1, *THETA1_LIMITS),
            _clamp(t2, *THETA2_LIMITS),
            _clamp(t3, *THETA3_LIMITS)))
    return targets


def limit_reach(foot, margin_cm=0.5):
    """Pull a protocol-frame foot target back inside the leg's reach."""
    x, y, z = foot
    ay = y + FIRMWARE_Y_OFFSET
    d = math.sqrt(x * x + ay * ay + z * z)
    limit = MAX_REACH_CM - margin_cm
    if d <= limit or d == 0:
        return foot
    s = limit / d
    return (x * s, ay * s - FIRMWARE_Y_OFFSET, z * s)


def body_pose_to_feet(translation, rotation, offsets=None):
    """Foot targets (protocol frame) for a body translation (cm) and rotation
    (deg) - the original YertleUI body-pose maths, unchanged, so behaviour on
    the robot matches what the author tuned. `offsets` adds per-leg gait offsets.
    """
    pos_x, pos_y, pos_z = translation
    theta_x, theta_y, theta_z = rotation
    offsets = offsets or {leg: (0.0, 0.0, 0.0) for leg in LEGS}

    total_y = FIRMWARE_Y_OFFSET + pos_y
    tx = (pos_x, 0.0, 0.0)
    ty = (0.0, pos_y, 0.0)
    tz = (0.0, 0.0, pos_z)
    rx = (0.0, 0.5 * BODY_WIDTH * math.tan(math.radians(theta_x)), total_y * math.sin(math.radians(theta_x)))
    ry = (total_y * math.sin(math.radians(theta_y)), 0.5 * BODY_LENGTH * math.tan(math.radians(theta_y)), 0.0)
    rz = (0.0, 0.5 * BODY_WIDTH * math.tan(math.radians(theta_z)), total_y * math.sin(math.radians(theta_z)))

    feet = {
        "lf": (tx[0] + ty[0] + tz[0] - ry[0] - rx[0] + rz[0],
               tx[1] + ty[1] - tz[1] - ry[1] - rx[1] - rz[1],
               tx[2] + ty[2] + tz[2] - ry[2] + rx[2] - rz[2]),
        "rf": (tx[0] + ty[0] + tz[0] - ry[0] - rx[0] + rz[0],
               tx[1] + ty[1] + tz[1] - ry[1] + rx[1] + rz[1],
               tx[2] + ty[2] + tz[2] - ry[2] + rx[2] - rz[2]),
        "lb": (tx[0] + ty[0] - tz[0] - ry[0] - rx[0] - rz[0],
               tx[1] + ty[1] - tz[1] + ry[1] + rx[1] - rz[1],
               tx[2] + ty[2] + tz[2] - ry[2] - rx[2] - rz[2]),
        "rb": (tx[0] + ty[0] + tz[0] - ry[0] - rx[0] + rz[0],
               tx[1] + ty[1] + tz[1] + ry[1] - rx[1] + rz[1],
               tx[2] + ty[2] + tz[2] - ry[2] - rx[2] - rz[2]),
    }
    return {leg: tuple(f + o for f, o in zip(feet[leg], offsets[leg])) for leg, _ in feet.items()}


def format_feet_command(feet):
    vals = []
    for leg in LEGS:
        vals.extend(feet[leg])
    return "f " + " ".join("%.1f" % v for v in vals)


def format_angles_command(angles):
    vals = []
    for leg in LEGS:
        vals.extend(angles[leg])
    return "a " + " ".join("%.1f" % v for v in vals)
