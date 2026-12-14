"""JoJo A3 shared datums. All geometry is in mm, -Y forward, Z up."""
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ART = ROOT / 'input/cute-3d-jojo.png'
RX, RZ, CZ = 88., 123., 177.
WALL = 3.
SEAM = 36.
FLOOR = 92.
EYE_X, EYE_Z = 35.5, 237.
PORT, LCD_RADIUS, ACTIVE = 20.2, 19., 16.2

# A3 3-DOF interactive arms (Shoulder Pitch + Shoulder Yaw + Active 2-finger Soft Gripper).
SHOULDER_ANGLE = 14.5
SHOULDER_Y, SHOULDER_Z = -22., 185.
PITCH_X, YAW_X = 94., 112.
PITCH_RANGE = (-35, 55)
YAW_RANGE = (-20, 55)
GRIP_RANGE = (-14, 32)

# A3 high-stability traversability chassis:
# D50x9 mm drive wheels (track 116 mm, axle -36 mm), D25.4 mm rear ball (trail 100 mm),
# front anti-tip balls tucked under inner skate toes (z_bottom 3.4 mm -> catches 4-5 N push at ~5 deg),
# 220 g C360 brass rear ballast, 4 rear decorative wheels raised to 8.0 mm.
DRIVE_X, DRIVE_Y, DRIVE_R, DRIVE_W = 58., -36., 25., 9.
ANKLE_Y = -15.
DECK_X, DECK_W = 34., 31.
DECK_Y, DECK_LEN, DECK_Z = -35.5, 97., 54.25
FRONT_GUARD_X, FRONT_GUARD_Y, FRONT_GUARD_R, FRONT_GUARD_CLEAR = 25., -78., 9.525, 3.4
BALL_Y, BALL_R = 64., 12.7
ROLLER_CLEAR = 8.0
BALLAST_Y, BALLAST_Z = 39.0, 39.25
BALLAST_DIMS = (54.5, 26.0, 18.5)
PACK_Y, PI_Y = 10.0, 8.0
BOW_Z = 313.5
SIDES = ((-1, 'L'), (1, 'R'))


def radius(z):
    return RX * math.sqrt(1 - ((z - CZ) / RZ) ** 2)


def front(x, z):
    return -math.sqrt(radius(z)**2 - x*x)


def eye_frame(sign):
    center = (sign*EYE_X, front(EYE_X, EYE_Z), EYE_Z)
    x, y, z = center
    n = (x, y, (z-CZ)*(RX/RZ)**2)
    return center, tuple(v/math.hypot(*n) for v in n)


def rollers(sign):
    # Rear 4 decorative skate wheels raised to 8 mm clearance; front inner toe slots hold real anti-tip balls.
    for name, x, y, r in [('HeelIn', 25, 6, 10.5), ('HeelOut', 53, 6, 10.5)]:
        yield name, (sign*x, y, r+ROLLER_CLEAR), r
