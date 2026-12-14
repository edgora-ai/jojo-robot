"""JoJo A2 shared datums. All geometry is in mm, -Y forward, Z up."""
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
SHOULDER_ANGLE, SHOULDER_Z = 22., 185.
SWING = (-18, 18)


def shoulder(sign):
    t = math.radians(SHOULDER_ANGLE)
    return (sign*math.cos(t), -math.sin(t), 0.), (sign*math.sin(t), math.cos(t), 0.)


# A2 stability & traversability chassis datums (relative to A1: drive -14 mm forward,
# ankle -8 mm forward, follower +14 mm rearward -> 93 mm trail, rollers raised to 8 mm).
DRIVE_X, DRIVE_Y, DRIVE_R, DRIVE_W = 54., -36., 20., 7.
ANKLE_Y = -15.
DECK_Y, DECK_LEN = -26.5, 68.
BALL_Y, BALL_R = 57., 9.525
ROLLER_CLEAR = 8.0
BALLAST_Y, BALLAST_Z = 35.0, 32.5
BALLAST_DIMS = (46.15, 24.0, 16.0)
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
    for name, x, y, r in [('Toe', 23, -55, 10.5), ('HeelIn', 23, 2, 11.0), ('HeelOut', 51, 2, 11.0)]:
        yield name, (sign*x, y, r+ROLLER_CLEAR), r
