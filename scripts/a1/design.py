"""JoJo A1 shared datums. All geometry is in mm, -Y forward, Z up."""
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

DRIVE_X, DRIVE_Y, DRIVE_R, DRIVE_W = 54., -22., 20., 7.
BALL_Y, BALL_R = 43., 9.525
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
    for name, x, y, r in [('Toe', 23, -43, 11), ('HeelIn', 23, 14, 12.5), ('HeelOut', 51, 14, 12.5)]:
        yield name, (sign*x, y, r+3.5), r
