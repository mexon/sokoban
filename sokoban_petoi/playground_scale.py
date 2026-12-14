"""Playground dimensions in centimetres.

Rail coordinates stay in the original portrait JSON system. Rotate clockwise
for both camera and display: +x points down, +y points left.
"""
from math import hypot

PITCH = 10.0
STEP = PITCH / 2
HOME = (-3.5, 4.75)  # clear even when a cylinder is directly below home
# Scale the original image margins with the 1071-pixel junction spacing.
PAPER = (4960*PITCH/1071, 3507*PITCH/1071)
MARGIN = 36.  # room for the 19.5 cm pre-approach plus body radius
FIELD = (8*STEP + 2*MARGIN, 6*STEP + 2*MARGIN)
BODY = (20., 15.)
GRIP = 14.5  # estimated marker centre to gripping point, separate from body
BOT = 5.
CYLINDER_DIAMETER = 5.
RADIUS = CYLINDER_DIAMETER / 2
CYLINDER_TAG = 5.  # square side including the white border
PX = 640 / FIELD[0]


def world(p):
    return MARGIN + (8-p[1])*STEP, MARGIN + (6-p[0])*STEP


def screen(x, y):
    return round(x*PX), round(402 + (FIELD[1]/2 - y)*PX)


def pixel(p):
    return screen(*world(p))


def configure(c):
    c.FIELD_W, c.FIELD_H = FIELD
    c.PETOI_LENGTH, c.PETOI_WIDTH = BODY
    c.ROBOT_RADIUS = hypot(*BODY)/2
    c.CARRY_RADIUS = c.ROBOT_RADIUS + .5
    c.POCKETBOT_SIZE = (BOT,BOT)
    c.CYLINDER_RADIUS = RADIUS
    c.CYLINDER_TAG_CM = CYLINDER_TAG
    c.GRIP_OFFSET = GRIP
    c.GRID_RESOLUTION = .75
    c.SAFETY_MARGIN = .75
    c.SAFETY_STOP_MARGIN = 1.
    c.PRE_APPROACH_DIST = GRIP + 5
    c.APPROACH_STOP_TOL = .4
    c.WAYPOINT_TOL, c.FINAL_TOL = 1.2, .65
    c.SIM_GRIP_TOL, c.STACK_TOL, c.VERIFY_TOL = 1.65, 1.65, 2.
    c.ALIGN_TOL_DEG, c.APPROACH_TURN_DEG = 3., 4.
    c.SIM_PX_PER_CM = 11
    c.SIM_WALK_SPEED = 5.
    # Reverse speed is 60% of forward speed. If pickup fails, uncover the
    # tag before attempting to reacquire it for the next approach.
    c.VERIFY_BACKUP_TIME = (CYLINDER_TAG / 2**.5 + .5) / (.6*c.SIM_WALK_SPEED)
    # Clear the tag's diagonal before checking it with the overhead camera.
    c.BACKOFF_TIME = (CYLINDER_TAG / 2**.5 + 1.5) / c.SIM_WALK_SPEED
    c.SIM_TURN_RATE = 35.
    c.SIM_SPEED_NOISE = .06
    c.SIM_DRIFT_DEG_S = .6
    c.MARKER_SIZE_CM = 2.
