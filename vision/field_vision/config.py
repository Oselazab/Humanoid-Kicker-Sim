"""Field layout and marker settings (agreed setup, Dec 2026). Edit to match the real field.

Field frame: origin at one outer corner of the printed mat, x along the length,
y across, z up, metres. The printed soccer mat is 2.362 x 1.143 m with 20 cm walls
on every edge. The four corner markers lie flat in the green strips behind the goal lines.
"""
ARUCO_DICT = "DICT_4X4_50"

MAT_LENGTH = 2.362     # m, x
MAT_WIDTH = 1.143      # m, y
WALL_HEIGHT = 0.20     # m

CORNER_MARKER_SIZE = 0.10   # m, black square side (print with a 1 cm white border)
CORNER_MARKERS = {          # id: centre (x, y)
    0: (0.120, 0.110),
    1: (MAT_LENGTH - 0.120, 0.110),
    2: (MAT_LENGTH - 0.120, MAT_WIDTH - 0.110),
    3: (0.120, MAT_WIDTH - 0.110),
}

# A goal = ball touching an end wall between the penalty-box side lines (56 cm, centred)
GOAL_HALF_WIDTH = 0.28
GOALS = {"right": (MAT_LENGTH, MAT_WIDTH / 2), "left": (0.0, MAT_WIDTH / 2)}
ATTACK = "right"            # which goal we shoot at

# Camera: AUKEY PC-LM7 webcam (70 deg, taken as the diagonal -> about 63 x 38 deg at 16:9),
# 2.00 m above the mat centre, looking straight down, image x along the field length.
# Alternative: GXIVISION dual-lens, left lens only (--dual-left), 1.50 m, CAMERA_HFOV = 90.
CAMERA_POS = (MAT_LENGTH / 2, MAT_WIDTH / 2, 2.00)
CAMERA_DFOV = 70.0                       # deg, diagonal (as quoted for the webcam)
CAMERA_HFOV = 62.8                       # deg, horizontal at 16:9; only used until camera.yml exists

ROBOT_MARKER_IDS = {10: "us_1", 11: "us_2", 20: "them_1", 21: "them_2"}
ROBOT_MARKER_ID = 10        # the robot this laptop drives
ROBOT_MARKER_SIZE = 0.06    # m, black square side, flat on the chest top (camera bracket removed)
ROBOT_MARKER_HEIGHT = 0.350 # m above the mat in READY (MuJoCo); measure on the real robot
ROBOT_MARKER_OFFSET = (0.027, 0.0)  # m, marker centre minus torso origin in READY, robot frame (x fwd, y left).
# Not (0.019, 0): the torso leans forward in the READY crouch (MuJoCo: 2.5-2.9 cm).

BALL_RADIUS = 0.0325        # tennis ball
BALL_HSV_LO = (25, 80, 80)  # tennis-ball yellow; the mat green is H ~ 45-60
BALL_HSV_HI = (38, 255, 255)

def goal_point():
    return GOALS[ATTACK]
