"""Goal and out-of-play checks from the tracked ball (agreed rule: a goal is the ball
touching an end wall between the penalty-box side lines, 56 cm centred)."""
from . import config as C

TOUCH = 0.015   # m: ball centre within radius + this of the wall counts as touching (vision noise)

def goal_side(ball):
    """'right' / 'left' if the ball is touching that end wall inside the goal width, else None."""
    if ball is None:
        return None
    x, y = ball
    if abs(y - C.MAT_WIDTH / 2) > C.GOAL_HALF_WIDTH:
        return None
    if x >= C.MAT_LENGTH - C.BALL_RADIUS - TOUCH:
        return "right"
    if x <= C.BALL_RADIUS + TOUCH:
        return "left"
    return None

class Referee:
    """Debounced: a goal needs the ball at the wall in `frames` consecutive frames."""
    def __init__(self, frames=2):
        self.frames, self.count, self.last = frames, 0, None
        self.score = {"right": 0, "left": 0}

    def update(self, ball):
        side = goal_side(ball)
        if side and side == self.last:
            self.count += 1
        else:
            self.count = 1 if side else 0
        self.last = side
        if side and self.count == self.frames:
            self.score[side] += 1
            return side
        return None
