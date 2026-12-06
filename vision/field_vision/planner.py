"""Decide the next move from the robot pose and ball position.

The robot can only walk straight ahead, turn in place, kick with the right foot and
celebrate, so the plan is: walk to a point behind the ball on the shooting line
(going round the ball if the robot is on the wrong side), face the goal, creep forward
until the ball sits in front of the right foot, kick. One move at a time; the camera
is checked again after each move, so drift never accumulates.
"""
import numpy as np
from . import config as C

# What each move does, measured in MuJoCo from READY (mujoco/tools/measure_moves.py,
# 9 runs each, spread under 1 cm / 2 deg). Re-measure on the real robot and update.
WALK_FWD = {2: 0.091, 4: 0.150, 6: 0.223}   # m forward per WALK n
STEP_FWD = 0.044                            # m, STEP (two short steps)
TURN_DEG = {1: 54.5, 2: 109.0, 3: 161.0}    # TURN_L/TURN_R n (pairs with a settle between)
NUDGE_DEG = 11.6                            # NUDGE_L/NUDGE_R 1

# Kick sweet spot (mujoco/tools/kick_window.py): ball centre relative to the torso origin,
# robot frame (x forward, y left). Near (0.12, -0.05) the ball goes 2.4-2.6 m.
BALL_IN_ROBOT = (0.12, -0.05)
KICK_FX = (0.095, 0.145)       # m, accepted ball distance ahead of the torso
KICK_SY = (-0.08, -0.02)       # m, accepted ball offset to the side (negative = right foot side)
# Direction the ball leaves, relative to the robot heading, vs the side offset (MuJoCo, fx 0.10-0.14)
KICK_DIR_SY = [-0.09, -0.07, -0.05, -0.03, -0.01]
KICK_DIR_DEG = [-20.0, 3.0, 5.0, 7.5, 25.0]
GOAL_MARGIN = 0.06             # m, aim this far inside the goal edges
APPROACH_BACKOFF = 0.30        # m behind the kick spot: from there the robot walks at the spot
ARRIVE_TOL = 0.06              # m, close enough to the approach point
CLEARANCE = 0.25               # m, how wide to go round the ball
ALIGN_WALL_MARGIN = 0.15       # m, the last straight walk to the ball may go this close (no big turns there)
KICK_LEFT_CLEAR = 0.26         # m, no kick with a wall closer than this on the robot's left (it falls, sim)
NEAR_BALL = 0.25               # m, closer than this only small turns (NUDGE)
PATH_CLEAR = 0.16              # m, walking paths keep the torso this far from the ball
WALL_MARGIN = 0.28             # m, keep the torso this far from the walls: closer, the arms hit the wall when turning (sim)
AIM_TOL = np.radians(7)

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

def turn_cmd(err):
    """Turn command for a heading error (rad, + = turn left), or None if within AIM_TOL."""
    d = np.degrees(abs(err)); side = "L" if err > 0 else "R"
    for n in (3, 2, 1):
        lower = TURN_DEG[n - 1] if n > 1 else NUDGE_DEG
        if d > (lower + TURN_DEG[n]) / 2: return (f"TURN_{side}", n)
    if d > np.degrees(AIM_TOL): return (f"NUDGE_{side}", 1)
    return None

def walk_cmd(dist):
    """Largest walk that does not overshoot `dist` by more than 2 cm."""
    for n in sorted(WALK_FWD, reverse=True):
        if WALK_FWD[n] <= dist + 0.02:
            return ("WALK", n)
    return ("STEP", 0)

def wall_dist_along(p, d):
    """Distance from p along unit direction d to the first wall."""
    t = []
    for i, size in ((0, C.MAT_LENGTH), (1, C.MAT_WIDTH)):
        if d[i] > 1e-6: t.append((size - p[i]) / d[i])
        elif d[i] < -1e-6: t.append(-p[i] / d[i])
    return min(t)

def seg_dist(a, b, c):
    """Distance from point c to segment a-b."""
    ab = b - a; t = np.clip((c - a) @ ab / max(ab @ ab, 1e-9), 0, 1)
    return np.linalg.norm(a + t * ab - c)

class Planner:
    def __init__(self, goal=None):
        self.goal = np.asarray(goal if goal is not None else C.goal_point(), float)
        self.state = "APPROACH"

    def targets(self, ball):
        ball = np.asarray(ball, float)
        d = self.goal - ball
        aim = np.arctan2(d[1], d[0])
        heading = aim - np.radians(np.interp(BALL_IN_ROBOT[1], KICK_DIR_SY, KICK_DIR_DEG))
        ch, sh = np.cos(heading), np.sin(heading)
        bx, by = BALL_IN_ROBOT
        kick_spot = ball - np.array([ch * bx - sh * by, sh * bx + ch * by])
        approach = kick_spot - APPROACH_BACKOFF * np.array([ch, sh])
        return heading, kick_spot, approach

    def _clip(self, t, m=None):
        m = WALL_MARGIN if m is None else m
        return np.clip(t, m, [C.MAT_LENGTH - m, C.MAT_WIDTH - m])

    def _cramped(self, p, b):
        """Near a wall or the ball, big turns are risky (arms hit the wall, feet hit the ball)."""
        near_wall = min(p[0], p[1], C.MAT_LENGTH - p[0], C.MAT_WIDTH - p[1]) < WALL_MARGIN - 0.02
        return near_wall or np.linalg.norm(p - b) < NEAR_BALL

    def _turn(self, err, p, b):
        t = turn_cmd(err)
        if t and t[0].startswith("TURN") and self._cramped(p, b):
            t = ("NUDGE_" + t[0][-1], 1)
        return t

    def _walk(self, p, yaw, dist):
        """Walk up to `dist`, but never past the wall margin."""
        h = np.array([np.cos(yaw), np.sin(yaw)])
        for n in sorted(WALK_FWD, reverse=True):
            end = p + WALK_FWD[n] * h
            if WALK_FWD[n] <= dist + 0.02 and np.allclose(self._clip(end), end, atol=0.03):
                return ("WALK", n)
        return ("STEP", 0)

    def _go_to(self, p, yaw, target):
        to = self._clip(target) - p
        if np.linalg.norm(to) < ARRIVE_TOL:
            return ("STEP", 0)
        err = wrap(np.arctan2(to[1], to[0]) - yaw)
        t = self._turn(err, p, self._b) if abs(err) > np.radians(15) else None
        return t or self._walk(p, yaw, np.linalg.norm(to))

    def _shot_ok(self, ball, yaw, sy):
        """Would a kick now put the ball between the goal posts?"""
        d = yaw + np.radians(np.interp(sy, KICK_DIR_SY, KICK_DIR_DEG))
        gx, gy = self.goal
        if abs(np.cos(d)) < 1e-3 or np.sign(np.cos(d)) != np.sign(gx - ball[0]):
            return False
        y_at_goal = ball[1] + np.tan(d) * (gx - ball[0])
        return abs(y_at_goal - gy) < C.GOAL_HALF_WIDTH - GOAL_MARGIN

    def next(self, robot, ball, goal=None):
        """Returns (command, arg) or None when finished. robot=(x, y, yaw), ball=(x, y),
        goal = side the referee just saw a goal on (or None)."""
        if self.state == "DONE":
            return None
        if goal is not None:
            self.state = "DONE"
            return ("CELEBRATE", 0) if goal == C.ATTACK else None
        if robot is None or ball is None:
            return ("WAIT", 0)
        x, y, yaw = robot
        p, b = np.array([x, y]), np.asarray(ball, float)
        self._b = b
        heading, spot, approach = self.targets(b)
        u = np.array([np.cos(heading), np.sin(heading)]); n = np.array([-u[1], u[0]])
        # ball in the robot frame
        c, s = np.cos(yaw), np.sin(yaw); rb = b - p
        fx, sy = c * rb[0] + s * rb[1], -s * rb[0] + c * rb[1]

        if self.state == "KICKED":
            self.state = "APPROACH"              # no goal seen: go to the ball again

        # Ball in the sweet spot (whatever the state): kick if it goes in. Near a side wall
        # the ideal spot can't be reached, so there a kick that sends it roughly
        # goalwards is taken too, to get the ball off the wall.
        if KICK_FX[0] <= fx <= KICK_FX[1] and KICK_SY[0] <= sy <= KICK_SY[1]:
            d = yaw + np.radians(np.interp(sy, KICK_DIR_SY, KICK_DIR_DEG))
            aim = np.arctan2(*(self.goal - b)[::-1])
            wall_ball = min(b[1], C.MAT_WIDTH - b[1]) < WALL_MARGIN
            left_clear = wall_dist_along(p, np.array([-np.sin(yaw), np.cos(yaw)])) > KICK_LEFT_CLEAR
            if left_clear and (self._shot_ok(b, yaw, sy) or (wall_ball and np.cos(d - aim) > 0.8)):
                self.state = "KICKED"
                return ("KICK", 0)
            if self.state == "ALIGN":
                return turn_cmd(wrap(heading - yaw)) or turn_cmd(np.sign(wrap(heading - yaw)) * 2 * AIM_TOL)

        if self.state == "ALIGN":
            # 2) ball ahead, roughly on line: walk at the kick spot, steering each move
            to = self._clip(spot, ALIGN_WALL_MARGIN) - p; dist = np.linalg.norm(to)
            if fx > KICK_FX[1] and abs(sy - BALL_IN_ROBOT[1]) < 0.12 and dist < APPROACH_BACKOFF + 0.15:
                if dist < 0.03:
                    return turn_cmd(wrap(heading - yaw)) or ("STEP", 0)
                t = self._turn(wrap(np.arctan2(to[1], to[0]) - yaw), p, b)
                if t: return t
                return walk_cmd(dist - 0.01) if dist > WALK_FWD[2] else ("STEP", 0)
            self.state = "APPROACH"               # lost it: go round again

        # APPROACH: get to the point behind the ball without touching the ball
        approach = self._clip(approach)           # ball near a wall: get as close as the walls allow
        if np.linalg.norm(approach - p) <= ARRIVE_TOL:
            self.state = "ALIGN"
            return self._turn(wrap(np.arctan2(*(spot - p)[::-1]) - yaw), p, b) or ("STEP", 0)
        target = approach
        if seg_dist(p, self._clip(target), b) < PATH_CLEAR:
            side = 1.0 if (p - b) @ n >= 0 else -1.0
            for wp in (b - CLEARANCE * u + side * CLEARANCE * n, b + side * CLEARANCE * n, b + CLEARANCE * u + side * CLEARANCE * n):
                if seg_dist(p, self._clip(wp), b) >= PATH_CLEAR:
                    target = wp; break
            else:
                target = p + side * 0.2 * n        # boxed in: step sideways-ish first
        return self._go_to(p, yaw, target)
