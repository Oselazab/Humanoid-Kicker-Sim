"""The robot's move library, read from the firmware header (firmware/.../moves.h).

The ESP32 plays these keyframes itself; this module reads the same file so the ROS side
(RViz playback in simulation, move durations, the kick strike patch) never drifts from
what the robot runs.
"""
import re
from bisect import bisect_right

JOINTS = ["hip_pitch_l", "hip_pitch_r", "knee_pitch_l", "knee_pitch_r", "ankle_pitch_l",
          "ankle_pitch_r", "shoulder_pitch_l", "shoulder_pitch_r", "elbow_pitch_l", "elbow_pitch_r"]
HIP_R, KNEE_R, ANKLE_R = 1, 3, 5
SERVO_SPEED = 7.48   # rad/s, as SERVO_SPEED_RAD_S in moves.h


class MoveTable:
    def __init__(self, path):
        text = open(path).read()
        m = re.search(r"#define SERVO_SPEED_RAD_S ([0-9.]+)f", text)
        self.speed = float(m.group(1)) if m else SERVO_SPEED
        arrays = {}
        for name, body in re.findall(r"static const Key (\w+)\[\] = \{(.*?)\n\};", text, re.S):
            keys = []
            for t, q in re.findall(r"\{(\d+), \{([^}]*)\}\}", body):
                keys.append((int(t) / 1000.0, [int(v) / 1000.0 for v in q.split(",")]))
            arrays[name] = keys
        self.moves = {}
        for cmd, arg, n, name in re.findall(r'\{"(\w+)", (\d+), (\d+), (\w+)\}', text):
            self.moves[(cmd, int(arg))] = arrays[name]
        if not self.moves:
            raise ValueError(f"no moves found in {path}")

    def find(self, cmd, arg=0):
        """Same lookup as findMove() in the firmware: exact arg, else the arg-0 entry."""
        return self.moves.get((cmd, int(arg))) or self.moves.get((cmd, 0))

    def duration(self, cmd, arg=0):
        keys = self.find(cmd, arg)
        return keys[-1][0] if keys else 0.0

    @staticmethod
    def target(keys, t):
        """Linear interpolation between keyframes, as target() in the firmware."""
        if t >= keys[-1][0]:
            return list(keys[-1][1])
        i = max(0, bisect_right([k[0] for k in keys], t) - 1)
        (t0, q0), (t1, q1) = keys[i], keys[i + 1]
        s = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
        return [a + s * (b - a) for a, b in zip(q0, q1)]


def patch_strike(keys, hip, knee, ankle):
    """Copy of the kick keyframes with the right-leg strike pose replaced.

    The strike keyframes are the ones where the right hip is furthest forward (the tuned
    kick holds that pose for two keyframes). Same rule as in the firmware."""
    hip_min = min(q[HIP_R] for _, q in keys)
    out = []
    for t, q in keys:
        q = list(q)
        if abs(q[HIP_R] - hip_min) < 1e-6:
            q[HIP_R], q[KNEE_R], q[ANKLE_R] = hip, knee, ankle
        out.append((t, q))
    return out


class Player:
    """Plays one move with the firmware's servo speed limit, for simulation and RViz."""
    def __init__(self, table, q0):
        self.table, self.q = table, list(q0)
        self.keys, self.t = None, 0.0

    def start(self, keys):
        self.keys, self.t = keys, 0.0

    @property
    def busy(self):
        return self.keys is not None

    def step(self, dt):
        """Advance dt seconds. Returns True on the step the move finishes."""
        if self.keys is None:
            return False
        self.t += dt
        tgt = self.table.target(self.keys, self.t)
        lim = self.table.speed * dt
        self.q = [q + max(-lim, min(lim, g - q)) for q, g in zip(self.q, tgt)]
        if self.t >= self.keys[-1][0]:
            self.keys = None
            return True
        return False
