"""Leg kinematics: IK for the kicking leg, FK of both legs from the measured joint angles.

Kick IK: /kick_target (ball centre in the torso frame, from the behaviour node) -> the
right ankle strike point shifted from the tuned strike by the ball's distance error ->
law-of-cosines IK -> /leg_ik/joint_angles (hip, knee, ankle of the right leg). The motion
controller sends these with the KICK command; the robot plays the stored kick with that
strike pose. FK of the solution is published as a check (/leg_ik/fk_check).

Generic IK (as in the course brief): /foot_target, a PointStamped (x forward, z up) in the
right hip frame -> /leg_ik/joint_angles with the foot kept level.

FK from the measured angles (servo wipers, /joint_states): /leg_fk/ankle_r and /leg_fk/ankle_l,
in the torso frame. While a kick runs, the angles measured at the strike (right hip furthest
forward) are compared with the IK angles and logged (results: IK accuracy).

Parameter log_dir: if set, writes ik_log.csv (every IK solution and the achieved angles).
"""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from . import leg_kinematics as K
from .ros_util import TORSO, point

STRIKE_JOINTS = ["hip_pitch_r", "knee_pitch_r", "ankle_pitch_r"]
WATCH_S = 6.0      # s after an IK solution to look for the strike in /joint_states


class LegIK(Node):
    def __init__(self):
        super().__init__("leg_ik")
        self.declare_parameter("log_dir", "")
        self.pub_q = self.create_publisher(JointState, "/leg_ik/joint_angles", 10)
        self.pub_ok = self.create_publisher(Bool, "/leg_ik/reachable", 10)
        self.pub_target = self.create_publisher(PointStamped, "/leg_ik/target", 10)
        self.pub_fk = self.create_publisher(PointStamped, "/leg_ik/fk_check", 10)
        self.pub_ach = self.create_publisher(JointState, "/leg_ik/achieved", 10)
        self.pub_ar = self.create_publisher(PointStamped, "/leg_fk/ankle_r", 10)
        self.pub_al = self.create_publisher(PointStamped, "/leg_fk/ankle_l", 10)
        self.create_subscription(PointStamped, "/kick_target", self._on_kick, 10)
        self.create_subscription(PointStamped, "/foot_target", self._on_foot, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.watch = None          # (deadline, ik angles, best sample)
        self.log = None
        d = self.get_parameter("log_dir").value
        if d:
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, "ik_log.csv")
            new = not os.path.exists(path)
            self.log_f = open(path, "a", newline="")
            self.log = csv.writer(self.log_f)
            if new:
                self.log.writerow(["time", "kind", "ball_fx", "target_x", "target_z", "q_hip", "q_knee", "q_ankle",
                                   "fk_x", "fk_z", "fk_err_mm", "ok", "ach_hip", "ach_knee", "ach_ankle"])
            self.get_logger().info(f"logging to {path}")

    def _emit(self, stamp, q, ok, target, fk, kind, fx=float("nan")):
        js = JointState()
        js.header.stamp = stamp
        js.name, js.position = list(STRIKE_JOINTS), [float(v) for v in q]
        self.pub_q.publish(js)
        self.pub_ok.publish(Bool(data=bool(ok)))
        self.pub_target.publish(point(stamp, TORSO, target[0], -K.HIP_Y, target[1]))
        self.pub_fk.publish(point(stamp, TORSO, fk[0], -K.HIP_Y, fk[1]))
        err = math.hypot(fk[0] - target[0], fk[1] - target[1]) * 1000
        self.get_logger().info(
            f"{kind}: target ({target[0]:.3f}, {target[1]:.3f}) m -> hip {q[0]:+.3f} knee {q[1]:+.3f} "
            f"ankle {q[2]:+.3f} rad, FK error {err:.2f} mm, {'ok' if ok else 'NOT usable'}")
        if self.log:
            self.log.writerow([f"{time.time():.3f}", kind, f"{fx:.4f}", f"{target[0]:.4f}", f"{target[1]:.4f}",
                               *(f"{v:.4f}" for v in q), f"{fk[0]:.4f}", f"{fk[1]:.4f}", f"{err:.3f}", int(ok), "", "", ""])
            self.log_f.flush()

    def _on_kick(self, m):
        r = K.strike_angles(m.point.x)
        self._emit(m.header.stamp, r["q"], r["ok"], r["target"], r["fk"], "kick", m.point.x)
        self.watch = [time.monotonic() + WATCH_S, r["q"], None]

    def _on_foot(self, m):
        q1, q2, ok = K.ik(m.point.x, m.point.z)
        q = (q1, q2, K.flat_foot_ankle(q1, q2))
        self._emit(m.header.stamp, q, ok, (m.point.x, m.point.z), K.fk(q1, q2), "foot")

    def _on_joints(self, m):
        pos = dict(zip(m.name, m.position))
        if not all(j in pos for j in ("hip_pitch_r", "knee_pitch_r", "hip_pitch_l", "knee_pitch_l")):
            return
        for side, y, pub in (("r", -K.HIP_Y, self.pub_ar), ("l", K.HIP_Y, self.pub_al)):
            x, z = K.fk(pos[f"hip_pitch_{side}"], pos[f"knee_pitch_{side}"])
            pub.publish(point(m.header.stamp, TORSO, x, y, z))
        if self.watch:
            deadline, q_ik, best = self.watch
            sample = [pos.get(j, float("nan")) for j in STRIKE_JOINTS]
            if best is None or sample[0] < best[0]:
                self.watch[2] = best = sample
            if time.monotonic() > deadline:
                self._report(q_ik, best, m.header.stamp)
                self.watch = None

    def _report(self, q_ik, q_meas, stamp):
        js = JointState()
        js.header.stamp = stamp
        js.name, js.position = list(STRIKE_JOINTS), [float(v) for v in q_meas]
        self.pub_ach.publish(js)
        err = [math.degrees(a - b) for a, b in zip(q_meas, q_ik)]
        self.get_logger().info("strike achieved vs IK (deg): hip %+.1f knee %+.1f ankle %+.1f" % tuple(err))
        if self.log:
            self.log.writerow([f"{time.time():.3f}", "achieved"] + [""] * 10 + [f"{v:.4f}" for v in q_meas])
            self.log_f.flush()


def main():
    rclpy.init()
    node = LegIK()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
