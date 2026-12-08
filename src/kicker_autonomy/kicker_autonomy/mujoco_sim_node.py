"""MuJoCo stand-in for the robot AND the field camera, so the full ROS 2 stack runs with
no hardware: the same topics as motion_control (robot side) plus a rendered overhead
camera image for the perception node (source:=topic). Physics, moves and camera are the
ones used to tune and test the robot (mujoco/model/vision_scene.xml, mujoco/tools/moves.py).

Subscribes /robot_command, /leg_ik/joint_angles, /ball_position (to score vision accuracy)
Publishes  /move_status, /joint_states (simulated servo angles), /camera/image_raw (bgr8),
           /camera/camera_info, /sim/robot_pose_true, /sim/ball_true, /sim/ball_error_mm,
           /clock is NOT published: the sim runs in (scaled) wall time.
Parameters speed (1.0 = real time), camera_fps, width, height, seed, robot_x/y/yaw,
           ball_x/y (negative = random), respawn_ball (new ball a few s after a goal),
           reset_on_fall.
"""
import math
import os
import queue
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float32, String

from .motion_control_node import kick_extra
from .paths import use_repo
from .ros_util import FIELD, point, pose2d

ROOT = use_repo()
import mujoco                                      # noqa: E402
import moves                                       # noqa: E402  (mujoco/tools/moves.py)
from kick import JOINTS                            # noqa: E402
from field_vision import config as C               # noqa: E402
from field_vision.referee import goal_side         # noqa: E402

XML = os.path.join(ROOT, "mujoco", "model", "vision_scene.xml")


def patch_strike(keys, q):
    """Kick keyframes with the right-leg strike pose replaced (same rule as the firmware)."""
    hmin = min(k[1]["hip_pitch_r"] for k in keys)
    out = []
    for t, p in keys:
        p = dict(p)
        if abs(p["hip_pitch_r"] - hmin) < 1e-9:
            p["hip_pitch_r"], p["knee_pitch_r"], p["ankle_pitch_r"] = q
        out.append((t, p))
    return out


class MujocoSim(Node):
    def __init__(self):
        super().__init__("mujoco_sim")
        p = self.declare_parameter
        p("speed", 1.0); p("camera_fps", 15.0); p("width", 1280); p("height", 720); p("seed", 0)
        p("robot_x", 0.6); p("robot_y", 0.57); p("robot_yaw", 0.0); p("ball_x", -1.0); p("ball_y", -1.0)
        p("respawn_ball", False); p("reset_on_fall", True)
        self.pub_status = self.create_publisher(String, "/move_status", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_img = self.create_publisher(Image, "/camera/image_raw", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self.pub_rt = self.create_publisher(PoseStamped, "/sim/robot_pose_true", 10)
        self.pub_bt = self.create_publisher(PointStamped, "/sim/ball_true", 10)
        self.pub_err = self.create_publisher(Float32, "/sim/ball_error_mm", 10)
        self.create_subscription(String, "/robot_command", self._on_cmd, 10)
        self.create_subscription(JointState, "/leg_ik/joint_angles", self._on_ik, 10)
        self.create_subscription(PointStamped, "/ball_position", self._on_ball_seen, 10)
        self.ik, self.ik_t = None, 0.0
        self.q = queue.Queue()
        self.rng = np.random.default_rng(self.get_parameter("seed").value)
        self.ball_true = None
        self.errs = []
        threading.Thread(target=self._worker, daemon=True).start()
        self.create_timer(10.0, self._report)

    def _on_ik(self, m):
        self.ik, self.ik_t = m, time.monotonic()

    def _on_cmd(self, m):
        parts = m.data.split()
        if len(parts) >= 2:
            self.q.put((parts[0], parts[1], int(parts[2]) if len(parts) > 2 else 0))

    def _on_ball_seen(self, m):
        if self.ball_true is not None:
            self.errs.append(1000 * math.hypot(m.point.x - self.ball_true[0], m.point.y - self.ball_true[1]))
            self.pub_err.publish(Float32(data=float(self.errs[-1])))

    def _report(self):
        if self.errs:
            e = np.array(self.errs[-300:])
            self.get_logger().info(f"vision ball error vs truth: mean {e.mean():.1f} mm, 95% {np.percentile(e, 95):.1f} mm ({len(e)} frames)")

    # ---------------- simulation thread ----------------
    def _setup(self):
        g = lambda n: self.get_parameter(n).value
        self.r = moves.SimRobot(model_path=XML)
        self.W, self.H = g("width"), g("height")
        self.ren = mujoco.Renderer(self.r.m, self.H, self.W)
        fovy = self.r.m.cam_fovy[self.r.m.camera("overhead").id]
        f = (self.H / 2) / math.tan(math.radians(fovy) / 2)
        self.info = CameraInfo(width=self.W, height=self.H, distortion_model="plumb_bob",
                               d=[0.0] * 5, k=[f, 0.0, self.W / 2, 0.0, f, self.H / 2, 0.0, 0.0, 1.0])
        self.info.header.frame_id = "camera"
        self.cam_every = max(1, round(30.0 / g("camera_fps")))
        self.r.fps, self.r.on_frame = 30, self._on_frame
        self.frame_n = 0
        self._place(g("robot_x"), g("robot_y"), g("robot_yaw"), (g("ball_x"), g("ball_y")))
        self.goal_t = None

    def _place(self, x, y, yaw, ball, ready=False):
        """Robot at (x, y, yaw) in the zero pose, as the real robot is at power-up (the
        behaviour's first command is READY); ready=True crouches it into READY (after a fall)."""
        r = self.r
        mujoco.mj_resetData(r.m, r.d)
        r.cmd = np.array([moves.pose()[j] for j in JOINTS])
        r.place_ball((9, 9)); r.place_robot(x, y, yaw)
        r._next, self.wall0, self.sim0 = r.d.time, time.monotonic(), r.d.time
        self._hold(0.3)
        if ready:
            r.run_keys(moves.m_ready())
        self._new_ball(ball)

    def _new_ball(self, ball=(-1, -1)):
        x, y, _ = self.r.pose2d()
        while ball[0] < 0 or ball[1] < 0 or math.hypot(ball[0] - x, ball[1] - y) < 0.3:
            ball = (self.rng.uniform(0.8, 1.9), self.rng.uniform(0.2, C.MAT_WIDTH - 0.2))
        self.r.place_ball(ball)

    def _on_frame(self, m, d):
        # pace the simulation to (scaled) wall time
        lag = (d.time - self.sim0) / self.get_parameter("speed").value - (time.monotonic() - self.wall0)
        if lag > 0:
            time.sleep(lag)
        stamp = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = stamp
        js.name = list(JOINTS)
        js.position = [float(d.qpos[m.jnt_qposadr[m.joint(j).id]]) for j in JOINTS]
        self.pub_js.publish(js)
        bx, by = d.xpos[m.body("ball").id][:2]
        self.ball_true = (float(bx), float(by))
        x, y, yaw = self.r.pose2d()
        self.pub_rt.publish(pose2d(stamp, FIELD, x, y, yaw))
        self.pub_bt.publish(point(stamp, FIELD, bx, by, C.BALL_RADIUS))
        side = goal_side(self.ball_true)
        if side and self.goal_t is None:
            self.goal_t = d.time
            self.get_logger().info(f"ball in the {side} goal (ground truth)")
        self.frame_n += 1
        if self.frame_n % self.cam_every == 0:
            self.ren.update_scene(d, camera="overhead")
            rgb = self.ren.render()
            img = Image(height=self.H, width=self.W, encoding="rgb8", step=self.W * 3, data=rgb.tobytes())
            img.header.stamp, img.header.frame_id = stamp, "camera"
            self.info.header.stamp = stamp
            self.pub_info.publish(self.info)
            self.pub_img.publish(img)

    def _hold(self, seconds):
        q = {j: float(v) for j, v in zip(JOINTS, self.r.cmd)}
        self.r.run_keys([(0.0, q), (seconds, q)])

    def _worker(self):
        self._setup()
        self.get_logger().info("MuJoCo field running")
        while rclpy.ok():
            try:
                seq, cmd, arg = self.q.get_nowait()
            except queue.Empty:
                self._hold(0.1)
                if self.goal_t is not None and self.get_parameter("respawn_ball").value and self.r.d.time - self.goal_t > 4.0:
                    self._new_ball(); self.goal_t = None
                continue
            self.pub_status.publish(String(data=f"{seq} ACK"))
            if cmd == "WAIT":
                self._hold(0.3)
            elif cmd in ("STOP", "LIMP"):
                pass
            else:
                try:
                    keys = moves.keys_for(cmd, arg)
                except ValueError:
                    self.pub_status.publish(String(data=f"{seq} ERR unknown {cmd} {arg}")); continue
                extra = kick_extra(self.ik, self.ik_t) if cmd == "KICK" else ()
                if extra:
                    keys = patch_strike(keys, [v / 1000.0 for v in extra])
                self.r.run_keys(keys)
            if self.r.fallen():
                self.get_logger().warn(f"robot fell during {cmd} {arg}")
                self.pub_status.publish(String(data=f"{seq} ERR fell"))
                if self.get_parameter("reset_on_fall").value:
                    x, y, yaw = self.r.pose2d()
                    bx, by = self.ball_true
                    self._place(x, y, yaw, (bx, by), ready=True)
                continue
            self.pub_status.publish(String(data=f"{seq} DONE"))


def main():
    rclpy.init()
    node = MujocoSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
