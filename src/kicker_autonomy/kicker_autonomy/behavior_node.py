"""Behaviour (planning): the match state machine.

  READY -> APPROACH -> ALIGN -> KICK -> (goal) CELEBRATE -> DONE
                ^__________________|  (no goal: go to the ball again)

The planner (field_vision.planner, tested closed-loop in MuJoCo) picks one move at a time
from the latest robot pose and ball position. This node sends it to the motion controller,
waits until the move is DONE and a camera frame newer than that has arrived, then plans the
next one, so drift never builds up. Before a KICK it sends the ball position in the robot
frame to the leg IK node and waits for the strike angles.

Subscribes /robot_pose, /ball_position, /goal_scored, /move_status, /leg_ik/joint_angles,
           /behavior/enable (std_msgs/Bool, pause and resume)
Publishes  /robot_command (std_msgs/String "<seq> <CMD> <arg>"), /behavior/state,
           /kick_target (geometry_msgs/PointStamped, torso frame)
"""
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from . import leg_kinematics as K
from .paths import use_repo
from .ros_util import TORSO, point, quat_yaw

use_repo()
from field_vision import config as C        # noqa: E402
from field_vision.planner import Planner     # noqa: E402

MOVE_TIMEOUT = 15.0     # s without DONE -> give up on that move
IK_TIMEOUT = 0.5        # s to wait for the strike angles before kicking with the tuned pose
SETTLE = 0.25           # s after DONE before a frame counts as fresh
BALL_HIDDEN_S = 2.0     # s without a ball fix after a move -> use the last one


class Behavior(Node):
    def __init__(self):
        super().__init__("behavior")
        self.declare_parameter("autostart", True)
        self.declare_parameter("restart_after_goal", False)
        self.pub_cmd = self.create_publisher(String, "/robot_command", 10)
        self.pub_state = self.create_publisher(String, "/behavior/state", 10)
        self.pub_kick = self.create_publisher(PointStamped, "/kick_target", 10)
        self.create_subscription(PoseStamped, "/robot_pose", self._on_robot, 10)
        self.create_subscription(PointStamped, "/ball_position", self._on_ball, 10)
        self.create_subscription(String, "/goal_scored", self._on_goal, 10)
        self.create_subscription(String, "/move_status", self._on_status, 10)
        self.create_subscription(JointState, "/leg_ik/joint_angles", self._on_ik, 10)
        self.create_subscription(Bool, "/behavior/enable", self._on_enable, 10)
        self.planner = Planner()
        self.robot = self.ball = None
        self.robot_t = self.ball_t = 0.0
        self.goal = None
        self.seq = 0
        self.waiting = None            # (seq, cmd, sent_time) while a move runs
        self.done_t = 0.0
        self.kick_pending = None       # time the kick target was sent
        self.enabled = self.get_parameter("autostart").value
        self.started = False
        self.create_timer(0.05, self._tick)
        self.get_logger().info(f"behaviour ready, attacking the {C.ATTACK} goal")

    # ---------------- inputs ----------------
    def _on_robot(self, m):
        self.robot = (m.pose.position.x, m.pose.position.y, quat_yaw(m.pose.orientation))
        self.robot_t = time.monotonic()

    def _on_ball(self, m):
        self.ball = (m.point.x, m.point.y)
        self.ball_t = time.monotonic()

    def _on_goal(self, m):
        self.goal = self.goal or m.data

    def _on_enable(self, m):
        self.enabled = m.data
        self.get_logger().info("enabled" if m.data else "paused")

    def _on_status(self, m):
        parts = m.data.split()
        if not self.waiting or not parts or parts[0] != str(self.waiting[0]):
            return
        if parts[1] == "DONE":
            self.waiting, self.done_t = None, time.monotonic()
        elif parts[1] == "ERR":
            self.get_logger().error(f"move {self.waiting[1]} failed: {' '.join(parts[2:])}")
            self.waiting, self.done_t = None, time.monotonic()

    def _on_ik(self, m):
        if self.kick_pending is not None:
            self.kick_pending = None
            self._send("KICK", 0)

    # ---------------- state machine ----------------
    def _send(self, cmd, arg):
        self.seq += 1
        self.waiting = (self.seq, cmd, time.monotonic())
        self.pub_cmd.publish(String(data=f"{self.seq} {cmd} {int(arg)}"))
        self.get_logger().info(f"[{self.planner.state}] {cmd} {arg}  robot={self._fmt(self.robot)} ball={self._fmt(self.ball)}")

    @staticmethod
    def _fmt(v):
        return "None" if v is None else "(" + ", ".join(f"{x:.2f}" for x in v) + ")"

    def _tick(self):
        now = time.monotonic()
        self.pub_state.publish(String(data=self.planner.state if self.enabled else "PAUSED"))
        if self.kick_pending is not None and now - self.kick_pending > IK_TIMEOUT:
            self.get_logger().warn("no strike angles from the leg IK, kicking with the tuned pose")
            self.kick_pending = None
            self._send("KICK", 0)
        if self.waiting:
            if now - self.waiting[2] > MOVE_TIMEOUT:
                self.get_logger().error(f"no DONE for {self.waiting[1]}, carrying on")
                self.waiting = None
            return
        if not self.enabled or self.kick_pending is not None:
            return
        if not self.started:
            self.started = True
            self._send("READY", 0)
            return
        fresh = self.done_t + SETTLE
        ball = self.ball
        if self.robot_t < fresh:                          # wait for a frame taken after the move
            if now - fresh > 3.0:
                self.get_logger().warn("waiting: robot marker not seen since the last move", throttle_duration_sec=5.0)
            return
        if self.ball_t < fresh:
            if now - fresh < BALL_HIDDEN_S or ball is None:
                return
            # the robot hides the ball (it stands over it): plan with the last place it was seen
            self.get_logger().warn("ball hidden, planning with its last seen position", throttle_duration_sec=5.0)
        cmd = self.planner.next(self.robot, ball, goal=self.goal)
        self.goal = None
        if cmd is None:
            if self.get_parameter("restart_after_goal").value:
                self.planner = Planner()
            else:
                self.enabled = False
                self.get_logger().info("finished")
            return
        if cmd[0] == "WAIT":
            self.done_t = now
            return
        if cmd[0] == "KICK":
            self._request_strike()
            return
        self._send(*cmd)

    def _request_strike(self):
        x, y, yaw = self.robot
        dx, dy = self.ball[0] - x, self.ball[1] - y
        fx = dx * math.cos(yaw) + dy * math.sin(yaw)
        sy = -dx * math.sin(yaw) + dy * math.cos(yaw)
        stamp = self.get_clock().now().to_msg()
        self.pub_kick.publish(point(stamp, TORSO, fx, sy, C.BALL_RADIUS - K.hip_height(K.STANCE_Q)))
        self.kick_pending = time.monotonic()


def main():
    rclpy.init()
    node = Behavior()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
