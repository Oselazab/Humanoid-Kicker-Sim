"""Motion control (actuators): runs the behaviour's moves on the robot over Wi-Fi.

The ESP32 stores every move as keyframes (firmware moves.h) and plays it at 100 Hz with
the servo speed limit, so Wi-Fi delay never touches the motion. This node sends one
command at a time ("<seq> <CMD> <arg>"), and for KICK adds the strike angles from the leg
IK node, which the firmware maps to PWM through its servo calibration.

Subscribes /robot_command (std_msgs/String "<seq> <CMD> <arg>"), /leg_ik/joint_angles
Publishes  /move_status  (std_msgs/String "<seq> ACK|DONE|ERR <why>")
           /joint_states (sensor_msgs/JointState, measured by the servo wipers, 20 Hz)
           /robot_status (std_msgs/String, JSON: battery volts, tilt, limp, low battery)
"""
import json
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .moves_table import JOINTS
from .paths import use_repo

use_repo()
from field_vision.link import EspLink      # noqa: E402

IK_MAX_AGE = 2.0    # s: strike angles older than this are not used


def kick_extra(ik_msg, ik_time):
    """mrad strike angles for "KICK 0 <hip> <knee> <ankle>", or () to play the tuned kick."""
    if ik_msg is None or time.monotonic() - ik_time > IK_MAX_AGE:
        return ()
    q = dict(zip(ik_msg.name, ik_msg.position))
    try:
        return tuple(int(round(q[j] * 1000)) for j in ("hip_pitch_r", "knee_pitch_r", "ankle_pitch_r"))
    except KeyError:
        return ()


class MotionControl(Node):
    def __init__(self):
        super().__init__("motion_control")
        self.declare_parameter("robot_ip", "192.168.4.1")
        self.declare_parameter("port", 4210)
        self.declare_parameter("use_ik_strike", True)
        self.link = EspLink(self.get_parameter("robot_ip").value, self.get_parameter("port").value)
        self.pub_status = self.create_publisher(String, "/move_status", 10)
        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_robot = self.create_publisher(String, "/robot_status", 10)
        self.create_subscription(String, "/robot_command", self._on_cmd, 10)
        self.create_subscription(JointState, "/leg_ik/joint_angles", self._on_ik, 10)
        self.ik, self.ik_t = None, 0.0
        self.q = queue.Queue()
        self.last_tel = None
        threading.Thread(target=self._worker, daemon=True).start()
        self.create_timer(1.0, lambda: self.pub_robot.publish(String(data=json.dumps(self.link.status))))
        self.get_logger().info(f"robot at {self.link.addr[0]}:{self.link.addr[1]}")

    def _on_ik(self, m):
        self.ik, self.ik_t = m, time.monotonic()

    def _on_cmd(self, m):
        parts = m.data.split()
        if len(parts) < 2:
            return
        self.q.put((parts[0], parts[1], int(parts[2]) if len(parts) > 2 else 0))

    def _telemetry(self):
        if self.link.joints and self.link.joints is not self.last_tel:
            self.last_tel = self.link.joints
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name, js.position = list(JOINTS), [float(v) for v in self.link.joints[:len(JOINTS)]]
            self.pub_js.publish(js)

    def _worker(self):
        while rclpy.ok():
            try:
                seq, cmd, arg = self.q.get(timeout=0.02)
            except queue.Empty:
                self.link._recv()             # keep reading telemetry between moves
                self._telemetry()
                continue
            extra = kick_extra(self.ik, self.ik_t) if cmd == "KICK" and self.get_parameter("use_ik_strike").value else ()
            self.pub_status.publish(String(data=f"{seq} ACK"))
            try:
                self.link.send(cmd, arg, while_waiting=self._telemetry, extra=extra)
                self.pub_status.publish(String(data=f"{seq} DONE"))
            except Exception as e:            # ERR from the robot, or no answer
                self.get_logger().error(f"{cmd} {arg}: {e}")
                self.pub_status.publish(String(data=f"{seq} ERR {e}"))


def main():
    rclpy.init()
    node = MotionControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
