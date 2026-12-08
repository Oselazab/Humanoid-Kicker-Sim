"""Perception: field camera -> ball, goal and robot positions.

Sources (parameter `source`):
  camera  read a USB camera directly (the overhead webcam)               [match / hardware]
  topic   read sensor_msgs/Image from `image_topic` (+ CameraInfo)       [MuJoCo simulation]
  udp     listen to field_vision.state_server, the shared field camera   [multi-team matches]

Publishes
  /ball_position   geometry_msgs/PointStamped  field frame, ball centre
  /goal_position   geometry_msgs/PointStamped  field frame, centre of the goal we attack
  /robot_pose      geometry_msgs/PoseStamped   field frame, our torso (from the chest marker)
  /opponents       geometry_msgs/PoseArray     field frame, every other robot marker
  /goal_scored     std_msgs/String             "right" / "left" when the referee sees a goal
  /vision/latency_ms std_msgs/Float32          frame capture -> positions published
  TF field -> torso (robot pose), field -> camera (after calibration)
"""
import json
import math
import socket
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseArray, PoseStamped, Quaternion
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import leg_kinematics as K
from .paths import use_repo
from .ros_util import FIELD, TORSO, point, pose2d, transform, yaw_quat

use_repo()
from field_vision import config as C               # noqa: E402
from field_vision.geometry import Camera            # noqa: E402
from field_vision.referee import Referee            # noqa: E402
from field_vision.tracker import Tracker            # noqa: E402

READY_TORSO_Z = K.hip_height(K.READY_Q)             # torso origin height in the READY crouch


def rot_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return Quaternion(x=x, y=y, z=z, w=w)


class Perception(Node):
    def __init__(self):
        super().__init__("perception")
        p = self.declare_parameter
        self.source = p("source", "camera").value
        p("camera_index", 0); p("dual_left", False); p("width", 1920); p("height", 1080)
        p("hfov", C.CAMERA_HFOV); p("calib", ""); p("image_topic", "/camera/image_raw")
        p("udp_port", 4211); p("robot_marker_id", C.ROBOT_MARKER_ID); p("show", False)
        C.ROBOT_MARKER_ID = self.get_parameter("robot_marker_id").value

        self.pub_ball = self.create_publisher(PointStamped, "/ball_position", 10)
        self.pub_goal = self.create_publisher(PointStamped, "/goal_position", 10)
        self.pub_robot = self.create_publisher(PoseStamped, "/robot_pose", 10)
        self.pub_opp = self.create_publisher(PoseArray, "/opponents", 10)
        self.pub_scored = self.create_publisher(String, "/goal_scored", 10)
        self.pub_lat = self.create_publisher(Float32, "/vision/latency_ms", 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.ref = Referee()
        self.trk = None
        self.calibrated = False
        self.info = None

        if self.source == "camera":
            threading.Thread(target=self._camera_loop, daemon=True).start()
        elif self.source == "topic":
            self.create_subscription(CameraInfo, "/camera/camera_info", self._on_info, 10)
            self.create_subscription(Image, self.get_parameter("image_topic").value, self._on_image, qos_profile_sensor_data)
        elif self.source == "udp":
            threading.Thread(target=self._udp_loop, daemon=True).start()
        else:
            raise ValueError(f"unknown source {self.source}")
        self.get_logger().info(f"perception from {self.source}, attacking the {C.ATTACK} goal")

    # ---------------- sources ----------------
    def _camera(self, w, h):
        calib = self.get_parameter("calib").value
        if calib:
            return Camera.load(calib)
        if self.info is not None:
            return Camera(np.array(self.info.k).reshape(3, 3), np.array(self.info.d) if len(self.info.d) else None)
        return Camera.from_fov(w, h, self.get_parameter("hfov").value)

    def _camera_loop(self):
        from field_vision.main import open_camera
        g = self.get_parameter
        grab = open_camera(g("camera_index").value, g("dual_left").value, g("width").value, g("height").value)
        while rclpy.ok():
            t0 = time.monotonic()
            frame = grab()
            self._process(frame, t0, self.get_clock().now().to_msg())

    def _on_info(self, msg):
        self.info = msg

    def _on_image(self, msg):
        t0 = time.monotonic()
        if msg.encoding not in ("bgr8", "rgb8"):
            self.get_logger().warn(f"unsupported encoding {msg.encoding}", throttle_duration_sec=5.0)
            return
        frame = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        if msg.encoding == "rgb8":
            frame = frame[:, :, ::-1]
        self._process(np.ascontiguousarray(frame), t0, msg.header.stamp)

    def _udp_loop(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", self.get_parameter("udp_port").value))
        while rclpy.ok():
            data, _ = s.recvfrom(4096)
            t0 = time.monotonic()
            st = json.loads(data)
            robots = {int(k): tuple(v) for k, v in st.get("robots", {}).items()}
            ball = tuple(st["ball"]) if st.get("ball") else None
            self._publish(self.get_clock().now().to_msg(), robots, ball, st.get("goal"), t0)

    # ---------------- vision ----------------
    def _process(self, frame, t0, stamp):
        if self.trk is None:
            h, w = frame.shape[:2]
            self.trk = Tracker(self._camera(w, h))
        if not self.calibrated:
            err = self.trk.calibrate(frame)
            if err is None or err > 3.0:
                self.get_logger().info("waiting for >= 2 corner markers ...", throttle_duration_sec=2.0)
                return
            self.calibrated = True
            cam = self.trk.cam
            pos = cam.position()
            self.static_tf.sendTransform(transform(stamp, FIELD, "camera", *pos, rot_to_quat(cam.R.T)))
            self.get_logger().info(f"field calibrated, reprojection {err:.2f} px, camera at {np.round(pos, 2)} m")
        self.trk.update(frame)
        goal = self.ref.update(self.trk.ball)
        self._publish(stamp, self.trk.robots, self.trk.ball, goal, t0)
        if self.get_parameter("show").value:
            import cv2
            cv2.imshow("field", cv2.resize(self.trk.draw(frame), None, fx=0.5, fy=0.5)); cv2.waitKey(1)

    def _publish(self, stamp, robots, ball, goal, t0):
        gx, gy = C.goal_point()
        self.pub_goal.publish(point(stamp, FIELD, gx, gy, 0.0))
        if ball is not None:
            self.pub_ball.publish(point(stamp, FIELD, ball[0], ball[1], C.BALL_RADIUS))
        us = robots.get(C.ROBOT_MARKER_ID)
        if us is not None:
            x, y, yaw = us
            self.pub_robot.publish(pose2d(stamp, FIELD, x, y, yaw, READY_TORSO_Z))
            self.tf.sendTransform(transform(stamp, FIELD, TORSO, x, y, READY_TORSO_Z, yaw_quat(yaw)))
        opp = PoseArray()
        opp.header.stamp, opp.header.frame_id = stamp, FIELD
        opp.poses = [pose2d(stamp, FIELD, *p).pose for i, p in robots.items() if i != C.ROBOT_MARKER_ID]
        self.pub_opp.publish(opp)
        if goal:
            self.pub_scored.publish(String(data=goal))
            self.get_logger().info(f"GOAL {goal}  score {self.ref.score}")
        self.pub_lat.publish(Float32(data=float((time.monotonic() - t0) * 1000.0)))


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
