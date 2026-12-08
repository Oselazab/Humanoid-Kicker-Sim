"""RViz markers for the field: mat, walls, goal mouths, ball, opponents and the behaviour
state above the robot. Everything else in RViz is the robot model (robot_state_publisher)
and the TF tree."""
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseArray
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from .paths import use_repo
from .ros_util import FIELD, TORSO

use_repo()
from field_vision import config as C     # noqa: E402


def marker(ns, mid, mtype, frame=FIELD):
    m = Marker()
    m.header.frame_id, m.ns, m.id, m.type, m.action = frame, ns, mid, mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class FieldViz(Node):
    def __init__(self):
        super().__init__("field_viz")
        self.pub = self.create_publisher(MarkerArray, "/field_markers", 10)
        self.ball = None
        self.opp = []
        self.state = ""
        self.create_subscription(PointStamped, "/ball_position", lambda m: setattr(self, "ball", m.point), 10)
        self.create_subscription(PoseArray, "/opponents", lambda m: setattr(self, "opp", m.poses), 10)
        self.create_subscription(String, "/behavior/state", lambda m: setattr(self, "state", m.data), 10)
        self.static = self._static()
        self.create_timer(0.1, self._tick)

    def _static(self):
        out = []
        mat = marker("field", 0, Marker.CUBE)
        mat.pose.position.x, mat.pose.position.y, mat.pose.position.z = C.MAT_LENGTH / 2, C.MAT_WIDTH / 2, -0.002
        mat.scale.x, mat.scale.y, mat.scale.z = C.MAT_LENGTH, C.MAT_WIDTH, 0.004
        mat.color = rgba(0.15, 0.55, 0.2)
        out.append(mat)
        walls = [(C.MAT_LENGTH / 2, -0.01, C.MAT_LENGTH, 0.02), (C.MAT_LENGTH / 2, C.MAT_WIDTH + 0.01, C.MAT_LENGTH, 0.02),
                 (-0.01, C.MAT_WIDTH / 2, 0.02, C.MAT_WIDTH), (C.MAT_LENGTH + 0.01, C.MAT_WIDTH / 2, 0.02, C.MAT_WIDTH)]
        for i, (x, y, sx, sy) in enumerate(walls):
            w = marker("walls", i, Marker.CUBE)
            w.pose.position.x, w.pose.position.y, w.pose.position.z = x, y, C.WALL_HEIGHT / 2
            w.scale.x, w.scale.y, w.scale.z = sx, sy, C.WALL_HEIGHT
            w.color = rgba(0.9, 0.9, 0.9, 0.35)
            out.append(w)
        for i, (side, (gx, gy)) in enumerate(C.GOALS.items()):
            g = marker("goals", i, Marker.CUBE)
            g.pose.position.x, g.pose.position.y, g.pose.position.z = gx, gy, C.WALL_HEIGHT / 2
            g.scale.x, g.scale.y, g.scale.z = 0.03, 2 * C.GOAL_HALF_WIDTH, C.WALL_HEIGHT + 0.01
            g.color = rgba(0.1, 0.4, 1.0, 0.8) if side == C.ATTACK else rgba(1.0, 0.3, 0.1, 0.8)
            out.append(g)
        return out

    def _tick(self):
        arr = MarkerArray()
        arr.markers = list(self.static)
        if self.ball is not None:
            b = marker("ball", 0, Marker.SPHERE)
            b.pose.position = Point(x=self.ball.x, y=self.ball.y, z=C.BALL_RADIUS)
            b.scale.x = b.scale.y = b.scale.z = 2 * C.BALL_RADIUS
            b.color = rgba(0.85, 0.95, 0.2)
            arr.markers.append(b)
        clear = marker("opponents", 0, Marker.CYLINDER)
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, p in enumerate(self.opp):
            o = marker("opponents", i + 1, Marker.CYLINDER)
            o.pose.position = Point(x=p.position.x, y=p.position.y, z=0.2)
            o.scale.x, o.scale.y, o.scale.z = 0.15, 0.15, 0.4
            o.color = rgba(1.0, 0.2, 0.2, 0.6)
            arr.markers.append(o)
        t = marker("state", 0, Marker.TEXT_VIEW_FACING, TORSO)
        t.pose.position.z = 0.35
        t.scale.z = 0.06
        t.color = rgba(1, 1, 1)
        t.text = self.state
        arr.markers.append(t)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = FieldViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
