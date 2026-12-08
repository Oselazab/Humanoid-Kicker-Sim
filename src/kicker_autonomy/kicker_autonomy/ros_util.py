"""Small message helpers shared by the nodes."""
import math

from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped, Quaternion, TransformStamped

FIELD = "field"     # field frame: mat corner, x along the length, y across, z up (metres)
TORSO = "torso"     # robot root link (URDF)


def yaw_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def point(stamp, frame, x, y, z=0.0):
    m = PointStamped()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.point = Point(x=float(x), y=float(y), z=float(z))
    return m


def pose2d(stamp, frame, x, y, yaw, z=0.0):
    m = PoseStamped()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.pose = Pose(position=Point(x=float(x), y=float(y), z=float(z)), orientation=yaw_quat(yaw))
    return m


def transform(stamp, parent, child, x, y, z, q):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
    t.transform.rotation = q
    return t


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9
