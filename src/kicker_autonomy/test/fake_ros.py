"""A tiny in-process stand-in for rclpy and the message packages, so the nodes can be
run and tested on a machine without ROS 2. Publishing calls the subscribers directly
(one global lock serialises all callbacks); timers run from spin_some()."""
import sys
import threading
import time
import types

LOCK = threading.RLock()
BUS = {}          # topic -> [callbacks]
NODES = []


class Msg:
    _fields = {}

    def __init__(self, **kw):
        for k, v in self._fields.items():
            setattr(self, k, v() if callable(v) else v)
        for k, v in kw.items():
            setattr(self, k, v)

    def __repr__(self):
        return f"{type(self).__name__}({self.__dict__})"


def msg(_cls, **fields):
    return type(_cls, (Msg,), {"_fields": fields})


Time = msg("Time", sec=0, nanosec=0)
Header = msg("Header", stamp=Time, frame_id="")
Point = msg("Point", x=0.0, y=0.0, z=0.0)
Vector3 = msg("Vector3", x=0.0, y=0.0, z=0.0)
Quaternion = msg("Quaternion", x=0.0, y=0.0, z=0.0, w=1.0)
Pose = msg("Pose", position=Point, orientation=Quaternion)
PointStamped = msg("PointStamped", header=Header, point=Point)
PoseStamped = msg("PoseStamped", header=Header, pose=Pose)
PoseArray = msg("PoseArray", header=Header, poses=list)
Transform = msg("Transform", translation=Vector3, rotation=Quaternion)
TransformStamped = msg("TransformStamped", header=Header, child_frame_id="", transform=Transform)
String = msg("String", data="")
Float32 = msg("Float32", data=0.0)
Bool = msg("Bool", data=False)
ColorRGBA = msg("ColorRGBA", r=0.0, g=0.0, b=0.0, a=0.0)
JointState = msg("JointState", header=Header, name=list, position=list, velocity=list, effort=list)
Image = msg("Image", header=Header, height=0, width=0, encoding="", is_bigendian=0, step=0, data=b"")
CameraInfo = msg("CameraInfo", header=Header, height=0, width=0, distortion_model="", d=list, k=list, r=list, p=list)
Marker = msg("Marker", header=Header, ns="", id=0, type=0, action=0, pose=Pose, scale=Vector3, color=ColorRGBA, text="")
for i, n in enumerate(["ARROW", "CUBE", "SPHERE", "CYLINDER"]):
    setattr(Marker, n, i)
Marker.TEXT_VIEW_FACING, Marker.ADD, Marker.DELETEALL = 9, 0, 3
MarkerArray = msg("MarkerArray", markers=list)


class Param:
    def __init__(self, v):
        self.value = v


class Logger:
    def __init__(self, name):
        self.name = name

    def _p(self, lvl, s, **kw):
        print(f"[{lvl}] [{self.name}] {s}", flush=True)

    def info(self, s, **kw): self._p("INFO", s)
    def warn(self, s, **kw): self._p("WARN", s)
    def error(self, s, **kw): self._p("ERROR", s)
    warning = warn


class Clock:
    def now(self):
        t = time.time()
        return types.SimpleNamespace(to_msg=lambda: Time(sec=int(t), nanosec=int((t % 1) * 1e9)))


class Pub:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, m):
        with LOCK:
            for cb in list(BUS.get(self.topic, [])):
                cb(m)


class Node:
    OVERRIDES = {}

    def __init__(self, name):
        self.name, self._params, self._timers = name, {}, []
        NODES.append(self)

    def declare_parameter(self, n, v=None):
        v = self.OVERRIDES.get(self.name, {}).get(n, v)
        self._params[n] = Param(v)
        return self._params[n]

    def get_parameter(self, n):
        return self._params[n]

    def create_publisher(self, t, topic, qos):
        return Pub(topic)

    def create_subscription(self, t, topic, cb, qos):
        BUS.setdefault(topic, []).append(cb)

    def create_timer(self, period, cb):
        self._timers.append([period, time.monotonic() + period, cb])

    def get_logger(self):
        return Logger(self.name)

    def get_clock(self):
        return Clock()

    def destroy_node(self):
        pass


def spin_some():
    now = time.monotonic()
    for n in list(NODES):
        for t in n._timers:
            if now >= t[1]:
                t[1] = now + t[0]
                with LOCK:
                    t[2]()


class Broadcaster:
    def __init__(self, node):
        self.pub = Pub("/tf")

    def sendTransform(self, t):
        self.pub.publish(t)


def install():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m
    rclpy = mod("rclpy", init=lambda *a, **k: None, ok=lambda: True, spin=lambda n: None,
                try_shutdown=lambda: None, shutdown=lambda: None)
    rclpy.node = mod("rclpy.node", Node=Node)
    rclpy.qos = mod("rclpy.qos", qos_profile_sensor_data=10)
    mod("geometry_msgs"); mod("geometry_msgs.msg", Point=Point, PointStamped=PointStamped, Pose=Pose,
                              PoseStamped=PoseStamped, PoseArray=PoseArray, Quaternion=Quaternion,
                              TransformStamped=TransformStamped)
    mod("std_msgs"); mod("std_msgs.msg", String=String, Float32=Float32, Bool=Bool, ColorRGBA=ColorRGBA)
    mod("sensor_msgs"); mod("sensor_msgs.msg", JointState=JointState, Image=Image, CameraInfo=CameraInfo)
    mod("visualization_msgs"); mod("visualization_msgs.msg", Marker=Marker, MarkerArray=MarkerArray)
    mod("tf2_ros", TransformBroadcaster=Broadcaster, StaticTransformBroadcaster=Broadcaster)
