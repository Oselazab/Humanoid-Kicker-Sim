"""Build urdf/humanoid_kicker_gazebo.urdf from the CAD URDF by adding the
ros2_control block, Gazebo plugins, IMU and contact friction.

The CAD URDF (urdf/humanoid_kicker.urdf) stays exactly as the mechanical team
exported it (only the mesh paths were fixed), so re-run this after they send
a new one:  python3 tools/dev/gen_gazebo_urdf.py
"""
import csv, pathlib, re

PKG = pathlib.Path(__file__).resolve().parents[2] / "src" / "humanoid_kicker"
src = (PKG / "urdf" / "humanoid_kicker.urdf").read_text()
ROOT = pathlib.Path(__file__).resolve().parents[2]

# parts that are not in the CAD yet (battery pack), shared with the MuJoCo model
pay = []
with open(ROOT / "mujoco" / "model" / "payloads.csv") as f:
    for p in csv.DictReader(f):
        v = {k: float(p[k]) for k in ("mass_kg", "x_m", "y_m", "z_m", "size_x_m", "size_y_m", "size_z_m")}
        m, sx, sy, sz = v["mass_kg"], v["size_x_m"], v["size_y_m"], v["size_z_m"]
        box = f'<box size="{sx} {sy} {sz}"/>'
        pay += [f'  <link name="{p["name"]}">',
                f'    <inertial><mass value="{m}"/><inertia ixx="{m*(sy*sy+sz*sz)/12:.3e}" ixy="0" ixz="0" '
                f'iyy="{m*(sx*sx+sz*sz)/12:.3e}" iyz="0" izz="{m*(sx*sx+sy*sy)/12:.3e}"/></inertial>',
                f'    <visual><geometry>{box}</geometry></visual>',
                '  </link>',
                f'  <joint name="{p["name"]}_joint" type="fixed"><parent link="{p["parent_link"]}"/>'
                f'<child link="{p["name"]}"/><origin xyz="{v["x_m"]} {v["y_m"]} {v["z_m"]}"/></joint>']

joints = re.findall(r'<joint name="(\w+)" type="revolute">', src)

ctrl = ['  <ros2_control name="GazeboSimSystem" type="system">',
        '    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>']
for j in joints:
    ctrl += [f'    <joint name="{j}">',
             '      <command_interface name="position"/>',
             '      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>',
             '      <state_interface name="velocity"/>',
             '    </joint>']
ctrl.append('  </ros2_control>')

gz = ['  <gazebo>',
      '    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">',
      '      <parameters>CONTROLLER_CONFIG_PATH</parameters>',
      '    </plugin>',
      '  </gazebo>']
for foot in ("foot_l", "foot_r"):
    gz += [f'  <gazebo reference="{foot}"><mu1>0.8</mu1><mu2>0.8</mu2><kp>1e6</kp><kd>100</kd></gazebo>']
gz += ['  <gazebo reference="torso">',
       '    <sensor name="imu" type="imu">',
       '      <pose>0.01926 0 0.026 0 0 0</pose>',
       '      <always_on>1</always_on><update_rate>200</update_rate><topic>imu</topic>',
       '    </sensor>',
       '  </gazebo>']

extra = "\n".join(["  <!-- ===== Added for Gazebo Harmonic + ros2_control (tools/dev/gen_gazebo_urdf.py) ===== -->"]
                  + pay + ctrl + gz)
out = src.replace("</robot>", extra + "\n</robot>")
(PKG / "urdf" / "humanoid_kicker_gazebo.urdf").write_text(out)
print("wrote", PKG / "urdf" / "humanoid_kicker_gazebo.urdf", len(joints), "joints")
