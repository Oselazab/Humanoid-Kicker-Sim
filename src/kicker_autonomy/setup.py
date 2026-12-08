import os
from glob import glob

from setuptools import setup

PACKAGE = "kicker_autonomy"
HERE = os.path.dirname(os.path.abspath(__file__))
# Remember where the repository is, so the installed nodes find vision/, mujoco/ and firmware/.
with open(os.path.join(HERE, PACKAGE, "_repo_path.py"), "w") as f:
    f.write("REPO = %r\n" % os.path.abspath(os.path.join(HERE, "..", "..")))

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/launch", glob("launch/*.py")),
        ("share/" + PACKAGE + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MEC356 Humanoid Kicker",
    maintainer_email="maintainer@example.com",
    description="ROS 2 autonomy for the humanoid kicker: perception, behaviour, leg IK, motion control, MuJoCo sim.",
    license="CC BY-NC-SA 4.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "perception = kicker_autonomy.perception_node:main",
            "behavior = kicker_autonomy.behavior_node:main",
            "leg_ik = kicker_autonomy.leg_ik_node:main",
            "motion_control = kicker_autonomy.motion_control_node:main",
            "mujoco_sim = kicker_autonomy.mujoco_sim_node:main",
            "field_viz = kicker_autonomy.field_viz_node:main",
        ],
    },
)
