"""All nodes together against MuJoCo, through a fake in-process ROS (no ROS 2 needed).

  MUJOCO_GL=glfw xvfb-run -a python3 -m pytest test/test_nodes_mujoco.py -s
"""
import os
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]
import fake_ros   # noqa: E402

pytest.importorskip("mujoco")
pytest.importorskip("cv2")


def test_full_stack_scores(seed=int(os.environ.get("SEED", 1)), sim_limit=float(os.environ.get("SIM_LIMIT", 240))):
    fake_ros.install()
    fake_ros.Node.OVERRIDES = {"perception": {"source": "topic"},
                               "mujoco_sim": {"speed": 1000.0, "seed": seed, "camera_fps": 15.0,
                                              "robot_x": float(os.environ.get("RX", 0.6)), "robot_y": float(os.environ.get("RY", 0.57)),
                                              "robot_yaw": float(os.environ.get("RYAW", 0.0))},
                               "leg_ik": {"log_dir": os.environ.get("LOG_DIR", "")}}
    from kicker_autonomy import behavior_node, leg_ik_node, mujoco_sim_node, perception_node, field_viz_node
    seen = {"cmds": [], "goal": None, "states": set(), "ik": [], "lat": []}
    fake_ros.BUS.setdefault("/robot_command", []).append(lambda m: seen["cmds"].append(m.data))
    fake_ros.BUS.setdefault("/goal_scored", []).append(lambda m: seen.__setitem__("goal", seen["goal"] or m.data))
    fake_ros.BUS.setdefault("/behavior/state", []).append(lambda m: seen["states"].add(m.data))
    fake_ros.BUS.setdefault("/leg_ik/joint_angles", []).append(lambda m: seen["ik"].append(m.position))
    fake_ros.BUS.setdefault("/vision/latency_ms", []).append(lambda m: seen["lat"].append(m.data))
    nodes = [perception_node.Perception(), behavior_node.Behavior(), leg_ik_node.LegIK(),
             field_viz_node.FieldViz(), mujoco_sim_node.MujocoSim()]
    sim = nodes[-1]
    t_end = time.monotonic() + 1800
    while time.monotonic() < t_end:
        fake_ros.spin_some()
        time.sleep(0.005)
        r = getattr(sim, "r", None)
        if seen["goal"] or (r is not None and r.d.time > sim_limit):
            break
    print("commands:", " | ".join(c.split(" ", 1)[1] for c in seen["cmds"]))
    print("states:", seen["states"], "goal:", seen["goal"], "IK solutions:", seen["ik"])
    if sim.errs:
        import numpy as np
        print(f"vision ball error mean {np.mean(sim.errs):.1f} mm over {len(sim.errs)} frames; "
              f"latency median {np.median(seen['lat']):.1f} ms")
    assert seen["goal"] == "right"
    if any(c.endswith("KICK 0") for c in seen["cmds"]):      # (it sometimes walks the ball in)
        assert seen["ik"], "leg IK was never asked for the strike"


if __name__ == "__main__":
    test_full_stack_scores()
