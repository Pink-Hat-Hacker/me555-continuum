"""Per-tendon pull ('tendon_pull' command) in TDCRJointController."""
import mujoco
import numpy as np

from opencr_mujoco.controllers.tdcr_joint_controller import TDCRJointController
from opencr_mujoco.generators.unified_tdcr_generator import create_tdcr_from_config


def make_controller(tmp_path, max_pull=0.01):
    cfg = {
        "num_segments": 1, "links_per_segment": {"1": 5}, "segment_lengths": {"1": 0.1},
        "radius": 0.006, "joints_per_link": 2, "joint_config_mode": "direct",
        "stiffness": 100.0, "damping": 1.0, "actuation_mode": "parallel_tendons",
        "actuation_details": {"segments": [{"number_of_tendons": 3, "distance_to_backbone": 0.004}]},
        "actuator_properties": {"tendon_ctrlrange": "-0.05 0.05",
                                "tendon_actuator_type": "position", "tendon_kp": 10000},
    }
    path = tmp_path / "tdcr.xml"
    create_tdcr_from_config(cfg, str(path))
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    c = TDCRJointController(model, data=data, clark_speed_scale=0.02, fps=50,
                            max_tendon_pull=max_pull)
    return c, data


def test_pull_all_in_then_cap_then_home(tmp_path):
    c, data = make_controller(tmp_path)
    ids = c.tendon_actuator_ids
    base = c.compute_target_qpos({"x": 0, "y": 0}, data)[ids]
    q = c.compute_target_qpos({"x": 0, "y": 0, "tendon_pull": [1, 1, 1]}, data)[ids]
    assert np.allclose(base - q, 0.02 / 50)          # every cable in by one speed step
    for _ in range(100):
        q = c.compute_target_qpos({"x": 0, "y": 0, "tendon_pull": [1, 1, 1]}, data)[ids]
    assert np.allclose(base - q, 0.01)               # capped at max_tendon_pull
    for _ in range(100):
        q = c.compute_target_qpos({"x": 0, "y": 0, "reset_home": True}, data)[ids]
    assert np.allclose(q, base)                       # home releases the pull


def test_single_tendon_and_let_out_stops_at_zero(tmp_path):
    c, data = make_controller(tmp_path)
    ids = c.tendon_actuator_ids
    base = c.compute_target_qpos({"x": 0, "y": 0}, data)[ids]
    for _ in range(5):
        q = c.compute_target_qpos({"x": 0, "y": 0, "tendon_pull": [0, 1, 0]}, data)[ids]
    assert np.allclose(base - q, [0, 5 * 0.02 / 50, 0])
    for _ in range(20):
        q = c.compute_target_qpos({"x": 0, "y": 0, "tendon_pull": [0, -1, 0]}, data)[ids]
    assert np.allclose(q, base)                       # never pays out past the bend target
