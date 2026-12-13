"""Build the SpiRob V20 model for openCR-MuJoCo teleop.

1. writes configs/generation/spirob_v20.json  (1 segment, 13 links, 3 tendons)
2. runs generate.py on it                       -> assets/spirob_v20_world_scene.xml
3. copies that scene to assets/spirob_v20_tapered.xml with each joint's stiffness set from
   the measured tension-per-10-deg (the generator only allows one stiffness per segment
   when every link carries tendon sites, and the real arm is ~3x stiffer at the base).
Run from the opencr-mujoco folder:  python make_spirob_model.py
"""
import json, math, re, subprocess, sys
from pathlib import Path

E, D = 26e6, 0.0166                  # Pa (assumed, TPU 95A); tendon moment arm (199.5 mm / 12)
LENGTH = 0.303                        # m, first joint (z 23.4) to tip (z 326.4)
# tension (N) needed per 10 deg at each joint, base -> tip (CR_V20_all_joints_extrapolation.md).
# The base joint was not measured; it copies its neighbour.
T10 = [3.27, 3.27, 2.07, 1.90, 1.35, 1.00, 1.12, 1.10, 1.08, 1.05, 1.04, 1.04, 1.00]
DAMPING_RATIO = 0.4                   # s, damping = ratio * K, as in the V19 model
K = [t * D / math.radians(10) for t in T10]      # N*m/rad, so that tension * D = K * angle
n = len(K)
K_mean = sum(K) / n
r_eff = (4 * K_mean * (LENGTH / n) / (math.pi * E)) ** 0.25   # radius giving K_mean via n E I / L

cfg = {
  "description": "ME555 SpiRob V20 arm: 1 segment, 13 links, 3 tendons. Built by make_spirob_model.py.",
  "num_segments": 1, "links_per_segment": {"1": n}, "segment_lengths": {"1": LENGTH},
  "radius": 0.008, "joints_per_link": 2, "joint_config_mode": "material",
  "material_properties": {"youngs_modulus": E, "poisson_ratio": 0.3, "outer_radius": round(r_eff, 6),
                          "inner_radius": 0, "density": 1210, "damping": round(DAMPING_RATIO * K_mean, 5)},
  "joint_limited": True, "joint_range": "-0.82 0.82", "vert_joint_range": "-0.82 0.82",
  "actuation_mode": "parallel_tendons",
  "actuation_details": {"segments": [{"number_of_tendons": 3, "distance_to_backbone": D}]},
  "actuator_properties": {"tendon_actuator_type": "position", "tendon_ctrlrange": "-0.16 0.16",
      "tendon_kp": 3000, "tendon_kp_scaling": "none", "tendon_pretension": 1.0,
      "tendon_constraint_factor": 0.0, "tendon_timeconst": "0.0",   # 0 = one tendon site per link (mid-link); >0 adds end sites
      "tendon_forcelimited": "true", "tendon_forcerange": "-25 0"},
  "seg_offsets": [round(math.radians(32), 4)],      # tendon A at 32 deg (TENDON_ANGLES_DEG)
  "gravity": "0 0 -9.81", "plane": True, "plane_style": "checkered", "disable_self_collision": True,
  "mounting": {"default_type": "world", "world_pos": "0 0 0.0234", "world_euler": "0 0 0"},
}
Path("configs/generation/spirob_v20.json").write_text(json.dumps(cfg, indent=1))
subprocess.run([sys.executable, "generate.py", "--config", "spirob_v20", "--world"], check=True)

import mujoco
spec = mujoco.MjSpec.from_file("assets/spirob_v20_world_scene.xml")
count = 0
for j in spec.joints:
    if j.name.startswith("joint_") and j.name[-2:] in ("_x", "_z"):
        k = int(j.name.split("_")[1]) - 1     # joint_1 is the base joint
        j.stiffness[0] = K[k]          # first coefficient = linear spring (N*m/rad)
        j.damping[0] = DAMPING_RATIO * K[k]
        count += 1
assert count == 2 * n, f"expected {2*n} bending joints, found {count}"
spec.compile()
Path("assets/spirob_v20_tapered.xml").write_text(spec.to_xml())
print(f"wrote assets/spirob_v20_tapered.xml ({count} joints, K {K[0]:.3f} -> {K[-1]:.3f} N*m/rad)")
