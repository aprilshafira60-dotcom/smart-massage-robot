"""Read config/ar4_robot_params.yaml (values pushed to the Teensy with UP).

Diadaptasi dari massage_arm/robot_config.py.
"""

import os
from typing import List, Tuple

import yaml

from .ar4_protocol import RobotParams


def load_robot_params(path: str) -> Tuple[RobotParams, List[List[int]], List[float]]:
    with open(os.path.expanduser(path)) as f:
        d = yaml.safe_load(f)
    tf = d["tool_frame"]
    params = RobotParams(
        tool_frame=[tf["x"], tf["y"], tf["z"], tf["rz"], tf["ry"], tf["rx"]],
        motor_dir=d["motor_dir"], cal_dir=d["cal_dir"],
        limits_pos=d["limits_pos"], limits_neg=d["limits_neg"],
        steps_per_deg=d["steps_per_deg"], enc_mult=d["enc_mult"], dh=d["dh"])
    params.validate()
    if any(v not in (0, 1) for v in list(params.motor_dir) + list(params.cal_dir)):
        raise ValueError("robot params: motor_dir/cal_dir must be 0 or 1")
    cal = d.get("calibration") or {}
    if "stages" not in cal:
        raise ValueError("calibration.stages is required (copy J*CalStatVal / J*CalStatVal2 from the HMI)")
    stages = [list(map(int, s)) for s in cal["stages"]]
    seen = [j for s in stages for j in s]
    if any(j not in range(1, 7) for j in seen) or len(seen) != len(set(seen)):
        raise ValueError("calibration.stages: joints 1..6, each at most once")
    offsets = [float(v) for v in cal.get("offsets_deg", [0.0] * 6)]
    if len(offsets) != 6:
        raise ValueError("calibration.offsets_deg needs 6 values")
    return params, stages, offsets


def calibration_verified(path: str) -> bool:
    """calibration.verified: the operator confirmed every joint drives toward its switch."""
    with open(os.path.expanduser(path)) as f:
        d = yaml.safe_load(f) or {}
    return (d.get("calibration") or {}).get("verified", False) is True


def limit_search_dir(params: RobotParams, joint: int) -> str:
    """DIR pin level the firmware uses while driving joint (1-based) to its limit switch
    (driveLimit in main_67.x: HIGH when CalDir == MotDir)."""
    i = joint - 1
    return "HIGH" if params.cal_dir[i] == params.motor_dir[i] else "LOW"


def load_load_cell_config(path: str) -> dict:
    with open(os.path.expanduser(path)) as f:
        d = yaml.safe_load(f) or {}
    lc = d.get("load_cell") or {}
    return {"enabled": bool(lc.get("enabled", False)),
            "scale_counts_per_gram": float(lc.get("scale_counts_per_gram", 0.0))}
