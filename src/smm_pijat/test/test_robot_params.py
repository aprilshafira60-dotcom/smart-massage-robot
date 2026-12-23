"""ar4_robot_params.yaml must match the AR4 HMI settings of this arm.

A previous version shipped the stock AR4 directions: J3, J4 and J6 then drove AWAY
from their limit switches during calibration and hit the mechanical stops.
"""

import json
import os

import pytest

from smm_pijat.core.config import config_dir
from smm_pijat.hardware.ar4_protocol import cmd_update_params
from smm_pijat.hardware.robot_params import (calibration_verified, limit_search_dir,
                                             load_robot_params)

PARAMS = os.path.join(config_dir(), "ar4_robot_params.yaml")
HMI_CONFIG = os.path.expanduser("~/GUI-Robot-ARM-/ARconfig.json")

# Drivers re-set after the HMI was saved: joint -> pulse/rev now used (HMI J*DriveMS is older)
DRIVE_MS_NOW = {5: 6400}   # J5: microstep 32, 3.5 A, peak 4.0 A (2026-12-23)

# ~/GUI-Robot-ARM-/ARconfig.json (5 Aug 2026), the HMI the previous researcher used
HMI = {
    "motor_dir": [1, 1, 0, 0, 1, 0],
    "cal_dir": [0, 0, 1, 0, 0, 1],
    "limits_pos": [170, 120, 52, 165, 75, 200],
    "limits_neg": [170, 42, 89, 180, 105, 150],
    # J5 driver changed from 3200 to 6400 pulse/rev on 2026-12-23 (HMI: 87.44, 1.25)
    "steps_per_deg": [88.888, 222.222, 111.111, 199.111, 174.88, 88.888],
    "enc_mult": [5.0, 2.5, 5.0, 2.5, 0.625, 2.5],
    "cal_offsets": [0.0, 15.0, 15.0, 11.5, 90.0, 0.0],
    "stages": [[1, 2, 3], [4, 5, 6]],
    "tool_z": 65.0,
}

_UP_KEYS = ("ABCDEF" "GHIJKLMNO" "PQRSTUVWX" "YZabcdefghij" "klmnop" "qrstuv"
            "wxyz!@" "#$%^&*" "()+=,_" "<>?{}~")


def firmware_parse_up(cmd: str) -> dict:
    """Slice the UP command like main_67.2_massage.cpp does (indexOf of each key)."""
    body = cmd[2:]
    pos = [body.index(k) for k in _UP_KEYS] + [len(body)]
    return {k: float(body[pos[i] + 1:pos[i + 1]]) for i, k in enumerate(_UP_KEYS)}


def test_params_match_previous_researcher_hmi():
    p, stages, offsets = load_robot_params(PARAMS)
    assert list(p.motor_dir[:6]) == HMI["motor_dir"]
    assert list(p.cal_dir[:6]) == HMI["cal_dir"]
    assert list(p.limits_pos) == HMI["limits_pos"]
    assert list(p.limits_neg) == HMI["limits_neg"]
    assert list(p.steps_per_deg) == pytest.approx(HMI["steps_per_deg"])
    assert list(p.enc_mult) == pytest.approx(HMI["enc_mult"])
    assert offsets == pytest.approx(HMI["cal_offsets"])
    assert stages == HMI["stages"]
    assert p.tool_frame[2] == HMI["tool_z"]


def test_limit_search_directions():
    p, _, _ = load_robot_params(PARAMS)
    # what the firmware puts on the DIR pins while searching the switches
    assert [limit_search_dir(p, j) for j in range(1, 7)] == ["LOW", "LOW", "LOW", "HIGH", "LOW", "LOW"]


def test_up_command_decodes_to_hmi_values():
    p, _, _ = load_robot_params(PARAMS)
    v = firmware_parse_up(cmd_update_params(p))
    assert [v[k] for k in "GHIJKL"] == HMI["motor_dir"]          # J1..J6 MotDir
    assert [v[k] for k in "PQRSTU"] == HMI["cal_dir"]            # J1..J6 CalDir
    assert [v[k] for k in "Yacegi"] == HMI["limits_pos"]
    assert [v[k] for k in "Zbdfhj"] == HMI["limits_neg"]
    assert [v[k] for k in "qrstuv"] == pytest.approx(HMI["enc_mult"])
    assert v["C"] == HMI["tool_z"]


def test_full_calibration_locked_until_verified():
    assert calibration_verified(PARAMS) is False


@pytest.mark.skipif(not os.path.exists(HMI_CONFIG), reason="HMI peneliti terdahulu tidak ada di PC ini")
def test_params_match_hmi_file_on_this_pc():
    with open(HMI_CONFIG) as f:
        d = json.load(f)
    p, stages, offsets = load_robot_params(PARAMS)
    for j in range(1, 7):
        assert p.motor_dir[j - 1] == int(d[f"J{j}MotDir"]), f"J{j}MotDir"
        assert p.cal_dir[j - 1] == int(d[f"J{j}CalDir"]), f"J{j}CalDir"
        assert p.limits_pos[j - 1] == float(d[f"J{j}PosLim"]), f"J{j}PosLim"
        assert p.limits_neg[j - 1] == float(d[f"J{j}NegLim"]), f"J{j}NegLim"
        ms_hmi = float(d[f"J{j}DriveMS"])
        ms_now = DRIVE_MS_NOW.get(j, ms_hmi)
        assert p.steps_per_deg[j - 1] == pytest.approx(float(d[f"J{j}StepDeg"]) * ms_now / ms_hmi), f"J{j}StepDeg"
        assert p.enc_mult[j - 1] == pytest.approx(float(d[f"J{j}EncCPR"]) / ms_now)
        assert offsets[j - 1] == pytest.approx(float(d[f"J{j}calOff"])), f"J{j}calOff"
    assert stages == [[j for j in range(1, 7) if int(d[f"J{j}CalStatVal"])],
                      [j for j in range(1, 7) if int(d[f"J{j}CalStatVal2"])]]
