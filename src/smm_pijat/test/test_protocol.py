"""AR4 protocol tests (ported from massage_arm/test/test_protocol.py)."""
"""The firmware slices commands with String.indexOf(); these helpers repeat that
logic (copied from main_67.1.cpp) to prove our commands decode correctly."""

import pytest

from smm_pijat.hardware import ar4_protocol as p


def fw_slice(data: str, start_key: str, end_key: str = None) -> str:
    s = data.index(start_key) + len(start_key)
    return data[s:data.index(end_key)] if end_key else data[s:]


def fw_parse_ml(cmd: str) -> dict:
    d = cmd[2:]
    return {
        "x": float(fw_slice(d, "X", "Y")), "y": float(fw_slice(d, "Y", "Z")),
        "z": float(fw_slice(d, "Z", "Rz")), "rz": float(fw_slice(d, "Rz", "Ry")),
        "ry": float(fw_slice(d, "Ry", "Rx")), "rx": float(fw_slice(d, "Rx", "J7")),
        "speed_type": d[d.index("S") + 1], "speed": float(d[d.index("S") + 2:d.index("Ac")]),
        "acc": float(fw_slice(d, "Ac", "Dc")), "dcc": float(fw_slice(d, "Dc", "Rm")),
        "ramp": float(d[d.index("Rm") + 2:d.index("Rnd")]),
        "rnd": float(d[d.index("Rnd") + 3:d.index("W")]),
        "wrist": d[d.index("W") + 1:d.index("Lm")], "loop": d[d.index("Lm") + 2:d.index("Q")],
    }


def test_move_linear_roundtrip():
    prof = p.MotionProfile(speed=12.5, accel=10, decel=15, ramp=50)
    cmd = p.cmd_move_linear([301.25, -45.5, 598.0, -0.0001, 90.0, -179.9], prof)
    assert cmd.startswith("ML")
    f = fw_parse_ml(cmd)
    assert f["x"] == pytest.approx(301.25) and f["y"] == pytest.approx(-45.5)
    assert f["z"] == pytest.approx(598.0) and f["rx"] == pytest.approx(-179.9)
    assert f["rz"] == 0.0
    assert f["speed_type"] == "m" and f["speed"] == pytest.approx(12.5)
    assert (f["acc"], f["dcc"], f["ramp"], f["rnd"]) == (10, 15, 50, 0)
    assert f["wrist"] == "F" and f["loop"] == "000000"
    assert "e" not in cmd.lower().replace("lm", "")  # no exponent notation anywhere


def test_move_joints_fields():
    cmd = p.cmd_move_joints([1, -2.5, 3, 4, -5, 6], p.MotionProfile(speed=25, speed_type="p"))
    d = cmd[2:]
    joints = [float(fw_slice(d, a, b)) for a, b in zip("ABCDEF", "BCDEF") ]
    joints.append(float(fw_slice(d, "F", "J7")))
    assert joints == [1, -2.5, 3, 4, -5, 6]
    assert d[d.index("S") + 1] == "p"


def test_calibrate_command():
    cmd = p.cmd_calibrate([1, 2, 3], [0.5, -1, 0, 0, 0, 2])
    d = cmd[2:]
    assert [d[d.index(k) + 1] for k in "ABCDEFGHI"] == list("111000000")
    assert float(fw_slice(d, "J", "K")) == 0.5
    assert float(fw_slice(d, "K", "L")) == -1.0
    assert float(fw_slice(d, "O", "P")) == 2.0


def test_update_params_decodes_like_firmware():
    params = p.RobotParams(
        tool_frame=[0, 0, 95.5, 0, 0, 0], motor_dir=[0, 1, 1, 1, 1, 1, 1, 1, 1],
        cal_dir=[1, 0, 1, 0, 0, 1, 0, 0, 0],
        limits_pos=[170, 90, 52, 180, 105, 180], limits_neg=[170, 42, 89, 180, 105, 180],
        steps_per_deg=[88.888, 222.222, 111.111, 199.111, 87.44, 88.888],
        enc_mult=[10, 20, 10, 10, 5, 20],
        dh=[[0, 0, 160, 0], [-90, -90, 0, 64.2], [0, 0, 0, 305],
            [0, -90, 223.5, 0], [0, 90, 0, 0], [180, -90, 46, 0]])
    d = p.cmd_update_params(params)[2:]
    # keys exactly as main_67.1.cpp, in order
    keys = list("ABCDEF") + list("GHIJKLMNO") + list("PQRSTUVWX") + list("YZabcdefghij") \
        + list("klmnop") + list("qrstuv") + list("wxyz!@") + list("#$%^&*") \
        + list("()+=,_") + list("<>?{}~")
    idx = [d.index(k) for k in keys]
    assert idx == sorted(idx), "every key must appear once, in firmware order"
    val = {k: d[idx[i] + 1:(idx[i + 1] if i + 1 < len(idx) else len(d))] for i, k in enumerate(keys)}
    assert float(val["C"]) == 95.5
    assert int(val["G"]) == 0 and int(val["H"]) == 1
    assert float(val["l"]) == pytest.approx(222.222)   # J2 steps/deg
    assert float(val["r"]) == 20                      # J2 encoder mult
    assert float(val["("]) == 160 and float(val["="]) == 223.5 and float(val["_"]) == 46
    assert float(val[">"]) == pytest.approx(64.2) and float(val["?"]) == 305
    assert float(val["$"]) == -90 and float(val["w"]) == 0 and float(val["@"]) == 180


def test_parse_position_and_flags():
    line = ("A1.000B-2.000C3.000D4.000E5.000F6.000G300.000H-50.000I598.000"
            "J0.000K90.000L0.000M0NOEC010000P0.00Q0.00R0.00")
    st = p.parse_position(line)
    assert st.joints == [1, -2, 3, 4, 5, 6]
    assert st.pose == [300, -50, 598, 0, 90, 0]
    assert st.collision and st.collision_joints() == [2]
    st2 = p.parse_position(p.format_position(st))
    assert st2.pose == st.pose and st2.flag == "EC010000"
    assert p.parse_position("Done") is None


def test_alarms():
    assert "unreachable" in p.classify_alarm("ER")
    assert "joint(s) 3" in p.classify_alarm("EL001000000")
    assert p.classify_alarm("A1B2") is None


def test_rejects_non_finite():
    with pytest.raises(ValueError):
        p.cmd_move_linear([float("nan"), 0, 0, 0, 0, 0], p.MotionProfile())


def test_force_commands_and_reply():
    assert p.cmd_force_query() == "FQ"
    assert p.cmd_force_limit(15) == "FL15.00"
    assert p.cmd_force_scale(-421.5) == "FK-421.5000"
    r = p.parse_force("FN3.921G399.8R-168530V1")
    assert r.newton == pytest.approx(3.921) and r.raw == -168530 and r.valid
    assert p.parse_force(p.format_force(r)).grams == pytest.approx(399.8)
    assert p.parse_force("A1B2") is None
    st = p.parse_position("A0B0C0D0E0F0G300H0I590J0K90L0M0NOEFP0Q0R0")
    assert st.force_stop and not st.collision
