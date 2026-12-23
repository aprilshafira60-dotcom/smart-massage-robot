"""Gantry homing: status bits from the ESP32, scan/massage refused before homing."""

import os

import pytest

from smm_pijat.hardware.gantry import GantryStatus, SimGantry

# firmware/ at the repository root (src/smm_pijat/test -> ../../../firmware)
REPO_FIRMWARE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "firmware")
# firmware with status bits in z (not in this repository; tests skip without it)
FW = os.path.expanduser("~/SMM/Robot-ARM-Firmware-main/programnew/Program Gantry XY Fix.cpp")


def test_old_firmware_reports_only_estop():
    assert GantryStatus.decode(0.0) == GantryStatus(valid=False, estop=False)
    assert GantryStatus.decode(1.0).estop
    assert GantryStatus.decode(1.0).not_ready() == ""          # unknown homing: not enforced


def test_status_bits_roundtrip():
    st = GantryStatus(valid=True, estop=False, homed=True, x1_switch=True, y_switch=True)
    assert GantryStatus.decode(st.encode()) == st
    assert GantryStatus.decode(128 + 1).estop                 # E-stop bit with the new firmware


@pytest.mark.parametrize("bits, why", [
    (128, "belum homing"), (128 + 4, "sedang berjalan"), (128 + 8, "GAGAL"), (128 + 2, "")])
def test_scan_and_massage_need_homing(bits, why):
    msg = GantryStatus.decode(float(bits)).not_ready()
    assert (why in msg) if why else msg == ""


def test_sim_gantry_reports_homed():
    g = SimGantry(start=(500.0, 100.0), time_scale=0.0)
    g.homed = False
    assert "belum homing" in g.status().not_ready()
    g.home()
    assert g.status().homed and g.position() == (0.0, 0.0)


def test_firmware_homing_is_bounded():
    if not os.path.exists(FW):
        pytest.skip("firmware source not on this PC")
    src = open(FW).read()
    assert "cfg.min_x_mm - cfg.calibration_search_mm" not in src     # the old 2000 mm search
    assert "HOMING_MARGIN_MM" in src and "HOMING_RACK_MM" in src
    assert "current_position_msg.z = (double)status;" in src
    for bit, value in (("ST_ESTOP", 1), ("ST_HOMED", 2), ("ST_HOMING", 4), ("ST_HOMING_FAILED", 8),
                       ("ST_X1_SWITCH", 16), ("ST_X2_SWITCH", 32), ("ST_Y_SWITCH", 64), ("ST_FLAGS_VALID", 128)):
        assert f"{bit} = {value};" in src                           # same bits as GantryStatus


def test_scale_correction_from_measured_move():
    from smm_pijat.hardware.gantry import corrected_steps_per_mm
    # ESP32 thinks 1 step/mm (x32) and moved 100 "mm"; the tape says 20 mm -> 5 steps per real mm
    assert corrected_steps_per_mm(1.0, 100.0, 20.0) == pytest.approx(5.0)
    assert corrected_steps_per_mm(40.0, 100.0, 100.0) == pytest.approx(40.0)
    for bad in ((1.0, 100.0, 0.0), (1.0, 100.0, 5.0), (0.0, 100.0, 100.0)):
        with pytest.raises(ValueError):
            corrected_steps_per_mm(*bad)


def test_limits_compared_with_esp32():
    from smm_pijat.core.config import load_config
    from smm_pijat.hardware.gantry import limits_mismatch
    lim = load_config().gantry_limits()
    assert (lim.y_min, lim.y_max) == (0.0, 490.0)        # same 490 mm travel as the ESP32 (-245..245)
    esp32 = {"min_x_mm": 0.0, "max_x_mm": 1650.0, "min_y_mm": -245.0, "max_y_mm": 245.0}
    diff = limits_mismatch(esp32, lim)
    assert len(diff) == 2 and all("y_mm" in d for d in diff)
    esp32.update(min_y_mm=0.0, max_y_mm=490.0)
    assert limits_mismatch(esp32, lim) == []


# ---------------------------------------------------------------- original firmware (z = E-stop only)
# the firmware running on the ESP32: original "Program Gantry XY Fix" + Y-axis fix
ORIGINAL_FW = os.path.join(REPO_FIRMWARE, "gantry_esp32", "src", "main.cpp")


def _feed(tr, t0, path, dt=0.1, estop=False):
    """Feed /current_position samples every dt seconds; returns the time after the last one."""
    t = t0
    for x, y in path:
        tr.update(t, x, y, estop)
        t += dt
    return t


def _rest(x, y, seconds, dt=0.1):
    return [(x, y)] * int(round(seconds / dt))


def test_original_firmware_contract():
    """What the PC relies on: same topics, z = 0/1, homing ends with position = min + offset."""
    if not os.path.exists(ORIGINAL_FW):
        pytest.skip("firmware asli tidak ada di PC ini")
    src = open(ORIGINAL_FW).read()
    assert "current_position_msg.z = estop_active ? 1.0 : 0.0;" in src
    for topic in ("current_position", "target_position", "speed", "acceleration", "calibrate"):
        assert f'"{topic}")' in src
    assert "const float calibrated_x = cfg.min_x_mm + cfg.x_calibration_offset_mm;" in src
    assert GantryStatus.decode(0.0).valid is False and GantryStatus.decode(1.0).estop


def test_tracker_unknown_until_homing_is_seen():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    _feed(tr, 0.0, _rest(800, 245, 2))
    st = tr.status()
    assert not st.valid and st.not_ready() == ""          # not enforced, like before


def test_tracker_sees_successful_homing():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    t = _feed(tr, 0.0, _rest(800, 245, 1))
    tr.start(t)
    fast_x = [(800 - 2.5 * i, 245) for i in range(1, 400)]                 # 25 mm/s towards the switch
    path = fast_x + [(-200, 245 - 2.5 * i) for i in range(1, 120)]       # (switch is where it is)
    path += [(0, 0), (2.5, 2.5), (5, 5)] + [(5 - 0.2 * i, 5) for i in range(1, 30)]
    path += [(-0.8, 5 - 0.2 * i) for i in range(1, 30)] + _rest(0.0, 0.0, 2)
    t = _feed(tr, t, path)
    st = tr.status()
    assert tr.state == "homing" or st.homed
    assert st.homed and st.inferred and st.not_ready() == "", tr.note


def test_tracker_reports_homing_that_stops_off_home():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    t = _feed(tr, 0.0, _rest(800, 245, 1))
    tr.start(t)
    t = _feed(tr, t, [(800 - 2.5 * i, 245) for i in range(1, 40)] + _rest(702.5, 245, 2))
    st = tr.status()
    assert st.homing_failed and "GAGAL" in st.not_ready(), tr.note


def test_tracker_reports_homing_that_never_starts():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    tr.start(0.0)
    _feed(tr, 0.0, _rest(800, 245, 6), estop=True)
    assert tr.status(True).homing_failed and "E-stop" in tr.note


def test_tracker_slow_creep_is_not_rest():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    t = _feed(tr, 0.0, _rest(10, 0, 1))
    tr.start(t)
    _feed(tr, t, [(10 - 0.03 * i, 0) for i in range(1, 40)])   # 0.3 mm/s slow approach
    assert tr.state == "homing"


def test_tracker_esp32_restart_loses_reference():
    from smm_pijat.hardware.gantry import HomingTracker
    tr = HomingTracker()
    tr.start(0.0)
    t = _feed(tr, 0.0, [(5 - i, 0) for i in range(6)] + _rest(0, 0, 2))
    assert tr.status().homed
    t = _feed(tr, t, [(600, 200)] + _rest(600, 200, 1))      # gantry moved, still referenced
    assert tr.status().homed
    tr.update(t + 8.0, 0.0, 0.0)                              # 8 s silence, back at 0, 0
    st = tr.status()
    assert st.valid and not st.homed and "belum homing" in st.not_ready()


# ---------------------------------------------------------------- Y axis (lead screw) fixes
FIRMWARES = [FW, ORIGINAL_FW]


@pytest.mark.parametrize("path", FIRMWARES)
def test_firmware_caps_y_speed_and_releases_switches(path):
    if not os.path.exists(path):
        pytest.skip("firmware source not on this PC")
    src = open(path).read()
    # Y gets its own ceiling, also during homing, and it is a ROS parameter saved in NVS
    assert "clampf(y_speed_mm_s(cfg.speed_mm_s)" in src
    assert "clampf(y_speed_mm_s(speed_mm_s)" in src
    assert src.count("y_accel_mm_s2(cfg.acceleration_mm_s2)") == 2
    for name in ("max_speed_y_mm_s", "max_acceleration_y_mm_s2"):
        assert f'rclc_add_parameter(&param_server, "{name}"' in src
        assert f'strcmp(new_param->name.data, "{name}")' in src
    assert src.count("rclc_add_parameter(") <= 32                      # options.max_params
    # a pressed switch stops only a move towards it
    assert "if (active_target_y_mm < current_y_mm) {\n        stop_y_axis();" in src
    assert "if (active_target_x_mm < current_x_mm) {\n        stop_x_axis();" in src
    # homing: the axis stopped by its own switch during debounce is not a failure
    assert "!y_done && y_first_high == 0" in src


def test_sim_gantry_y_is_slower_like_the_firmware():
    g = SimGantry(start=(0.0, 0.0), speed_mm_s=30.0, time_scale=1.0)
    g.max_speed_y = 10.0
    g._t0 -= 1.0                                    # pretend 1 s passed after the move started
    g._to = (100.0, 100.0)
    x, y = g._pos_at(1.0)
    assert x == pytest.approx(30.0) and y == pytest.approx(10.0)
