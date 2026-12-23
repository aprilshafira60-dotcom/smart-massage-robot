"""Contact (dry_run = false) only with Robot-ARM-Firmware-main env teensy41_massage."""

import os

from smm_pijat.core.config import load_config
from smm_pijat.hardware.ar4_client import Ar4Simulator
from smm_pijat.hardware.firmware import (REQUIRED_FIRMWARE, contact_allowed, firmware_version,
                                         is_massage_firmware)

MAIN_HO = '{"DriverModel":"SSG48","FirmwareVersion":"6.7.2-massage","RobotModel":"AR4"}'
# Robot-ARM-Firmware-program_v2 (main_program.cpp) and stock 6.7.1 both report this
V2_HO = '{"DriverModel":"SSG48","FirmwareVersion":"6.7.1","RobotModel":"AR4"}'


def test_version_from_hello():
    assert firmware_version(MAIN_HO) == "6.7.2-massage"
    assert firmware_version(V2_HO) == "6.7.1"
    assert firmware_version("not json 6.7.2-massage") == "not json 6.7.2-massage"
    assert firmware_version("") == ""


def test_contact_needs_massage_firmware_load_cell_and_calibration():
    assert contact_allowed("6.7.2-massage", True, 420.0) == (True, "")
    ok, why = contact_allowed("6.7.1", True, 420.0)
    assert not ok and "teensy41_massage" in why
    ok, why = contact_allowed("6.7.2-massage", False, 420.0)
    assert not ok and "load cell tidak aktif" in why
    ok, why = contact_allowed("6.7.2-massage", True, 0.0)
    assert not ok and "belum dikalibrasi" in why
    ok, _ = contact_allowed("", True, 420.0)
    assert not ok


def test_simulator_reports_configured_firmware():
    assert firmware_version(Ar4Simulator(time_scale=0.0, log=lambda s: None).hello()) == "6.7.2-massage-sim"
    v2 = Ar4Simulator(time_scale=0.0, log=lambda s: None, firmware="6.7.1")
    assert not is_massage_firmware(firmware_version(v2.hello()))


def test_config_requires_massage_firmware_and_force_data():
    cfg = load_config()
    assert cfg["arm"]["required_firmware"] == REQUIRED_FIRMWARE
    assert cfg["safety"]["force_required"] is True
    assert cfg["safety"]["dry_run"] is True


def test_firmware_main_is_in_platformio():
    # the env the README tells the operator to upload must exist
    ini = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..",
                       "firmware", "arm_teensy", "platformio.ini")
    if os.path.exists(ini):
        text = open(ini).read()
        assert "[env:teensy41_massage]" in text and "main_67.2_massage.cpp" in text
