"""Arm E-stop at connect, gantry camera selection and LiDAR check (hardware mode)."""

import os

import pytest

from smm_pijat.hardware import ar4_protocol as proto
from smm_pijat.hardware.ar4_client import (Ar4Client, Ar4EStop, Ar4SerialClient, Ar4Simulator,
                                           is_estop_reply)
from smm_pijat.hardware.devices import describe_serial, find_camera, resolve_camera
from smm_pijat.hardware.firmware import firmware_version
from smm_pijat.nodes.scanner_node import lidar_problem

# firmware/ at the repository root (src/smm_pijat/test -> ../../../firmware)
REPO_FIRMWARE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "firmware")
FW = os.path.join(REPO_FIRMWARE, "arm_teensy", "src", "main_67.2_massage.cpp")
STATUS_EB = proto.format_position(proto.ArmStatus(joints=[0.0] * 6, pose=[300.0, 0, 400, 0, 90, 0],
                                                  flag="EB"))


class FakeSerial:
    """Answers every write with the next queued reply (like the Teensy)."""

    def __init__(self, replies):
        self.replies = list(replies)
        self.written = []
        self._out = b""

    in_waiting = 0

    def write(self, data):
        self.written.append(data.decode().strip())
        if self.replies:
            self._out += self.replies.pop(0).encode()

    def flush(self):
        pass

    def read(self, n):
        out, self._out = self._out[:n], self._out[n:]
        return out

    def close(self):
        pass


def serial_client(replies):
    c = Ar4SerialClient.__new__(Ar4SerialClient)
    Ar4Client.__init__(c, log=lambda s: None)
    c._ser = FakeSerial(replies)
    return c


def test_estop_replies_are_recognised():
    assert is_estop_reply("EB")                    # program_v2 answers every command with this
    assert is_estop_reply(STATUS_EB)               # firmware 6.7.x status line flagged EB
    assert not is_estop_reply('{"FirmwareVersion":"6.7.2-massage"}')
    assert firmware_version("EB") == ""            # never shown as a firmware version


def test_hello_with_estop_pressed_raises_estop_not_timeout():
    arm = serial_client(["EB\r\n"])
    with pytest.raises(Ar4EStop) as e:
        arm.hello()
    assert "lepaskan tombol E-stop" in str(e.value)


def test_up_with_estop_pressed_stops_waiting():
    arm = serial_client(["EB\r\n"])
    with pytest.raises(Ar4EStop):
        arm._transact("UP...", 5.0, until_token="Done")   # used to wait 5 s for "Done"


def test_simulated_estop_refuses_motion_but_answers_hello():
    arm = Ar4Simulator(time_scale=0.0, log=lambda s: None)
    arm.estop = True
    assert "6.7.2-massage" in arm.hello()
    with pytest.raises(Ar4EStop):
        arm.request_position()
    with pytest.raises(Ar4EStop):
        arm.move_joints([0, 0, 0, 0, 45, 0], proto.MotionProfile())
    arm.estop = False
    assert not arm.request_position().estop


def test_firmware_estop_is_normally_closed_and_blocks_motion():
    if not os.path.exists(FW):
        pytest.skip("firmware source not on this PC")
    src = open(FW).read()
    assert "const int EstopActiveState = HIGH;" in src            # NC like program_v2
    assert "EstopProg, CHANGE)" in src and "EstopProg, LOW)" not in src
    assert "estopActive = estopPinActive();" in src and "estopActive = false;" not in src
    assert "allowedDuringEstop(function)" in src


def make_cameras(tmp_path, devices):
    by_id, sysfs = tmp_path / "by-id", tmp_path / "sys"
    by_id.mkdir()
    for node, (link, name) in devices.items():
        dev = tmp_path / node
        dev.write_text("")
        (sysfs / node).mkdir(parents=True)
        (sysfs / node / "name").write_text(name + "\n")
        if link:
            os.symlink(dev, by_id / link)
    return str(by_id), str(sysfs)


def test_laptop_webcam_is_never_used(tmp_path):
    by_id, sysfs = make_cameras(tmp_path, {
        "video0": ("usb-Generic_HD_Webcam_200901010001-video-index0", "HD Webcam: HD Webcam")})
    assert find_camera("C922", by_id) is None
    dev, msg = resolve_camera("auto", "C922", by_id, sysfs)
    assert dev is None and "LiDAR saja" in msg
    dev, msg = resolve_camera(str(tmp_path / "video0"), "C922", by_id, sysfs)
    assert dev is None and "HD Webcam" in msg


def test_gantry_camera_found_by_usb_id(tmp_path):
    by_id, sysfs = make_cameras(tmp_path, {
        "video0": ("usb-Generic_HD_Webcam_200901010001-video-index0", "HD Webcam: HD Webcam"),
        "video2": ("usb-046d_C922_Pro_Stream_Webcam_ABC123-video-index0", "C922 Pro Stream Webcam")})
    dev, _ = resolve_camera("auto", "C922", by_id, sysfs)
    assert dev.endswith("C922_Pro_Stream_Webcam_ABC123-video-index0")
    dev, _ = resolve_camera(str(tmp_path / "video2"), "C922", by_id, sysfs)
    assert dev == str(tmp_path / "video2")


def test_missing_serial_port_is_reported(tmp_path):
    assert "TIDAK ADA" in describe_serial(str(tmp_path / "ttyUSB9"), str(tmp_path))


def test_scan_needs_lidar_data():
    assert "LiDAR belum mengirim" in lidar_problem(None)
    assert lidar_problem(0.3) == ""
    assert "berhenti" in lidar_problem(5.0)


def test_gantry_boot_text_is_explained():
    from smm_pijat.hardware.gantry_check import describe_boot
    ok = describe_boot(b"ets Jun  8 2016\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n"
                       b"micro-ROS init failed, retrying...\r\n")
    assert any("RTS -> EN" in n for n in ok) and any("mencari agent" in n for n in ok)
    assert any("MODE DOWNLOAD" in n for n in describe_boot(b"rst:0x1 boot:0x3 waiting for download\r\n"))
    assert any("Motor init failed" in n for n in describe_boot(b"Motor init failed\r\n"))
    assert any("Tidak ada data" in n for n in describe_boot(b""))


def test_lidar_and_esp32_ports_found_automatically(tmp_path):
    from smm_pijat.hardware.devices import resolve_serial_ports, stable_path
    usb0, usb1 = str(tmp_path / "ttyUSB0"), str(tmp_path / "ttyUSB1")
    for p in (usb0, usb1):
        open(p, "w").close()
    lidar_is = lambda port: port == usb1                           # noqa: E731
    mcu, lidar, msgs = resolve_serial_ports("auto", "auto", probe=lidar_is, candidates=[usb0, usb1])
    assert (mcu, lidar, msgs) == (usb0, usb1, [])
    # numbers swapped after re-plugging: still right, the probe decides
    mcu, lidar, _ = resolve_serial_ports("auto", "auto", probe=lambda p: p == usb0, candidates=[usb0, usb1])
    assert (mcu, lidar) == (usb1, usb0)
    # LiDAR unplugged: clear message, ESP32 still found
    mcu, lidar, msgs = resolve_serial_ports("auto", "auto", probe=lambda p: False, candidates=[usb0])
    assert mcu == usb0 and lidar is None and "LiDAR TIDAK terdeteksi" in msgs[0]
    # by-path link is preferred because it survives re-plugging
    by_path = tmp_path / "by-path"
    by_path.mkdir()
    os.symlink(usb1, by_path / "pci-0000:00:14.0-usb-0:1.1.3:1.0-port0")
    assert stable_path(usb1, str(by_path)).endswith("usb-0:1.1.3:1.0-port0")
