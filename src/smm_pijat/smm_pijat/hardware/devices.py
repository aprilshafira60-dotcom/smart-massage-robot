"""Find the USB devices of the machine (used by hardware.launch.py).

The laptop has its own webcam (/dev/video0 "HD Webcam"), so a fixed /dev/videoN
can open the wrong camera. The gantry camera is looked up by its USB name
(config camera.device_match, e.g. "C922") in /dev/v4l/by-id; any other camera is
refused. The body scan uses the LiDAR only; the camera just adds a panorama photo.
"""

import glob
import os
from typing import Optional, Tuple

V4L_BY_ID = "/dev/v4l/by-id"
V4L_SYSFS = "/sys/class/video4linux"
SERIAL_BY_ID = "/dev/serial/by-id"


def video_name(device: str, sysfs: str = V4L_SYSFS) -> str:
    """Product name of a /dev/videoN (or a by-id link to it), '' when unknown."""
    node = os.path.basename(os.path.realpath(device))
    try:
        with open(os.path.join(sysfs, node, "name")) as f:
            return f.read().strip()
    except OSError:
        return ""


def find_camera(match: str, by_id: str = V4L_BY_ID) -> Optional[str]:
    """The capture node (video-index0) of the camera whose USB id contains `match`."""
    if not match:
        return None
    links = sorted(glob.glob(os.path.join(by_id, "*-video-index0")))
    for link in links:
        if match.lower() in os.path.basename(link).lower():
            return link
    return None


def resolve_camera(requested: str, match: str, by_id: str = V4L_BY_ID,
                   sysfs: str = V4L_SYSFS) -> Tuple[Optional[str], str]:
    """(device or None, message). requested = 'auto' or a device path.

    Only the gantry camera (name containing `match`) is accepted, so the laptop
    webcam is never opened by mistake."""
    if requested in ("", "auto"):
        dev = find_camera(match, by_id)
        if dev is None:
            return None, (f"kamera {match} tidak terdeteksi (ls {by_id}): kamera tidak dijalankan, "
                          "scan memakai LiDAR saja")
        return dev, f"kamera {match}: {dev} -> {os.path.realpath(dev)}"
    if not os.path.exists(requested):
        return None, f"kamera {requested} tidak ada: kamera tidak dijalankan, scan memakai LiDAR saja"
    name = video_name(requested, sysfs)
    if match and match.lower() not in (name + " " + os.path.basename(requested)).lower():
        return None, (f"{requested} adalah '{name or 'kamera tidak dikenal'}', bukan kamera gantry {match} "
                      "(mis. webcam laptop): kamera tidak dijalankan, scan memakai LiDAR saja")
    return requested, f"kamera {match}: {requested} ({name})"


def describe_serial(port: str, by_id: str = SERIAL_BY_ID) -> str:
    """'<port> = <USB id>' for the launch log, or why the port is missing."""
    if not os.path.exists(port):
        found = sorted(os.path.basename(p) for p in glob.glob(os.path.join(by_id, "*")))
        return f"{port} TIDAK ADA (terpasang: {', '.join(found) or 'tidak ada perangkat serial USB'})"
    real = os.path.realpath(port)
    for link in glob.glob(os.path.join(by_id, "*")):
        if os.path.realpath(link) == real:
            return f"{port} = {os.path.basename(link)}"
    return port


# ---------------------------------------------------------------- serial ports (LiDAR / ESP32)
SERIAL_BY_PATH = "/dev/serial/by-path"
RPLIDAR_STOP = b"\xa5\x25"
RPLIDAR_GET_INFO = b"\xa5\x50"
RPLIDAR_INFO_HEADER = b"\xa5\x5a\x14\x00\x00\x00\x04"   # response descriptor of GET_INFO


def stable_path(port: str, by_path: str = SERIAL_BY_PATH) -> str:
    """The /dev/serial/by-path link of a port (same physical USB socket = same name after
    re-plugging), or the port itself. ttyUSB numbers change every time a cable is re-plugged."""
    real = os.path.realpath(port)
    links = sorted(glob.glob(os.path.join(by_path, "*")), key=lambda p: ("usbv2" in p, p))
    for link in links:
        if os.path.realpath(link) == real:
            return link
    return port


def is_rplidar(port: str, timeout_s: float = 0.6) -> bool:
    """Ask the device for its RPLIDAR device info. The ESP32 (also a CP2102) never answers.
    DTR/RTS stay low so opening the port does not reboot the ESP32."""
    import time
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.05
    ser.dtr = False
    ser.rts = False
    ser.exclusive = True
    try:
        ser.open()
    except Exception:  # noqa: BLE001 - busy or gone: not usable anyway
        return False
    try:
        ser.write(RPLIDAR_STOP)          # a LiDAR left scanning would bury the answer
        time.sleep(0.05)
        ser.reset_input_buffer()
        ser.write(RPLIDAR_GET_INFO)
        data, end = b"", time.monotonic() + timeout_s
        while time.monotonic() < end and RPLIDAR_INFO_HEADER not in data:
            data += ser.read(64)
        return RPLIDAR_INFO_HEADER in data
    finally:
        ser.close()


def resolve_serial_ports(mcu_port: str, lidar_port: str, probe=is_rplidar,
                         candidates=None) -> Tuple[Optional[str], Optional[str], list]:
    """(mcu, lidar, messages). 'auto' = find it: the CP2102 that answers as an RPLIDAR is the
    LiDAR, the other USB-serial adapter is the ESP32. Returned ports are by-path links."""
    msgs = []
    ports = sorted(glob.glob("/dev/ttyUSB*")) if candidates is None else list(candidates)
    lidar = None if lidar_port == "auto" else lidar_port
    if lidar is None:
        for p in ports:
            if p != mcu_port and probe(p):
                lidar = p
                break
        if lidar is None:
            msgs.append("LiDAR TIDAK terdeteksi di " + (", ".join(ports) or "port USB mana pun") +
                        ": cek kabel USB LiDAR (dan adaptor dayanya), lalu jalankan launch lagi")
    mcu = None if mcu_port == "auto" else mcu_port
    if mcu is None:
        rest = [p for p in ports if os.path.realpath(p) != os.path.realpath(lidar or "")]
        if len(rest) == 1:
            mcu = rest[0]
        else:
            msgs.append("port ESP32 tidak bisa ditentukan otomatis (" + (", ".join(rest) or "tidak ada") +
                        "): beri mcu_port:=/dev/ttyUSBx")
    mcu = stable_path(mcu) if mcu else None
    lidar = stable_path(lidar) if lidar else None
    return mcu, lidar, msgs
