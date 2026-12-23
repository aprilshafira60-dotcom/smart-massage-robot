"""Why does the gantry not publish /current_position?  ros2 run smm_pijat gantry_check

Run it with hardware.launch.py STOPPED (the micro-ROS agent must not hold the port).
Nothing moves: the ESP32 is only rebooted through the USB-serial RTS line.

  1. reboot the ESP32 and read what it prints while booting (no agent yet):
     ROM boot text, "Motor init failed", "micro-ROS init failed, retrying..."
  2. reboot it again, start micro_ros_agent at once and wait for the ESP32
     node and /current_position.

Firmware "Program Gantry XY Fix.cpp" connects to the agent only while it boots
(no reconnect): once that agent stops, a new agent never gets the gantry until the
ESP32 reboots. This tool shows whether a reboot with the agent running works.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import threading
import time

MICROROS_SETUP = os.path.expanduser("~/microros_ws/install/setup.bash")


def reset_esp32(port: str, hold_s: float = 0.15):
    """Reboot an ESP32 dev board through its auto-reset circuit (RTS -> EN, DTR -> IO0).
    Returns the open serial port (still reading) so the boot text is not lost."""
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.1
    ser.dtr = False             # IO0 high: normal boot, not the download mode
    ser.rts = False
    ser.exclusive = True        # fails when the micro-ROS agent still holds the port
    ser.open()
    ser.rts = True              # EN low = reset
    time.sleep(hold_s)
    ser.rts = False             # EN high = run
    return ser


def read_boot(ser, seconds: float) -> bytes:
    data, end = b"", time.monotonic() + seconds
    while time.monotonic() < end:
        data += ser.read(512)
    return data


def describe_boot(data: bytes) -> list:
    text = data.decode("latin-1")
    notes = []
    if "waiting for download" in text:
        notes.append("ESP32 masuk MODE DOWNLOAD (IO0 rendah saat boot): firmware tidak berjalan. "
                     "Lepas tombol BOOT / cek kabel, lalu reset lagi.")
    if re.search(r"rst:0x[0-9a-f]+", text):
        notes.append("ROM boot terbaca: ESP32 berhasil reboot dari USB (RTS -> EN bekerja).")
    elif not data:
        notes.append("Tidak ada data sama sekali setelah reset: cek kabel USB / port ESP32, "
                     "atau papan tidak punya rangkaian auto-reset (tekan tombol EN manual).")
    if "Motor init failed" in text:
        notes.append("Firmware berhenti di 'Motor init failed' (FastAccelStepper): micro-ROS tidak "
                     "pernah dijalankan. Cek pin STEP/DIR di firmware.")
    n_fail = text.count("micro-ROS init failed")
    if n_fail:
        notes.append(f"'micro-ROS init failed, retrying...' x{n_fail}: firmware berjalan dan mencari agent "
                     "(normal selama agent belum dijalankan).")
    if b"\x7e" in data and not n_fail:
        notes.append("Ada paket serial micro-ROS (0x7E): firmware mencoba menyambung ke agent.")
    return notes


def agent_command(port: str) -> list:
    run = f"ros2 run micro_ros_agent micro_ros_agent serial --dev {port} -b 115200 -v6"
    if os.path.exists(MICROROS_SETUP):
        run = f"source {MICROROS_SETUP} && {run}"
    return ["bash", "-c", run]


def wait_position(timeout_s: float):
    """First /current_position (x, y, z) within timeout_s, or None."""
    import rclpy
    from geometry_msgs.msg import Point
    rclpy.init()
    node = rclpy.create_node("smm_gantry_check")
    got = []
    node.create_subscription(Point, "/current_position", lambda m: got.append((m.x, m.y, m.z)), 10)
    end = time.monotonic() + timeout_s
    nodes = []
    while time.monotonic() < end and not got:
        rclpy.spin_once(node, timeout_sec=0.2)
    nodes = node.get_node_names()
    pubs = [(i.node_name, str(i.qos_profile.reliability)) for i in
            node.get_publishers_info_by_topic("/current_position")]
    node.destroy_node()
    rclpy.shutdown()
    return (got[0] if got else None), (nodes, pubs)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0", help="port ESP32 gantry (mcu_port)")
    ap.add_argument("--wait", type=float, default=30.0, help="detik menunggu /current_position")
    ap.add_argument("-v", "--verbose", action="store_true", help="tampilkan 40 baris terakhir log agent")
    args = ap.parse_args(argv)

    print(f"== 1. reboot ESP32 di {args.port} dan baca pesan boot (5 s, tanpa agent)")
    try:
        ser = reset_esp32(args.port)
    except Exception as e:  # noqa: BLE001
        print(f"   GAGAL membuka {args.port}: {e}")
        print("   -> hentikan dulu hardware.launch.py (Ctrl+C) karena micro_ros_agent memakai port ini,"
              " dan cek port dengan: ls -l /dev/serial/by-path/")
        return 2
    boot = read_boot(ser, 5.0)
    ser.close()
    printable = boot.decode("latin-1")
    lines = [ln for ln in re.split(r"[\r\n]+", printable)
             if ln.isprintable() and len(re.findall(r"[A-Za-z0-9]", ln)) >= 3]   # skip micro-ROS bytes
    for ln in lines[:15]:
        print("   | " + ln[:120])
    for note in describe_boot(boot):
        print("   * " + note)

    print("== 2. reboot ESP32 lalu jalankan micro_ros_agent, tunggu /current_position")
    if shutil.which("ros2") is None:
        print("   ros2 tidak ditemukan: source /opt/ros/jazzy/setup.bash dulu")
        return 2
    ser = reset_esp32(args.port)
    ser.close()
    agent = subprocess.Popen(agent_command(args.port), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, start_new_session=True)
    log = []
    threading.Thread(target=lambda: [log.append(ln.rstrip()) for ln in agent.stdout], daemon=True).start()
    try:
        pos, info = wait_position(args.wait)
    finally:
        os.killpg(agent.pid, 2)
        try:
            agent.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(agent.pid, 9)
    clean = [re.sub(r"\x1b\[[0-9;]*m", "", ln) for ln in log]
    key = [ln for ln in clean if re.search(r"session established|participant created|create_client|"
                                           r"delete_client|error|Error|failed", ln)]
    for ln in key[:12]:
        print("   | " + ln[-150:])
    counts = {}
    for ln in clean:
        m = re.search(r"\| (create_\w+|delete_\w+)\s", ln)
        if m:
            counts[m.group(1)] = counts.get(m.group(1), 0) + 1
    print("   ringkasan agent: " + (", ".join(f"{k} x{v}" for k, v in sorted(counts.items())) or "-"))
    nodes, pubs = info
    print(f"   publisher /current_position: {pubs or 'TIDAK ADA'}")
    if args.verbose:
        for ln in clean[-40:]:
            print("   > " + ln[-170:])
    if pos is not None:
        print(f"   * BERHASIL: /current_position x={pos[0]:.1f} y={pos[1]:.1f} mm, E-stop={'YA' if pos[2] > 0.5 else 'tidak'}")
        print("     -> gantry normal jika ESP32 di-reboot SETELAH agent jalan. Jalankan hardware.launch.py "
              "(mcu_reset:=true me-reboot ESP32 otomatis).")
        return 0
    if not any("session established" in ln for ln in clean):
        print("   * Agent tidak menerima sesi dari ESP32: firmware tidak berjalan atau baud/port salah "
              "(lihat langkah 1).")
    else:
        print("   * Sesi terbentuk tetapi /current_position tidak datang: init micro-ROS di ESP32 gagal di "
              f"tengah (mis. batas jumlah subscriber/service). Node terlihat: {nodes}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
