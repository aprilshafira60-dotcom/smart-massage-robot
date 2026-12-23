"""Real machine: micro-ROS agent (ESP32 gantry), RPLiDAR A1, gantry camera (optional),
scanner + massage nodes and the GUI.

    ros2 launch smm_pijat hardware.launch.py
    ros2 launch smm_pijat hardware.launch.py mcu_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyUSB1   # manual

mcu_port / lidar_port default to auto: the LiDAR is the USB-serial port that answers the
RPLIDAR GET_INFO request, the ESP32 is the other one; both are used through their
/dev/serial/by-path name, so re-plugging a cable keeps the same name. The LiDAR driver and
the micro-ROS agent are restarted automatically when they die.

The body scan uses the LiDAR. The camera only adds a panorama photo: camera_device:=auto
(default) starts it only when the gantry camera (camera.device_match, "C922") is plugged
in; the laptop webcam is never opened.

The arm port (Teensy, /dev/ttyACM0) and every other hardware value are in
config/hardware.yaml. dry_run stays ON until it is switched off in the GUI.

rplidar_ros is not in this workspace: source the workspace that builds it first
(e.g. ~/SMM/ros2_ws/scanner-system/install/setup.bash) or set lidar:=false.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _ports(context):
    """mcu_port / lidar_port := auto -> find them (the CP2102 that answers as RPLIDAR is the LiDAR)
    and use /dev/serial/by-path names, which stay the same after re-plugging a cable."""
    from smm_pijat.hardware.devices import describe_serial, resolve_serial_ports
    cfgs = context.launch_configurations
    lidar_on = cfgs.get("lidar", "true") == "true"
    mcu, lidar, msgs = resolve_serial_ports(cfgs["mcu_port"], cfgs["lidar_port"] if lidar_on else "none")
    cfgs["mcu_port"] = mcu or ""
    cfgs["lidar_port"] = lidar or ""
    out = [LogInfo(msg=m) for m in msgs]
    out.append(LogInfo(msg="gantry ESP32 (mcu_port): " + (describe_serial(mcu) if mcu else "TIDAK ADA")))
    if lidar_on:
        out.append(LogInfo(msg="LiDAR (lidar_port): " + (lidar or "TIDAK ADA")))
    return out


def _lidar(context):
    """RPLiDAR A1 driver, restarted automatically when it dies (cable re-plugged, port busy)."""
    port = context.launch_configurations.get("lidar_port", "")
    if context.launch_configurations.get("lidar", "true") != "true" or not port:
        return []
    try:
        get_package_share_directory("rplidar_ros")
    except PackageNotFoundError:
        return [LogInfo(msg="PERINGATAN: paket rplidar_ros tidak ditemukan; source workspace "
                            "scanner-system dulu (lihat README). LiDAR tidak dijalankan.")]
    return [Node(package="rplidar_ros", executable="rplidar_node", name="rplidar_node",
                 parameters=[{"channel_type": "serial", "serial_port": port, "serial_baudrate": 115200,
                              "frame_id": "lidar_link", "inverted": False, "angle_compensate": True,
                              "scan_mode": context.launch_configurations.get("scan_mode", "Boost")}],
                 respawn=True, respawn_delay=3.0, output="screen")]


def _agent(context):
    """micro-ROS agent for the ESP32. The gantry firmware joins the agent only while it boots
    (no reconnect), so by default the ESP32 is rebooted right before the agent starts."""
    port = context.launch_configurations["mcu_port"]
    if not port:
        return []
    actions = []
    if context.launch_configurations.get("mcu_reset", "true") == "true" and os.path.exists(port):
        from smm_pijat.hardware.gantry_check import reset_esp32
        try:
            reset_esp32(port).close()
            actions.append(LogInfo(msg=f"ESP32 {port} di-reboot: posisi gantry kembali 0, lakukan Homing gantry "
                                       "sebelum menggerakkan gantry"))
        except Exception as e:  # noqa: BLE001
            actions.append(LogInfo(msg=f"ESP32 {port} tidak bisa di-reboot lewat USB ({e}); tekan tombol EN/RST "
                                       "ESP32 setelah launch berjalan"))
    actions.append(ExecuteProcess(cmd=["ros2", "run", "micro_ros_agent", "micro_ros_agent", "serial",
                                       "--dev", port, "-b", "115200"],
                                  name="micro_ros_agent", respawn=True, respawn_delay=3.0, output="screen"))
    return actions


def _devices(context, camera_info):
    """Check the serial ports and pick the gantry camera at launch time."""
    from smm_pijat.core.config import load_config
    from smm_pijat.hardware.devices import describe_serial, resolve_camera

    get = context.launch_configurations.get
    cfg = load_config(get("config_file") or None)
    actions = [LogInfo(msg="lengan Teensy (arm.port): " + describe_serial(cfg["arm"]["port"]))]
    if get("camera") != "true":
        return actions + [LogInfo(msg="kamera dimatikan (camera:=false): scan memakai LiDAR saja")]
    device, msg = resolve_camera(get("camera_device"), cfg["camera"].get("device_match", "C922"))
    actions.append(LogInfo(msg=msg))
    if device is None:
        return actions
    actions += [
        Node(package="v4l2_camera", executable="v4l2_camera_node", name="v4l2_camera_node",
             parameters=[{"video_device": device,
                          "camera_info_url": camera_info,
                          "camera_frame_id": "camera_optical_frame",
                          "image_size": [640, 480]}],
             remappings=[("image_raw", "/image_raw"), ("camera_info", "/camera_info")],
             output="screen"),
        # lock focus/exposure after the stream is up (same as lidar_camera_fusion):
        # autofocus changes the focal length and breaks the pixel -> mm scale
        TimerAction(period=4.0, actions=[ExecuteProcess(
            cmd=["v4l2-ctl", "-d", device,
                 "--set-ctrl=focus_automatic_continuous=0", "--set-ctrl=white_balance_automatic=0",
                 "--set-ctrl=auto_exposure=1", "--set-ctrl=focus_absolute=0",
                 "--set-ctrl=exposure_time_absolute=500"], output="screen")]),
    ]
    return actions


def generate_launch_description():
    cfg = LaunchConfiguration("config_file")
    common = {"config_file": cfg}
    share = get_package_share_directory("smm_pijat")
    camera_info = "file://" + os.path.join(share, "config", "camera_c922.yaml")
    args = [
        DeclareLaunchArgument("config_file", default_value=""),
        DeclareLaunchArgument("mcu_port", default_value="auto",
                              description="ESP32 gantry; auto = USB-serial yang bukan LiDAR"),
        DeclareLaunchArgument("lidar_port", default_value="auto",
                              description="RPLiDAR A1; auto = port yang menjawab protokol RPLIDAR"),
        DeclareLaunchArgument("camera_device", default_value="auto",
                              description="auto = cari kamera gantry (C922) lewat USB id"),
        DeclareLaunchArgument("scan_mode", default_value="Boost", description="Standard|Express|Boost"),
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("mcu_reset", default_value="true",
                              description="reboot ESP32 lewat USB sebelum agent jalan (firmware gantry "
                                          "hanya menyambung ke agent saat boot)"),
    ]
    actions = [
        OpaqueFunction(function=_ports),
        OpaqueFunction(function=_agent),
        OpaqueFunction(function=_lidar),
        OpaqueFunction(function=_devices, args=[camera_info]),
        Node(package="smm_pijat", executable="scanner", name="smm_scanner",
             parameters=[common], output="screen"),
        Node(package="smm_pijat", executable="massage", name="smm_massage",
             parameters=[common, {"simulate_arm": False}], output="screen"),
        Node(package="smm_pijat", executable="gui", name="smm_gui", output="screen",
             condition=IfCondition(LaunchConfiguration("gui"))),
    ]
    return LaunchDescription(args + actions)
