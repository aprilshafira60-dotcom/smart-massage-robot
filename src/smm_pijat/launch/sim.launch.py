"""Whole system without hardware: simulated gantry, LiDAR, camera and AR4.

    ros2 launch smm_pijat sim.launch.py
    ros2 launch smm_pijat sim.launch.py gui:=false rviz:=true head_x_mm:=1700

The synthetic patient lies prone with the head toward +X (head_x_mm). Scan,
place templates and run the massage exactly as on the real machine; the arm
simulator answers like the Teensy (firmware 6.7.2-massage).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = LaunchConfiguration("config_file")
    common = {"config_file": cfg}
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value="",
                              description="hardware.yaml (kosong = yang terpasang)"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("head_x_mm", default_value="1800.0",
                              description="posisi ujung kepala pasien simulasi"),
        DeclareLaunchArgument("sim_time_scale", default_value="0.3",
                              description="lengan simulasi: 1.0 = kecepatan nyata"),

        Node(package="smm_pijat", executable="sim_gantry", name="smm_sim_gantry",
             parameters=[common], output="screen"),
        Node(package="smm_pijat", executable="sim_sensors", name="smm_sim_sensors",
             parameters=[common, {"head_x_mm": LaunchConfiguration("head_x_mm")}], output="screen"),
        Node(package="smm_pijat", executable="scanner", name="smm_scanner",
             parameters=[common], output="screen"),
        Node(package="smm_pijat", executable="massage", name="smm_massage",
             parameters=[common, {"simulate_arm": True,
                                  "sim_time_scale": LaunchConfiguration("sim_time_scale")}],
             output="screen"),
        Node(package="smm_pijat", executable="gui", name="smm_gui", output="screen",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="rviz2", executable="rviz2", name="rviz2", arguments=["-f", "base_link"],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
