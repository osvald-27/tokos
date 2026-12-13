"""Starts Gazebo, the ROS bridge and the four emulator nodes on simulation time.

Arguments:
  tokos_root  path of the repository (default: environment variable TOKOS_ROOT)
  headless    true runs Gazebo without the window (server only)
  scenario    path of a scenario file for the fault injector (optional)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    from launch.substitutions import LaunchConfiguration

    root = LaunchConfiguration("tokos_root").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    scenario = LaunchConfiguration("scenario").perform(context)
    gz_dir = os.path.join(root, "simulation", "gazebo")

    gz_cmd = ["gz", "sim", "-r", "-v", "3"]
    if headless:
        gz_cmd.append("-s")
    gz_cmd.append(os.path.join(gz_dir, "worlds", "printer_lab.sdf"))

    sim_time = {"use_sim_time": True}
    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(gz_dir, "models")),
        ExecuteProcess(cmd=gz_cmd, output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(gz_dir, "config", "bridge.yaml")}, sim_time]),
        Node(package="printer_plant", executable="plant_node", output="screen", parameters=[sim_time]),
        Node(package="sensor_emulator", executable="sensor_node", output="screen", parameters=[sim_time]),
        Node(package="controller_emulator", executable="controller_node", output="screen", parameters=[sim_time]),
        Node(package="fault_injector", executable="fault_node", output="screen",
             parameters=[{"scenario_file": scenario}, sim_time]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tokos_root", default_value=os.environ.get("TOKOS_ROOT", "")),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("scenario", default_value=""),
        OpaqueFunction(function=_setup),
    ])
