"""Starts Gazebo, the ROS bridge and the emulator/HIL nodes.

Arguments:
  tokos_root  path of the repository (default: environment variable TOKOS_ROOT)
  headless    true runs Gazebo without the window (server only)
  scenario    path of a scenario file for the fault injector (optional)
  hil_port    serial device for a physical UNO (e.g. /dev/ttyACM0). When set,
              replaces controller_emulator with plant_link_node on wall-clock time (ADR-006 update).
  hil_baud    serial baud rate for physical UNO (default: 9600 calibrated rate)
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
    hil_port = LaunchConfiguration("hil_port").perform(context).strip()
    hil_baud = int(LaunchConfiguration("hil_baud").perform(context))
    gz_dir = os.path.join(root, "simulation", "gazebo")

    gz_cmd = ["gz", "sim", "-r", "-v", "3"]
    if headless:
        gz_cmd.append("-s")
    gz_cmd.append(os.path.join(gz_dir, "worlds", "printer_lab.sdf"))

    use_sim = (hil_port == "")
    time_param = {"use_sim_time": use_sim}

    nodes = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(gz_dir, "models")),
        ExecuteProcess(cmd=gz_cmd, output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(gz_dir, "config", "bridge.yaml")}, time_param]),
        Node(package="printer_plant", executable="plant_node", output="screen", parameters=[time_param]),
        Node(package="sensor_emulator", executable="sensor_node", output="screen", parameters=[time_param]),
        Node(package="fault_injector", executable="fault_node", output="screen",
             parameters=[{"scenario_file": scenario}, time_param]),
    ]

    if hil_port:
        nodes.append(
            Node(package="controller_emulator", executable="plant_link_node", output="screen",
                 parameters=[{"serial_port": hil_port, "baud_rate": hil_baud}, time_param])
        )
    else:
        nodes.append(
            Node(package="controller_emulator", executable="controller_node", output="screen",
                 parameters=[time_param])
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tokos_root", default_value=os.environ.get("TOKOS_ROOT", "")),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("scenario", default_value=""),
        DeclareLaunchArgument("hil_port", default_value=""),
        DeclareLaunchArgument("hil_baud", default_value="9600"),
        OpaqueFunction(function=_setup),
    ])
