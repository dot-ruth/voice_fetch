import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

XACRO = os.path.expanduser("~/projects/voice_fetch/robot/urdf/burger.urdf.xacro")
WORLD = os.path.expanduser("~/projects/voice_fetch/worlds/apartment.world")


def generate_launch_description():
    pkg = get_package_share_directory("turtlebot3_sim")
    urdf = subprocess.check_output(["xacro", XACRO]).decode()

    model_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.join(pkg, "models"))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": WORLD + " -r"}.items())

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf, "use_sim_time": True}],
               output="screen")

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-name", "burger", "-topic", "robot_description",
                            "-x", "-1.5", "-y", "-1.5", "-z", "0.01"])

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml")}])

    share_path = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg))
    return LaunchDescription([model_path, share_path, gazebo, rsp, spawn, bridge])
