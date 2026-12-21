import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

XACRO = os.path.expanduser("~/projects/voice_fetch/robot/urdf/burger_omx.urdf.xacro")
WORLD = os.path.expanduser("~/projects/voice_fetch/worlds/apartment.world")
ARM_YAML = os.path.expanduser("~/projects/voice_fetch/arm/config/controllers.yaml")


def generate_launch_description():
    pkg = get_package_share_directory("turtlebot3_sim")
    urdf = subprocess.check_output(["xacro", XACRO]).decode()

    model_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.join(pkg, "models"))
    share_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg))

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
                  parameters=[{"config_file": os.path.expanduser("~/projects/voice_fetch/config/bridge.yaml")}])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--param-file", ARM_YAML])

    controllers = TimerAction(period=10.0, actions=[
        spawner("joint_state_broadcaster"),
        spawner("arm_controller"),
        spawner("gripper_controller"),
    ])
    
    
    home = TimerAction(period=16.0, actions=[
        ExecuteProcess(cmd=[
            "ros2", "topic", "pub", "--once", "/arm_controller/joint_trajectory",
            "trajectory_msgs/msg/JointTrajectory",
            "{joint_names: [joint1, joint2, joint3, joint4], "
            "points: [{positions: [0.0, -1.2, 1.2, 0.8], time_from_start: {sec: 3}}]}"],
            output="screen")])
    
    return LaunchDescription([model_path, share_path, gazebo, rsp, spawn, bridge, controllers, home])

