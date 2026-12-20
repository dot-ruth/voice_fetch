import subprocess
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

XACRO = os.path.expanduser("~/projects/voice_fetch/arm/urdf/omx_sim.urdf.xacro")


def generate_launch_description():
    urdf = subprocess.check_output(["xacro", XACRO, "use_sim:=true"]).decode()

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-r empty.sdf"}.items())

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": urdf, "use_sim_time": True}])

    spawn = Node(package="ros_gz_sim", executable="create",
                 arguments=["-topic", "robot_description", "-name", "omx", "-z", "0.05"])

    clock = Node(package="ros_gz_bridge", executable="parameter_bridge",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    
    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--param-file", os.path.expanduser("~/projects/voice_fetch/arm/config/controllers.yaml")])

    controllers = TimerAction(period=8.0, actions=[
        spawner("joint_state_broadcaster"),
        spawner("arm_controller"),
        spawner("gripper_controller"),
    ])

    return LaunchDescription([gz, rsp, clock, spawn, controllers])
