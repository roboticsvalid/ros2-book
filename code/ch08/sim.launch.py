import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))       # 이 launch 파일이 있는 폴더


def generate_launch_description():
    """factory.sdf 세상을 Gazebo로 열고, my_amr를 내려놓고, 토픽 다리를 놓는다."""
    world = os.path.join(HERE, "factory.sdf")
    gz_args = LaunchConfiguration("gz_args")
    robot_description = ParameterValue(Command(["xacro ", os.path.join(HERE, "my_amr_gz.urdf.xacro")]), value_type=str)
    return LaunchDescription([
        # -r: 바로 시작, -v 2: 로그 적게. 화면 없이 돌리려면 gz_args:="-s -r -v 2 --headless-rendering"
        DeclareLaunchArgument("gz_args", default_value="-r -v 2"),
        # 1. Gazebo 실행 (ros_gz_sim 패키지의 launch 파일을 불러온다)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={"gz_args": [gz_args, " ", world], "on_exit_shutdown": "true"}.items()),
        # 2. URDF를 TF로: 시뮬레이션 시계를 쓴다
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        # 3. robot_description 토픽을 읽어 Gazebo 세상에 로봇을 만든다
        Node(package="ros_gz_sim", executable="create",
             arguments=["-topic", "robot_description", "-name", "my_amr", "-x", "-1.2", "-y", "0.0", "-z", "0.05"]),
        # 4. Gazebo 토픽과 ROS2 토픽을 잇는 다리
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": os.path.join(HERE, "bridge.yaml"), "use_sim_time": True}]),
    ])
