import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    """arm_world를 열고 my_arm을 내려놓은 뒤, 컨트롤러 셋을 차례로 켠다."""
    world = os.path.join(HERE, os.environ.get("ARM_WORLD", "arm_world.sdf"))
    xacro_cmd = Command(["xacro ", os.path.join(HERE, "my_arm_gz.urdf.xacro"),
                         " controllers:=", os.path.join(HERE, "controllers.yaml")])
    robot_description = ParameterValue(xacro_cmd, value_type=str)
    spawn = Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "my_arm"])
    jsb = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"])
    arm = Node(package="controller_manager", executable="spawner", arguments=["arm_controller", "gripper_controller"])
    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value="-r -v 2"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={"gz_args": [LaunchConfiguration("gz_args"), " ", world], "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        spawn,
        # 로봇이 세상에 생긴 뒤(create가 끝난 뒤)에 컨트롤러를 켠다
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                        "/table_cam/image@sensor_msgs/msg/Image[gz.msgs.Image",
                        "/table_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
             parameters=[{"use_sim_time": True}]),
    ])
