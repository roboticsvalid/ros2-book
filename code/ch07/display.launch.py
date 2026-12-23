from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """model 인자로 받은 URDF(또는 xacro)를 robot_state_publisher, 관절 조절 창, RViz로 띄운다."""
    model = LaunchConfiguration("model")
    gui = LaunchConfiguration("gui")
    # Command(["xacro ", 파일]): 실행할 때 xacro로 파일을 읽어 URDF 글자로 바꾼다 (.urdf도 그대로 통과)
    robot_description = ParameterValue(Command(["xacro ", model]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", description="URDF 또는 xacro 파일 경로"),
        DeclareLaunchArgument("gui", default_value="true", description="관절 조절 창을 띄울지"),
        DeclareLaunchArgument("rviz", default_value="true", description="RViz를 띄울지"),
        # URDF를 읽고, /joint_states를 받아 모든 부품의 TF를 보낸다
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        # 관절 각도를 슬라이더로 정해 /joint_states로 보낸다 (창이 뜬다)
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui)),
        # 창 없이 모든 관절을 0으로 보낸다
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
