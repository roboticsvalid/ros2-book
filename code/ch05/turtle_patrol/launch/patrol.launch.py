import os
from ament_index_python.packages import get_package_share_directory   # 설치된 패키지 폴더를 찾는다
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """turtlesim, go_to 서버, 순찰 클라이언트를 한꺼번에 띄우는 launch 설명을 돌려준다."""
    params = os.path.join(get_package_share_directory("turtle_patrol"), "config", "patrol.yaml")
    loops = LaunchConfiguration("loops")                 # 실행할 때 loops:=3 처럼 바꿀 수 있는 값
    return LaunchDescription([
        DeclareLaunchArgument("loops", default_value="2", description="순찰 바퀴 수"),
        Node(package="turtlesim", executable="turtlesim_node", name="sim",
             parameters=[{"background_r": 30, "background_g": 60, "background_b": 90}]),
        Node(package="turtle_patrol", executable="go_to_server", namespace="turtle1",
             parameters=[params]),
        Node(package="turtle_patrol", executable="patrol_client", namespace="turtle1",
             parameters=[params, {"loops": loops}], output="screen"),
    ])
