import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def patrol_pair(ns, waypoints, params):
    """이름공간 ns에 go_to_server와 patrol_client 한 쌍을 만들어 목록으로 돌려준다."""
    return [
        Node(package="turtle_patrol", executable="go_to_server", namespace=ns, parameters=[params]),
        Node(package="turtle_patrol", executable="patrol_client", namespace=ns, output="screen",
             parameters=[params, {"waypoints": waypoints, "loops": 2}]),
    ]


def generate_launch_description():
    """turtlesim 하나에 거북이 두 마리를 두고, 각자 다른 길을 순찰시키는 launch 설명을 돌려준다."""
    params = os.path.join(get_package_share_directory("turtle_patrol"), "config", "patrol.yaml")
    spawn = ExecuteProcess(cmd=["ros2", "service", "call", "/spawn", "turtlesim/srv/Spawn",
                                "{x: 5.5, y: 8.0, theta: 0.0, name: 'turtle2'}"])
    return LaunchDescription([
        Node(package="turtlesim", executable="turtlesim_node", name="sim"),
        TimerAction(period=2.0, actions=[spawn]),                         # 2초 뒤 turtle2 만들기
        TimerAction(period=4.0, actions=                                  # 4초 뒤 순찰 시작
                    patrol_pair("turtle1", [2.0, 2.0, 9.0, 2.0, 9.0, 5.0, 2.0, 5.0], params)
                    + patrol_pair("turtle2", [2.0, 7.0, 9.0, 7.0, 5.5, 10.0], params)),
    ])
