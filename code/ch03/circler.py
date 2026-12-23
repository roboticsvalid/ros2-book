import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rcl_interfaces.msg import SetParametersResult   # 파라미터 변경 결과 양식
from geometry_msgs.msg import Twist


class Circler(Node):
    """speed(직진 속도)와 radius(원 반지름) 파라미터로 원을 그린다. 실행 중에 바꿔도 바로 따른다."""

    def __init__(self):
        super().__init__("circler")
        # declare_parameter(이름, 기본값): 이 노드가 쓸 파라미터를 알린다. 기본값으로 형식(실수)이 정해진다
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("radius", 2.0)
        # add_on_set_parameters_callback(함수): 누가 파라미터를 바꾸려 할 때 불릴 함수를 등록한다
        self.add_on_set_parameters_callback(self.on_params)
        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.timer = self.create_timer(0.1, self.on_timer)
        self.report()

    def report(self):
        """지금 파라미터 값을 로그로 남긴다."""
        s = self.get_parameter("speed").value          # get_parameter(이름).value: 지금 값
        r = self.get_parameter("radius").value
        self.get_logger().info(f"speed={s}, radius={r}, 회전 속도={s / r:.2f} rad/s")

    def on_params(self, params):
        """바꾸려는 파라미터 목록(params)을 받아 검사하고, 받아들일지 결과를 돌려준다."""
        for p in params:
            if p.name == "radius" and p.value <= 0.1:
                return SetParametersResult(successful=False, reason="radius는 0.1보다 커야 한다")
            if p.name == "speed" and not (0.0 <= p.value <= 3.0):
                return SetParametersResult(successful=False, reason="speed는 0~3 사이")
        self.get_logger().info("설정이 바뀐다: " + ", ".join(f"{p.name}={p.value}" for p in params))
        return SetParametersResult(successful=True)

    def on_timer(self):
        """0.1초마다 지금 파라미터로 속도를 계산해 보낸다. 원 운동: 회전 속도 = 직진 속도 / 반지름."""
        s = self.get_parameter("speed").value
        r = self.get_parameter("radius").value
        cmd = Twist()
        cmd.linear.x = s
        cmd.angular.z = s / r
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Circler()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [circler]: speed=1.0, radius=2.0, 회전 속도=0.50 rad/s
# [INFO] [circler]: 설정이 바뀐다: radius=1.0
