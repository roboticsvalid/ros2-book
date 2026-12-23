import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from std_srvs.srv import SetBool             # 요청: data(bool) / 응답: success(bool), message(str)


class Conveyor(Node):
    """/conveyor/enable 서비스로 켜고 끈다. 켜져 있으면 1초마다 제품 수를 센다."""

    def __init__(self):
        super().__init__("conveyor")
        self.running = False
        self.count = 0
        # create_service(양식, 이름, 콜백): 요청이 오면 콜백(요청, 응답)을 부르는 서버를 만든다
        self.srv = self.create_service(SetBool, "/conveyor/enable", self.on_enable)
        self.timer = self.create_timer(1.0, self.on_timer)
        self.get_logger().info("컨베이어 대기 중 (꺼짐)")

    def on_enable(self, request, response):
        """request.data가 True면 켜고 False면 끈다. response를 채워 돌려준다."""
        if request.data == self.running:              # 이미 그 상태면 굳이 바꾸지 않는다
            response.success = False
            response.message = "이미 " + ("켜져" if self.running else "꺼져") + " 있다"
        else:
            self.running = request.data
            response.success = True
            response.message = "켰다" if self.running else f"껐다. 지금까지 {self.count}개"
        self.get_logger().info(f"요청 {request.data} -> {response.message}")
        return response                                # 응답을 꼭 돌려줘야 한다

    def on_timer(self):
        """켜져 있으면 1초마다 제품 하나를 센다."""
        if self.running:
            self.count += 1
            self.get_logger().info(f"제품 {self.count}번 통과")


def main():
    rclpy.init()
    node = Conveyor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [conveyor]: 컨베이어 대기 중 (꺼짐)
# [INFO] [conveyor]: 요청 True -> 켰다
# [INFO] [conveyor]: 제품 1번 통과
# [INFO] [conveyor]: 제품 2번 통과
# [INFO] [conveyor]: 제품 3번 통과
# [INFO] [conveyor]: 제품 4번 통과
# [INFO] [conveyor]: 제품 5번 통과
# [INFO] [conveyor]: 요청 False -> 껐다. 지금까지 5개
# [INFO] [conveyor]: 요청 False -> 이미 꺼져 있다
