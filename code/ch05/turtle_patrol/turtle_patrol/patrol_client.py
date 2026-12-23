import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.action import ActionClient
from factory_interfaces.action import GoTo
from factory_interfaces.msg import InspectionResult


class PatrolClient(Node):
    """waypoints 파라미터의 지점들을 go_to 액션으로 차례로 돌고, 도착할 때마다 점검 결과를 올린다."""

    def __init__(self):
        super().__init__("patrol_client")
        # 지점 목록은 [x1, y1, x2, y2, ...] 한 줄로 받는다 (파라미터는 2차원 목록을 못 받는다)
        self.declare_parameter("waypoints", [2.0, 2.0, 9.0, 2.0, 9.0, 9.0, 2.0, 9.0])
        self.declare_parameter("loops", 1)
        self.client = ActionClient(self, GoTo, "go_to")
        self.pub = self.create_publisher(InspectionResult, "inspection", 10)

    def go(self, x, y):
        """(x, y)로 가는 목표를 보내고 끝날 때까지 기다린다. 결과(GoTo.Result)를 돌려준다. 거절되면 None."""
        f = self.client.send_goal_async(GoTo.Goal(x=x, y=y))
        rclpy.spin_until_future_complete(self, f)
        if not f.result().accepted:
            return None
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        return rf.result().result

    def run(self):
        """모든 지점을 loops번 돈다."""
        self.client.wait_for_server()
        w = self.get_parameter("waypoints").value
        points = list(zip(w[0::2], w[1::2]))               # [x1,y1,x2,y2] -> [(x1,y1), (x2,y2)]
        n = 0
        for lap in range(self.get_parameter("loops").value):
            for x, y in points:
                res = self.go(x, y)
                if res is None or not res.success:
                    self.get_logger().error(f"({x}, {y})에 가지 못했다")
                    return
                n += 1
                self.pub.publish(InspectionResult(part_id=f"P-{n:03d}", ok=True, score=1.0))
                self.get_logger().info(f"{lap + 1}바퀴 ({x:g}, {y:g}) 도착 {res.elapsed:.1f}초, 점검 P-{n:03d} 올림")
        self.get_logger().info(f"순찰 끝: 지점 {n}곳")


def main():
    rclpy.init()
    node = PatrolClient()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):          # 순찰 도중 Ctrl+C
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
