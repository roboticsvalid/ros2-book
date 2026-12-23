import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn, SetPen      # 거북이 추가, 펜 설정 서비스 양식


class Spawner(Node):
    """turtlesim에 거북이를 추가하고, 거북이마다 다른 펜 색을 정하는 노드."""

    def __init__(self):
        super().__init__("spawner")
        # create_client(양식, 서비스 이름): 이 서비스를 부를 클라이언트를 만든다
        self.spawn_cli = self.create_client(Spawn, "/spawn")
        # wait_for_service(timeout_sec): 서버가 나타날 때까지 기다린다. 나타나면 True
        while not self.spawn_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("turtlesim을 기다린다...")

    def call(self, client, request):
        """client로 request를 보내고, 응답이 올 때까지 기다려 응답을 돌려준다."""
        future = client.call_async(request)               # 요청 보내기. 답이 들어올 자리를 받는다
        # spin_until_future_complete(노드, future): 답이 올 때까지 노드를 돌리며 기다린다
        rclpy.spin_until_future_complete(self, future)
        return future.result()                            # 받은 응답

    def spawn(self, x, y, name):
        """(x, y)에 name이라는 거북이를 만들고, 만들어진 이름을 돌려준다."""
        req = Spawn.Request()                             # 요청 양식 (모든 칸이 기본값)
        req.x, req.y, req.theta, req.name = x, y, 0.0, name
        res = self.call(self.spawn_cli, req)
        return res.name

    def set_pen(self, name, r, g, b):
        """name 거북이의 펜 색을 (r, g, b)로, 굵기를 4로 정한다."""
        cli = self.create_client(SetPen, f"/{name}/set_pen")   # 거북이마다 서비스 이름이 다르다
        cli.wait_for_service(timeout_sec=3.0)
        req = SetPen.Request()
        req.r, req.g, req.b, req.width, req.off = r, g, b, 4, 0
        self.call(cli, req)


def main():
    rclpy.init()
    node = Spawner()
    colors = {"red_turtle": (255, 80, 80), "green_turtle": (80, 255, 80), "yellow_turtle": (255, 230, 0)}
    for i, (name, rgb) in enumerate(colors.items()):
        made = node.spawn(2.0 + 3.0 * i, 2.0, name)        # 아래쪽에 3칸 간격으로 세운다
        node.set_pen(made, *rgb)
        node.get_logger().info(f"{made}를 만들었다. 펜 색 {rgb}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [spawner]: red_turtle를 만들었다. 펜 색 (255, 80, 80)
# [INFO] [spawner]: green_turtle를 만들었다. 펜 색 (80, 255, 80)
# [INFO] [spawner]: yellow_turtle를 만들었다. 펜 색 (255, 230, 0)
