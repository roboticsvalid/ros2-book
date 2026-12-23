# 콜백 안에서 서비스를 부르는 방법: 기다리지 않고, 답이 오면 불릴 함수를 등록한다
future = self.spawn_cli.call_async(req)
future.add_done_callback(self.on_spawned)      # 답이 오면 on_spawned(future)가 불린다

def on_spawned(self, future):
    """서비스 응답이 도착하면 불린다."""
    self.get_logger().info(f"만들어진 이름: {future.result().name}")
