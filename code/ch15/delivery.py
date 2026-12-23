import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from nav_goal import GoalSender                       # 이 장 앞에서 만든 목표 보내기 노드

# 장소 이름: (x, y, 도착했을 때 바라볼 방향(도)). 지도(map) 기준 좌표
STATIONS = {
    "검사대": (1.45, -0.05, -90.0),
    "출하장": (3.8, 1.0, 90.0),
    "대기": (0.0, 0.0, 0.0),
}
ORDER = ["검사대", "출하장", "대기"]                    # 들를 순서


def sim_seconds(node):
    """노드의 시계(시뮬레이션 시간)를 초로 돌려준다."""
    return node.get_clock().now().nanoseconds / 1e9


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GoalSender()
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.WARN)   # 가는 중 로그는 끄고 결과만 본다
    try:
        t_all = sim_seconds(node)
        for name in ORDER:
            t0 = sim_seconds(node)
            status = node.go(*STATIONS[name])
            ok = status == 4
            print(f"{name:4s} {'도착' if ok else '실패'}  {sim_seconds(node) - t0:5.1f}초", flush=True)
            if not ok:
                print("작업을 멈춘다. 사람이 확인해야 한다", flush=True)
                break
        print(f"전체 {sim_seconds(node) - t_all:.1f}초", flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.cancel()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
