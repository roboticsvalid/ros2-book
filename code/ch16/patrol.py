import math
import csv
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult   # Nav2를 쉽게 부리는 도구

# 점검 지점: 이름, (x, y, 도착 방향(도)). map 기준
POINTS = [
    ("A 선반 앞", (1.45, 1.05, 0.0)),
    ("B 출하장", (3.75, 0.0, -90.0)),
    ("C 검사대", (1.45, -1.15, 180.0)),
    ("홈", (0.0, 0.0, 0.0)),
]
LAPS = 2                 # 몇 바퀴 돌지
CHANGE = 0.15            # 첫 바퀴보다 이만큼 넘게 가까운 물체가 보이면 "이상"으로 기록 (m)


def make_pose(nav, x, y, yaw_deg):
    """map 기준 자세를 PoseStamped로 만들어 돌려준다."""
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


class Patrol:
    """점검 지점을 차례로 돌며, 지점마다 한 바퀴 돌아 주변을 살피고 기록하는 순찰 프로그램."""

    def __init__(self):
        self.nav = BasicNavigator()                       # BasicNavigator도 노드다
        self.nearest = math.inf                           # 점검하는 동안 본 가장 가까운 거리
        self.nav.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.log = []                                     # (바퀴, 지점, 결과, 걸린 초, 가장 가까운 거리)
        self.baseline = {}                                # 지점별 첫 바퀴의 가장 가까운 거리 = "평소 모습"

    def on_scan(self, msg):
        """스캔에서 가장 가까운 거리를 계속 갱신한다 (점검 중에만 의미가 있다)."""
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        if valid:
            self.nearest = min(self.nearest, min(valid))

    def now(self):
        """시뮬레이션 시간(초)을 돌려준다."""
        return self.nav.get_clock().now().nanoseconds / 1e9

    def wait_task(self):
        """지금 맡긴 일(이동 또는 회전)이 끝날 때까지 기다리고 결과를 돌려준다."""
        while not self.nav.isTaskComplete():
            rclpy.spin_once(self.nav, timeout_sec=0.1)    # 스캔 콜백도 이때 돈다
        return self.nav.getResult()

    def inspect(self):
        """제자리에서 한 바퀴 돌며 주변의 가장 가까운 거리를 잰다. (성공 여부, 거리)를 돌려준다."""
        self.nearest = math.inf
        self.nav.spin(spin_dist=2 * math.pi, time_allowance=30)
        ok = self.wait_task() == TaskResult.SUCCEEDED
        return ok, self.nearest

    def run(self):
        """LAPS 바퀴 순찰한다. 이동에 실패한 지점은 건너뛰고 다음 지점으로 간다."""
        for lap in range(1, LAPS + 1):
            for name, (x, y, yaw) in POINTS:
                t0 = self.now()
                self.nav.goToPose(make_pose(self.nav, x, y, yaw))
                if self.wait_task() != TaskResult.SUCCEEDED:
                    self.record(lap, name, "이동 실패, 건너뜀", t0, math.inf)
                    continue
                if name == "홈":                           # 홈에서는 점검하지 않는다
                    self.record(lap, name, "도착", t0, math.inf)
                    continue
                ok, near = self.inspect()
                if not ok:
                    result = "점검 실패"
                elif name not in self.baseline:
                    self.baseline[name] = near                # 처음 본 모습을 평소 모습으로 저장
                    result = "기준 저장"
                elif near < self.baseline[name] - CHANGE:
                    result = "이상: 새 물체"
                else:
                    result = "이상 없음"
                self.record(lap, name, result, t0, near)

    def record(self, lap, name, result, t0, near):
        """결과 한 줄을 화면에 쓰고 기록에 더한다."""
        sec = self.now() - t0
        near_txt = "-" if math.isinf(near) else f"{near:.2f}m"
        print(f"{lap}바퀴 {name:6s} {result:10s} {sec:5.1f}초  가장 가까운 것 {near_txt}", flush=True)
        self.log.append((lap, name, result, round(sec, 1), near_txt))


def main():
    rclpy.init()
    patrol = Patrol()
    patrol.nav.waitUntilNav2Active()                      # amcl과 Nav2가 준비될 때까지 기다린다
    try:
        patrol.run()
    except KeyboardInterrupt:
        patrol.nav.cancelTask()                            # 로봇을 그 자리에 세운다
    finally:
        with open("patrol_log.csv", "w", newline="", encoding="utf-8") as fp:
            csv.writer(fp).writerows([("바퀴", "지점", "결과", "초", "가장 가까운 것")] + patrol.log)
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
