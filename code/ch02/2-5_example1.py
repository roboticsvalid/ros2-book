from rclpy.qos import qos_profile_sensor_data           # 센서용 QoS (Best effort, depth 5)
from sensor_msgs.msg import LaserScan

# 노드 __init__ 안에서
self.sub = self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
