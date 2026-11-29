#!/usr/bin/env python3
"""Put the Devastator base on the Grafana dashboard.

The ESP32 publishes ROS topics, and Prometheus only reads HTTP. This node sits between them on
hyperion: it listens to /battery and /cmd_vel and serves the latest values on :9810/metrics.

    base_battery_volts            traction pack voltage
    base_battery_percent          0 to 100, a rough figure from resting voltage
    base_battery_present          1 while the track power switch is on
    base_battery_age_seconds      time since the last /battery message
    base_cmd_linear_mps           forward speed being commanded now
    base_cmd_angular_radps        turn rate being commanded now
    base_cmd_messages_total       /cmd_vel messages seen

A value that has stopped arriving is not left on the dashboard as if it were current. Battery
figures turn into "no data" five seconds after the last message, and the commanded speeds fall
to zero 0.3 s after the last command, which is when the firmware's dead man cuts the power.

Runs as the `base-exporter` compose service on hyperion.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from prometheus_client import Counter, Gauge, start_http_server
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

PORT = 9810
BATTERY_STALE_S = 5.0   # the firmware publishes once a second
CMD_STALE_S = 0.3       # CMD_TIMEOUT_MS in firmware/esp32-base/src/base_node.cpp


class BaseExporter(Node):
    def __init__(self):
        super().__init__("base_exporter")
        self.volts = math.nan
        self.percent = math.nan
        self.present = 0.0
        self.battery_at = None
        self.linear = 0.0
        self.angular = 0.0
        self.cmd_at = None

        def battery(value):
            return lambda: value() if self.battery_age() < BATTERY_STALE_S else math.nan

        def command(value):
            return lambda: value() if self.cmd_at and time.monotonic() - self.cmd_at < CMD_STALE_S else 0.0

        Gauge("base_battery_volts", "Traction pack voltage").set_function(battery(lambda: self.volts))
        Gauge("base_battery_percent", "Traction pack charge, rough, from resting voltage").set_function(
            battery(lambda: self.percent))
        Gauge("base_battery_present", "1 while the track power switch is on").set_function(
            battery(lambda: self.present))
        Gauge("base_battery_age_seconds", "Seconds since the last /battery message").set_function(self.battery_age)
        Gauge("base_cmd_linear_mps", "Forward speed being commanded").set_function(command(lambda: self.linear))
        Gauge("base_cmd_angular_radps", "Turn rate being commanded").set_function(command(lambda: self.angular))
        self.cmd_total = Counter("base_cmd_messages_total", "/cmd_vel messages seen")

        # Best effort, to match the firmware's publisher and the teleop node.
        self.create_subscription(BatteryState, "battery", self.on_battery, qos_profile_sensor_data)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, qos_profile_sensor_data)
        start_http_server(PORT)
        self.get_logger().info(f"serving /battery and /cmd_vel on :{PORT}/metrics")

    def battery_age(self):
        return time.monotonic() - self.battery_at if self.battery_at else math.inf

    def on_battery(self, msg):
        self.volts = msg.voltage
        self.percent = msg.percentage * 100.0   # the message carries 0 to 1, or NaN when unknown
        self.present = 1.0 if msg.present else 0.0
        self.battery_at = time.monotonic()

    def on_cmd(self, msg):
        self.linear = msg.linear.x
        self.angular = msg.angular.z
        self.cmd_at = time.monotonic()
        self.cmd_total.inc()


def main():
    rclpy.init()
    node = BaseExporter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
