#!/usr/bin/env python3
"""Put the Devastator base on the Grafana dashboard.

The ESP32 publishes ROS topics, and Prometheus only reads HTTP. This node sits between them on
hyperion: it listens to the two battery topics and /cmd_vel, and serves the latest values on
:9810/metrics. Battery figures carry a pack label, "traction" or "compute".

    base_battery_volts            pack voltage
    base_battery_cell_volts       pack voltage divided by its cell count, so both packs share limits
    base_battery_percent          0 to 100, a rough figure from resting voltage
    base_battery_present          1 while the pack is switched on and its sense wire is connected
    base_battery_age_seconds      time since the pack's last message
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
# pack label -> (topic, cells). The cell counts mirror `packs` in firmware/esp32-base/src/base_node.cpp.
PACKS = {"traction": ("battery/traction", 2), "compute": ("battery/compute", 4)}
CMD_STALE_S = 0.3       # CMD_TIMEOUT_MS in firmware/esp32-base/src/base_node.cpp


class Pack:
    def __init__(self, cells):
        self.cells = cells
        self.volts = math.nan
        self.percent = math.nan
        self.present = 0.0
        self.at = None

    def age(self):
        return time.monotonic() - self.at if self.at else math.inf

    def fresh(self, value):
        """The value while messages are arriving, and "no data" once they have stopped."""
        return lambda: value() if self.age() < BATTERY_STALE_S else math.nan

    def on_message(self, msg):
        self.volts = msg.voltage
        self.percent = msg.percentage * 100.0   # the message carries 0 to 1, or NaN when unknown
        self.present = 1.0 if msg.present else 0.0
        self.at = time.monotonic()


class BaseExporter(Node):
    def __init__(self):
        super().__init__("base_exporter")
        self.linear = 0.0
        self.angular = 0.0
        self.cmd_at = None

        volts = Gauge("base_battery_volts", "Pack voltage", ["pack"])
        cell = Gauge("base_battery_cell_volts", "Pack voltage per cell", ["pack"])
        percent = Gauge("base_battery_percent", "Pack charge, rough, from resting voltage", ["pack"])
        present = Gauge("base_battery_present", "1 while the pack is switched on and wired", ["pack"])
        age = Gauge("base_battery_age_seconds", "Seconds since the pack's last message", ["pack"])
        self.packs = {}
        for name, (topic, cells) in PACKS.items():
            pack = self.packs[name] = Pack(cells)
            volts.labels(pack=name).set_function(pack.fresh(lambda p=pack: p.volts))
            cell.labels(pack=name).set_function(pack.fresh(lambda p=pack: p.volts / p.cells))
            percent.labels(pack=name).set_function(pack.fresh(lambda p=pack: p.percent))
            present.labels(pack=name).set_function(pack.fresh(lambda p=pack: p.present))
            age.labels(pack=name).set_function(pack.age)
            # Best effort, to match the firmware's publisher.
            self.create_subscription(BatteryState, topic, pack.on_message, qos_profile_sensor_data)

        def command(value):
            return lambda: value() if self.cmd_at and time.monotonic() - self.cmd_at < CMD_STALE_S else 0.0

        Gauge("base_cmd_linear_mps", "Forward speed being commanded").set_function(command(lambda: self.linear))
        Gauge("base_cmd_angular_radps", "Turn rate being commanded").set_function(command(lambda: self.angular))
        self.cmd_total = Counter("base_cmd_messages_total", "/cmd_vel messages seen")
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, qos_profile_sensor_data)

        start_http_server(PORT)
        self.get_logger().info(f"serving both battery packs and /cmd_vel on :{PORT}/metrics")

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
