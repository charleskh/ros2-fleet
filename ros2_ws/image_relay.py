#!/usr/bin/env python3
"""Republish the annotated camera image as JPEG, for viewing over Wi-Fi.

    /image_annotated (sensor_msgs/Image, bgr8)  ->  /image_annotated/compressed (CompressedImage)

Why: a raw 720p frame is 2.8 MB. Viewing it in Foxglove over Wi-Fi sent about 27 MB a second,
which filled the link, froze the picture and competed with /cmd_vel. The same frame as JPEG is
around 100 kB, so this stream is a few percent of that.

Runs on hyperion beside the camera graph, as the `image-relay` compose service. It reaches the
raw topic over shared memory, so nothing raw crosses the network unless a viewer asks for it.
In Foxglove, point the Image panel at /image_annotated/compressed.

Parameters: max_fps (30, which passes every frame the detector makes), jpeg_quality (70), scale (1.0, for example 0.5 for 640 x 360).
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class ImageRelay(Node):
    def __init__(self):
        super().__init__("image_relay")
        self.max_fps = self.declare_parameter("max_fps", 30.0).value
        self.quality = int(self.declare_parameter("jpeg_quality", 70).value)
        self.scale = float(self.declare_parameter("scale", 1.0).value)
        source = self.declare_parameter("image_topic", "image_annotated").value

        self.last_sent = 0.0
        # Sensor QoS (best effort, keep last) on both sides: it matches the detector's publisher,
        # and a late frame is dropped, not queued.
        self.pub = self.create_publisher(CompressedImage, source + "/compressed", qos_profile_sensor_data)
        self.sub = self.create_subscription(Image, source, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(
            f"{source} -> {source}/compressed, up to {self.max_fps:g} fps, JPEG quality {self.quality}, scale {self.scale:g}")

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_sent < 1.0 / self.max_fps:
            return
        if msg.encoding != "bgr8":
            self.get_logger().warn(f"expected bgr8, got '{msg.encoding}'", throttle_duration_sec=5.0)
            return
        # msg.step is the real row length in bytes and can be padded past width * 3.
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if self.scale != 1.0:
            frame = cv2.resize(frame, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header          # keep the capture time, so latency can still be measured
        out.format = "jpeg"
        out.data = jpeg.tobytes()
        self.pub.publish(out)
        self.last_sent = now


def main():
    rclpy.init()
    node = ImageRelay()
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
