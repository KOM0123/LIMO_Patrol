#!/usr/bin/env python3
"""Run on the Jetson: publish tegrastats cpu@ temperature over ROS2."""
import math
import re
import shutil
import subprocess
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature


CPU_PATTERN = re.compile(r'(?:^|\s)cpu@(-?\d+(?:\.\d+)?)C(?:\s|$)')


def parse_cpu_temperature(line):
    match = CPU_PATTERN.search(line)
    if match:
        value = float(match.group(1))
        if math.isfinite(value) and -40 <= value <= 150:
            return value
    return None


class CpuTemperature(Node):
    def __init__(self):
        super().__init__('jetson_cpu_temperature')
        executable = shutil.which('tegrastats')
        if not executable:
            raise RuntimeError('tegrastats not found; run this program on the LIMO Jetson')
        self.publisher = self.create_publisher(Temperature, '/jetson/cpu_temperature', 10)
        self.process = subprocess.Popen([executable], stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.reader = threading.Thread(target=self.read_stats, daemon=True)
        self.reader.start()
        self.get_logger().info('Publishing CPU temperature on /jetson/cpu_temperature')

    def read_stats(self):
        for line in self.process.stdout:
            value = parse_cpu_temperature(line)
            if value is None:
                continue
            msg = Temperature()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'jetson_cpu'
            msg.temperature = value
            self.publisher.publish(msg)
        if rclpy.ok():
            self.get_logger().error('tegrastats stopped; restart this program to resume temperature updates')

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reader.join(timeout=2)
        self.process.stdout.close()


if __name__ == '__main__':
    rclpy.init()
    node = None
    try:
        node = CpuTemperature()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
