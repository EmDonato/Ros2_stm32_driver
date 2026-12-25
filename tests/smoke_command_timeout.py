"""Check actual velocity frames on a pseudo-terminal in an isolated ROS domain."""
import functools
import operator
import os
import pty
import select
import signal
import struct
import subprocess
import time

import rclpy
from geometry_msgs.msg import TwistStamped


def main():
    master, slave = pty.openpty()
    process = subprocess.Popen([
        "/ws/install/lib/stm32_driver/stm32_driver_node", "--ros-args",
        "--params-file", "/ws/config/params.yaml", "-p", "port:=" + os.ttyname(slave),
        "-r", "/cmd_vel:=/test_input", "-r", "/cmd_vel/accepted:=/test_output",
    ])
    rclpy.init()
    node = rclpy.create_node("serial_timeout_test")
    publisher = node.create_publisher(TwistStamped, "/test_input", 1)
    buf = bytearray()

    def frames(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert process.poll() is None
            if select.select([master], [], [], max(0, deadline - time.monotonic()))[0]:
                buf.extend(os.read(master, 4096))
            while len(buf) >= 5 and len(buf) >= 5 + buf[3]:
                size = 5 + buf[3]
                packet = buf[:size]
                del buf[:size]
                assert packet[:2] == b"\xaa\x55"
                assert functools.reduce(operator.xor, packet) == 0
                if packet[2] == 3:
                    yield time.monotonic(), struct.unpack("<ff", packet[4:-1])

    try:
        until = time.monotonic() + 10
        while not publisher.get_subscription_count():
            assert process.poll() is None and time.monotonic() < until
            rclpy.spin_once(node, timeout_sec=0.05)
        zero = (0.0, 0.0)
        assert all(v == zero for _, v in frames(0.2))
        msg = TwistStamped()
        msg.twist.linear.x, msg.twist.angular.z = 0.125, -0.5
        msg.header.stamp = node.get_clock().now().to_msg()
        start = time.monotonic()
        publisher.publish(msg)
        samples = list(frames(0.2))
        publisher.publish(msg)  # A duplicate must not extend the deadline.
        samples.extend(frames(0.4))
        assert 21 <= len(samples) <= 27, len(samples)
        moving = [t for t, v in samples if v != zero]
        assert moving and all(v in (zero, (0.125, -0.5)) for _, v in samples)
        stopped = next(t for t, v in samples if t > moving[-1] and v == zero)
        assert 0.28 <= stopped - start <= 0.36, stopped - start
        publisher.publish(msg)
        stale = list(frames(0.15))
        assert stale and all(v == zero for _, v in stale)
        print(f"PASS: {len(samples)} frames in 600 ms, zero after {stopped-start:.3f} s")
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main()
