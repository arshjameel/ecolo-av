"""
Frame version 4 on ROS (1 Dec): /vehicle/odom's wheel speed goes into the frames.

The real legacy_uart_bridge (frame_version 4, speed_loop.mode open) on a private ROS domain
on this computer, its serial port a pseudo-terminal this test reads, byte for byte what the
ESP32 would get. A test node publishes /vehicle/odom.

  odom at 20 Hz, 0.4 m/s   -> the frames carry 0.4 m/s
  odom stops (> 0.3 s)     -> the frames carry unknown (NaN): the firmware's lost-speed rule

Each test runs twice (conftest's impl): the Python bridge in this process, and the Rust one
(aav_legacy_rs) as a process.
"""

import fcntl
import os
import random
import time

from conftest import ros_nodes, RustNode
import pytest

try:
    from aav_legacy.legacy_protocol import FRAME_V4_LEN, SYNC, unpack_frame_v4
    from aav_legacy.legacy_uart_bridge import LegacyUartBridge
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='needs ROS 2 and the built workspace')


def frames_in(data):
    """Return the version 4 frames in a byte stream, and the bytes after the last one."""
    frames, at = [], 0
    while True:
        at = data.find(bytes([SYNC]), at)
        if at < 0 or len(data) - at < FRAME_V4_LEN:
            return frames, data[at:] if at >= 0 else b''
        try:
            frames.append(unpack_frame_v4(data[at:at + FRAME_V4_LEN]))
            at += FRAME_V4_LEN
        except ValueError:
            at += 1


class Run:
    """The bridge on a pseudo-terminal and a test node, spun together."""

    def __init__(self, impl):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.master, slave = os.openpty()
        self.slave = slave
        fcntl.fcntl(self.master, fcntl.F_SETFL,
                    fcntl.fcntl(self.master, fcntl.F_GETFL) | os.O_NONBLOCK)
        args = ['--ros-args', '-p', f'legacy_uart_bridge:port:={os.ttyname(slave)}',
                '-p', 'legacy_uart_bridge:frame_version:=4']
        domain = int(os.environ.get('AAV_TEST_DOMAIN') or random.randint(150, 230))
        rclpy.init(args=args, domain_id=domain)
        self.executor = SingleThreadedExecutor()
        if impl == 'rust':
            self.nodes = [RustNode('aav_legacy_rs', 'legacy_uart_bridge', args, domain)]
        else:
            self.nodes = [LegacyUartBridge()]
        self.test = rclpy.create_node('wheel_speed_test')
        self.nodes.append(self.test)
        self.odom = self.test.create_publisher(Odometry, '/vehicle/odom', 10)
        self.buffer = b''
        self.frames = []
        for n in ros_nodes(self.nodes):
            self.executor.add_node(n)

    def read_serial(self):
        try:
            while True:
                chunk = os.read(self.master, 4096)
                if not chunk:
                    break
                self.buffer += chunk
        except BlockingIOError:
            pass
        found, self.buffer = frames_in(self.buffer)
        self.frames.extend(found)

    def spin(self, seconds, speed=None):
        """Spin for this long, sending odom at 20 Hz if `speed`; return the frames written."""
        start = len(self.frames)
        end = time.monotonic() + seconds
        last = 0.0
        while time.monotonic() < end:
            if speed is not None and time.monotonic() - last >= 0.05:
                msg = Odometry()
                msg.twist.twist.linear.x = speed
                self.odom.publish(msg)
                last = time.monotonic()
            self.executor.spin_once(timeout_sec=0.02)
            self.read_serial()
        return self.frames[start:]

    def close(self):
        for n in self.nodes:
            n.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()
        os.close(self.master)
        os.close(self.slave)


@pytest.fixture
def run(impl):
    r = Run(impl)
    yield r
    r.close()


def test_the_wheel_speed_goes_to_the_esp32_and_goes_unknown_when_odom_stops(run):
    # The Rust bridge is a process that must start and find the test node first: wait for
    # 0.4 m/s in the frames, up to 10 s.
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if any(f.wheel_speed is not None for f in run.spin(0.25, speed=0.4)):
            break
    moving = run.spin(1.0, speed=0.4)
    assert len(moving) > 10
    known = [f.wheel_speed for f in moving if f.wheel_speed is not None]
    assert len(known) > 0.8 * len(moving)
    assert known == pytest.approx([0.4] * len(known))
    # No command: stop frames, the speed beside them all the same.
    assert all(not f.armed and f.accel == -1.0 for f in moving)

    run.spin(0.5)                       # odom stops; 0.3 s later it is stale
    quiet = run.spin(1.0)
    assert len(quiet) > 10
    assert all(f.wheel_speed is None for f in quiet)
