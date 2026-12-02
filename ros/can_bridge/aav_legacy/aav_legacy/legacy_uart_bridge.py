"""
legacy_uart_bridge: drive the ESP32 from ego's commands, and relay the Orin's heartbeat.

Interim backend until the CAN spine exists. Runs on the computer wired to
the ESP32's UART (today the Motor Pi, /dev/ttyAMA0).

Subscribes  control/car/actuator_cmd  ackermann_msgs/AckermannDriveStamped: ego's command,
                              from the output mux (aav_io_mux, target car), which sends it
                              only while every source is REAL. Never /ego/actuator_cmd
            control/car/heartbeat     aav_interfaces/Heartbeat: the output mux's counter, one
                              per command passed on (TODO 50)
            safety/estop      std_msgs/Bool (true: full brake now, until false)
            drivers/buttons/steering_calibration  aav_interfaces/SteeringCalibration: a
                              person on the hardware panel asks for the steering
                              actuator limp or jogged (10 Hz while held; dropped after
                              0.5 s). Passed on only as uart_relay's rules allow:
                              steering_calibration stands or bench, frame_version 3 or 4, a
                              fresh uplink, no e-stop, ego not driving, the car still
            vehicle/odom      nav_msgs/Odometry, only with speed_loop.mode pi or frame_version
                              4: the wheel speed (twist.linear.x) the loop closes on, and
                              version 4 sends on to the ESP32. Older than
                              speed_loop.odom_timeout: feed-forward alone, and unknown (NaN)
                              in the frame
Publishes   system/source     aav_interfaces/DataSource, latched: the actuators are REAL
            safety/legacy_uart_bridge/lock  std_msgs/Bool, latched and again at 5 Hz:
                              true with frame_version 1 (no firmware timeout), so
                              twist_mux's no_timeout lock (priority 60) holds every program
                              and only people and the actuator tests drive; false with 2
            control/car/link_frame  aav_interfaces/LinkFrame, a sample at link_frame_rate_hz
                              (default 10; 0: off), every frame version: what really
                              went out, decoded from the bytes written, with counts of
                              every frame written and every failed write (link_report;
                              tools/link_check.py compares them with the ESP32's)
            and, only with uplink true (the ESP32's uplink frames on its TX1; TODO 50, 48):
            vehicle/status    aav_interfaces/VehicleStatus, 10 Hz: mode, armed, e-stop, faults
            vehicle/steering  aav_interfaces/ActuatorState: ego's angle, the Jrk's position
            vehicle/brake     aav_interfaces/ActuatorState: the ESP32's brake, the Jrk's
            vehicle/throttle  aav_interfaces/ActuatorState: the uplink's throttle_out, before
                              the firmware's ramp; measured NaN, no sensor reads it
            vehicle/rc        aav_interfaces/RcSticks: the RC's mode switch and sticks
                              (rc_driver turns them into /drivers/rc/cmd_vel)
            vehicle/steering_actuator/raw, vehicle/brake_actuator/raw
                              aav_interfaces/ActuatorRaw, 50 Hz: each Jrk's position in
                              counts, not converted, and the firmware's steering
                              calibration state (a version 2 uplink: valid false)
            vehicle/steering_actuator/calibration  std_msgs/String: one line, on each
                              change and at 2 Hz: what the calibration does, and why
            vehicle/esp32/uplink_health  aav_interfaces/UplinkHealth, 1 Hz: fresh, and the
                              frames, lost and bad the uplink reader has counted
Reads       uplink frames on the same serial port (uplink_reader, legacy_protocol), with
            uplink true. Off by default: GPIO17 to the Pi's RX is the hardware lead's to
            confirm, and the firmware needs --features uplink
Writes      frames at rate_hz on the serial port (uart_relay, legacy_protocol):
            frame_version 4   24 bytes: version 3, and the wheel speed from vehicle/odom
                              (NaN when stale), for the Rust firmware's overspeed and
                              lost-speed rules (1 Dec)
            frame_version 3   20 bytes: version 2, and the steering calibration's mode
                              (limp, jog to a target): for the Rust firmware of 1 Nov on
            frame_version 2   17 bytes, with the Orin's counter, armed and e-stop flags and
                              a CRC-8: for the Rust ESP32 firmware, which brakes when the
                              counter hasn't changed for 100 ms
            frame_version 1   the 2025-26 13-byte frame, for the C++ firmware on the car
                              today: no counter, and that firmware has no timeout

port is a device (/dev/ttyAMA0) or any pyserial URL: in Ravensim, socket://127.0.0.1:<n> to
sim_esp32, the C++ firmware's stand-in (sim.launch.py esp32:=true). If it won't open,
the bridge says so and tries again every second, rather than dying: no frames go out
until it opens, and the ESP32 keeps (or, from boot, holds) its brake. source (real, the
default; sim in Ravensim) is what it announces on system/source.

speed_loop.mode picks how ego's speed becomes throttle and brake: open (the default, as the
2025-26 team drove: speed / full_throttle_speed, the brake only standing still) or pi
(speed_control: feed-forward from ego's speed profile plus PI on the wheel speed, out as
throttle or brake; docs/designs/2026-10-27_control-plan.md, step 1). Its gains are
speed_loop.kp and the rest of SpeedControlConfig; the car model's numbers come from
vehicle.yaml's actuators: through legacy.launch.py. adaptive_brake (false; pi only, TODO
258) puts the adaptive brake (aav_description adaptive_brake.py, the sim's) between the pi
loop and the brake: harder when the car slows less than the model, never above
brake.safe_max; the stops (stale, e-stop) never pass through it. adaptive_brake.* and
brake.* come from vehicle.yaml through legacy.launch.py.

speed_loop.on_stands (false; the only live parameter, pi only): the wheels are off the
ground, so the pi loop inverts the free wheels' model (speed_loop.stands_gain times the
car's push, vehicle.yaml mass / free_wheel_mass). Nothing on the car senses it: a person
says so, and actuator-test --stands and car-test --stands set it for their run and put it
back after. Left true on the ground, the car gets too little throttle, never too much.

The bridge only relays the counter, never makes one: when ego or the output mux go quiet
it keeps sending its stale-stop frames (brake, no throttle), with the last counter
unchanged. If the command goes stale (cmd_timeout) or /safety/estop is true, it sends
brake frames. With frame_version 1 it can't protect against its own crash, because the
C++ firmware has no timeout: so it locks the programs out (uart_relay.programs_locked).
allow_programs_without_timeout (default false) lifts that lock, for a supervised stand
only (wheels off the ground, a person at the e-stop).
"""

import signal

from aav_description.adaptive_brake import AdaptiveBrake, BrakeLimits
from aav_description.car_model import ActuatorConfig
from aav_interfaces.msg import (ActuatorRaw, ActuatorState, DataSource, Heartbeat, LinkFrame,
                                RcSticks, SensorSource, SteeringCalibration, UplinkHealth,
                                VehicleStatus)
from aav_legacy import uplink_reader as ur
from aav_legacy.legacy_protocol import LegacyMapping
from aav_legacy.link_report import LinkReport
from aav_legacy.speed_control import SpeedControl, SpeedControlConfig
from aav_legacy.uart_relay import ADAPTIVE_CAR, programs_locked, Relay
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import serial
from std_msgs.msg import Bool, String

READ_CHUNK = 4096   # bytes read at most each 10 ms; the uplink brings about 20 (50 Hz x 40)


class LegacyUartBridge(Node):

    def __init__(self):
        super().__init__('legacy_uart_bridge')
        self.port = self.declare_parameter('port', '/dev/ttyAMA0').value
        self.baud = self.declare_parameter('baud', 115200).value
        source = self.declare_parameter('source', 'real').value
        if source not in ('real', 'sim'):
            raise ValueError(f"source {source!r}: use real, or sim (Gazebo's stand-in)")
        kind = SensorSource.REAL if source == 'real' else SensorSource.SIM
        rate = self.declare_parameter('rate_hz', 50.0).value
        timeout = self.declare_parameter('cmd_timeout', 0.3).value
        version = self.declare_parameter('frame_version', 2).value
        self.uplink = self.declare_parameter('uplink', False).value
        allow = self.declare_parameter('allow_programs_without_timeout', False).value
        uplink_timeout = self.declare_parameter('uplink_timeout', 0.2).value
        # Where the steering calibration may run (uart_relay.CAL_WHERE): none, stands or
        # bench. The hardware lead's to set; none by default.
        calibration = self.declare_parameter('steering_calibration', 'none').value
        defaults = LegacyMapping()
        mapping = LegacyMapping(**{
            k: self.declare_parameter(k, v).value for k, v in vars(defaults).items()})
        mode = self.declare_parameter('speed_loop.mode', 'open').value
        if mode not in ('open', 'pi'):
            raise ValueError(f'speed_loop.mode {mode!r}: use open (the 2025-26 mapping) or pi')
        odom_timeout = self.declare_parameter('speed_loop.odom_timeout', 0.3).value
        loop = None
        if mode == 'pi':
            loop = SpeedControl(SpeedControlConfig(**{
                k: float(self.declare_parameter(f'speed_loop.{k}', float(v)).value)
                for k, v in vars(SpeedControlConfig()).items()}))
        self.declare_parameter('speed_loop.on_stands', False)
        if loop and not loop.cfg.stands_gain > 0.0:
            raise ValueError(f'speed_loop.stands_gain {loop.cfg.stands_gain}: above 0 '
                             '(vehicle.yaml mass / free_wheel_mass)')
        self.relay = Relay(mapping, timeout, version, loop, odom_timeout, calibration,
                           adaptive_brake=self.adaptive_brake(loop))
        self.relay.uplink_timeout = uplink_timeout
        if calibration != 'none':
            self.get_logger().warning(
                f'steering_calibration {calibration}: the hardware panel may make the steering '
                'actuator limp or jog it. Only with the hardware lead, the car on stands or '
                'the ESP32 on the bench')
        if loop or version == 4:
            self.create_subscription(Odometry, 'vehicle/odom', self.on_odom, 10)
        if loop:
            self.get_logger().info(f'speed_loop.mode pi: closed on /vehicle/odom, {loop.cfg}')
        if version == 4:
            self.get_logger().info(
                'frame_version 4: sending the wheel speed from /vehicle/odom to the ESP32 '
                f'(unknown when older than {odom_timeout} s)')
        self.link = LinkReport(self.declare_parameter('link_frame_rate_hz', 10.0).value)
        self.link_pub = self.create_publisher(LinkFrame, 'control/car/link_frame', 10)
        self.serial = None
        self.last_open = None
        self.open_port()
        self.create_subscription(AckermannDriveStamped, 'control/car/actuator_cmd',
                                 self.on_cmd, 10)
        self.create_subscription(Heartbeat, 'control/car/heartbeat', self.on_heartbeat, 10)
        self.create_subscription(Bool, 'safety/estop', self.on_estop, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.reader = ur.UplinkReader(uplink_timeout)
        self.last_status = None
        self.uplink_was_fresh = False
        if self.uplink:
            self.status_pub = self.create_publisher(VehicleStatus, 'vehicle/status', 10)
            self.steering_pub = self.create_publisher(ActuatorState, 'vehicle/steering', 10)
            self.throttle_pub = self.create_publisher(ActuatorState, 'vehicle/throttle', 10)
            self.brake_pub = self.create_publisher(ActuatorState, 'vehicle/brake', 10)
            self.health_pub = self.create_publisher(UplinkHealth, 'vehicle/esp32/uplink_health',
                                                    10)
            self.create_timer(1.0, self.publish_health)
            self.rc_pub = self.create_publisher(RcSticks, 'vehicle/rc', 10)
            self.raw_pubs = (
                self.create_publisher(ActuatorRaw, 'vehicle/steering_actuator/raw', 10),
                self.create_publisher(ActuatorRaw, 'vehicle/brake_actuator/raw', 10))
            self.cal_pub = self.create_publisher(String, 'vehicle/steering_actuator/calibration',
                                                 10)
            self.cal_line = None
            self.cal_said = None
            self.create_subscription(SteeringCalibration, 'drivers/buttons/steering_calibration',
                                     self.on_calibration, 10)
            self.create_timer(0.01, self.read_uplink)
        # Say once, latched, that this drives the real car (/system/source).
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.source_pub = self.create_publisher(DataSource, 'system/source', latched)
        announcement = DataSource(announcer=self.get_name())
        announcement.header.stamp = self.get_clock().now().to_msg()
        announcement.sensors = [SensorSource(name='actuators', topic='',
                                             source=kind)]
        if self.uplink:
            announcement.sensors += [
                SensorSource(name=name, topic=topic, source=kind)
                for name, topic in (('vehicle', '/vehicle/status'),
                                    ('steering', '/vehicle/steering'),
                                    ('throttle', '/vehicle/throttle'),
                                    ('brake', '/vehicle/brake'), ('rc', '/vehicle/rc'))]
        self.source_pub.publish(announcement)
        # The no-timeout lock: latched for late joiners that ask for it, and sent again at
        # 5 Hz, as twist_mux subscribes volatile and would miss a message sent before it
        # started (on the car it runs on the Orin, this on the Motor Pi).
        self.lock = Bool(data=programs_locked(version, allow))
        self.lock_pub = self.create_publisher(Bool, 'safety/legacy_uart_bridge/lock', latched)
        self.lock_pub.publish(self.lock)
        self.create_timer(0.2, lambda: self.lock_pub.publish(self.lock))
        if version == 1:
            self.get_logger().warning(
                'frame_version 1: the C++ firmware has no command timeout and no heartbeat; '
                'keep the e-stop in reach')
            if self.lock.data:
                self.get_logger().warning(
                    'no-timeout lock ON (/safety/legacy_uart_bridge/lock): twist_mux holds '
                    'every program (scripted, replay, point, Nav2, AI); people and the '
                    'actuator tests still drive')
            else:
                self.get_logger().error(
                    'allow_programs_without_timeout: programs may drive through firmware '
                    'with NO command timeout. Supervised stand only: wheels off the ground, '
                    'a person at the e-stop')
        else:
            self.get_logger().info(
                f'frame_version {version}: relaying the counter of the Orin from '
                'control/car/heartbeat; the ESP32 brakes 100 ms after it stops changing')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.relay.command(msg.drive.speed, msg.drive.steering_angle, self.now())

    def adaptive_brake(self, loop):
        """
        Return the adaptive brake (TODO 258) if adaptive_brake is true, else None.

        Only with the pi loop, which asks for a brake. Its car model (adaptive_brake.*) and
        the brake's limits (brake.*) come from vehicle.yaml through legacy.launch.py.
        """
        if not self.declare_parameter('adaptive_brake', False).value:
            return None
        if loop is None:
            raise ValueError('adaptive_brake needs speed_loop.mode pi: it sits after the speed '
                             'loop, and open sends no brake to adapt')
        car = ActuatorConfig(**{
            k: float(self.declare_parameter(f'adaptive_brake.{k}',
                                            float(getattr(ActuatorConfig(), k))).value)
            for k in ADAPTIVE_CAR})
        limits = BrakeLimits(**{
            k: float(self.declare_parameter(f'brake.{k}', float(v)).value)
            for k, v in vars(BrakeLimits()).items()})
        self.get_logger().info('adaptive_brake: on, after the pi loop; never above '
                               'brake.safe_max')
        return AdaptiveBrake(car, limits)

    def on_odom(self, msg):
        self.relay.wheel_speed(msg.twist.twist.linear.x, self.now())

    def on_heartbeat(self, msg):
        self.relay.heartbeat(msg.counter)

    def on_estop(self, msg):
        if self.relay.set_estop(msg.data):
            self.get_logger().warning('e-stop ON: braking' if msg.data else 'e-stop released')

    def on_calibration(self, msg):
        self.relay.calibrate(msg.mode, msg.target, self.now())

    def say_calibration(self, now):
        """Publish the calibration's line on each change, and at 2 Hz while asked."""
        line = ur.calibration_line(self.relay.cal_wanted(now), self.relay.cal_refusal(now),
                                   self.reader.latest)
        due = self.relay.cal_wanted(now) and (self.cal_said is None or now - self.cal_said >= 0.5)
        if line != self.cal_line or due:
            if line != self.cal_line:
                self.get_logger().info(f'steering calibration: {line}')
            self.cal_line, self.cal_said = line, now
            self.cal_pub.publish(String(data=line))

    def open_port(self):
        """Open the port (a device or a pyserial URL); on failure, say so and try later."""
        self.last_open = self.now()
        try:
            self.serial = serial.serial_for_url(self.port, baudrate=self.baud, timeout=0)
            self.get_logger().info(f'serial port {self.port} open')
        except (serial.SerialException, OSError, ValueError) as e:
            self.serial = None
            self.get_logger().error(f'serial port {self.port}: {e}; trying again every second',
                                    throttle_duration_sec=10.0)

    def stance(self):
        """Give the pi loop the stance a person set (speed_loop.on_stands), on a change."""
        loop = self.relay.loop
        on = bool(self.get_parameter('speed_loop.on_stands').value)
        if loop is None or on == loop.on_stands:
            return
        loop.set_on_stands(on)
        self.get_logger().warning(
            "speed_loop.on_stands true: the wheels are off the ground, the free wheels' "
            f'model ({loop.cfg.stands_gain:.2f} x the push). Never on the ground' if on else
            'speed_loop.on_stands false: the car on the ground, its own model')

    def tick(self):
        self.stance()
        if self.serial is None:
            if self.now() - self.last_open >= 1.0:
                self.open_port()
            return
        now = self.now()
        frame = self.relay.frame(now)
        try:
            sent = self.serial.write(frame)
        except (serial.SerialException, OSError) as e:
            self.link.failed()
            self.get_logger().error(f'serial write failed: {e}; reopening',
                                    throttle_duration_sec=2.0)
            self.close_port()
            return
        if not self.link.wrote(frame, sent):
            self.get_logger().error(f'serial write took {sent} of {len(frame)} bytes',
                                    throttle_duration_sec=2.0)
            return
        if self.link.due(now):
            self.publish_link_frame(frame)

    def publish_link_frame(self, frame):
        """Report a frame just written. A report must never stop the frames: log, carry on."""
        try:
            msg = LinkFrame(**self.link.fields(frame))
            msg.header.stamp = self.get_clock().now().to_msg()
            self.link_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'link frame not reported: {e}', throttle_duration_sec=2.0)

    def publish_health(self):
        """Publish the uplink reader's counts (1 Hz)."""
        msg = UplinkHealth(**ur.health_fields(self.reader, self.now()))
        msg.header.stamp = self.get_clock().now().to_msg()
        self.health_pub.publish(msg)

    def read_uplink(self):
        """Read the ESP32's uplink frames (100 Hz), and publish each one."""
        now = self.now()
        if self.serial is None:
            return
        try:
            # Whatever has come, up to READ_CHUNK (the port has timeout 0: it never waits).
            # Not in_waiting alone: on socket:// (Ravensim's sim_esp32, the QEMU
            # rehearsal) pyserial's in_waiting says 0 or 1, not the bytes waiting, so one
            # byte a tick fell behind the 50 Hz uplink and it went stale (17 Nov).
            data = self.serial.read(max(self.serial.in_waiting, READ_CHUNK))
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'serial read failed: {e}', throttle_duration_sec=2.0)
            return
        stamp = self.get_clock().now().to_msg()
        for u in self.reader.feed(data, now):
            self.relay.uplink_seen(now)
            self.publish_uplink(u, stamp, now)
        self.say_calibration(now)
        fresh = self.reader.fresh(now)
        if fresh != self.uplink_was_fresh:
            if fresh:
                self.get_logger().info('uplink: frames from the ESP32')
            else:
                self.get_logger().warning(
                    'uplink: no frame from the ESP32 for '
                    f'{self.reader.timeout:.1f} s (TX1 wired? firmware built with uplink?)')
            self.uplink_was_fresh = fresh

    def publish_uplink(self, u, stamp, now):
        rc = RcSticks(**ur.rc_fields(u))
        rc.header.stamp = stamp
        self.rc_pub.publish(rc)
        command = self.relay.cmd[1] if self.relay.fresh(now) else None
        for pub, (cmd, measured) in ((self.steering_pub, ur.steering_state(u, command)),
                                     (self.throttle_pub, ur.throttle_state(u)),
                                     (self.brake_pub, ur.brake_state(u))):
            msg = ActuatorState(command=float(cmd), measured=float(measured))
            msg.header.stamp = stamp
            pub.publish(msg)
        for pub, counts, cal in ((self.raw_pubs[0], u.steering_counts, u.calibration),
                                 (self.raw_pubs[1], u.brake_counts, 0)):
            raw = ActuatorRaw(**ur.raw_fields(counts, cal))
            raw.header.stamp = stamp
            pub.publish(raw)
        if self.last_status is None or now - self.last_status >= 0.1:
            self.last_status = now
            status = VehicleStatus(**ur.status_fields(u))
            status.header.stamp = stamp
            status.header.frame_id = 'base_link'
            self.status_pub.publish(status)

    def close_port(self):
        try:
            self.serial.close()
        except (serial.SerialException, OSError):
            pass
        self.serial = None

    def destroy_node(self):
        if self.serial is not None:
            try:
                for _ in range(5):   # leave the car braked
                    frame = self.relay.stop_frame()
                    self.link.wrote(frame, self.serial.write(frame))
            except (serial.SerialException, OSError):
                self.link.failed()
            self.close_port()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LegacyUartBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl-C reaches a launched node twice (terminal and launch), and Jazzy can then
        # raise RCLError ("context is not valid"). Only a live context means a real error.
        if rclpy.ok():
            raise
    finally:
        # Ctrl-C reaches a launched node twice (the terminal, then launch): ignore the
        # second, so it can't interrupt the clean-up with a traceback.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
