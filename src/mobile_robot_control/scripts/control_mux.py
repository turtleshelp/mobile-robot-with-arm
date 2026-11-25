#!/usr/bin/env python3
# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Control mode manager and velocity mux in front of the wheels.

Exactly one source drives the base, chosen by the control mode:

  stopped   nothing: the wheels get zero velocity (the default)
  auto      Nav2 and the mission node, on /cmd_vel (passed through)
  assist    the same, for a short task the driver asked for (drive to
            a point, grab or place); the mission hands control back
  gesture   the gesture node, on /teleop/gesture/cmd_vel
  keyboard  the GUI, on /teleop/keyboard/cmd_vel

Manual sources send normalized commands (-1..1); they are scaled here
by the speed limit from the GUI and acceleration-limited. A manual
source that goes quiet for longer than `timeout` is a stop (dead man).

Topics
  in   /control_mode/request   std_msgs/String   mode change request
  in   /control/max_speed      std_msgs/Float32  manual speed limit, m/s
  out  /control_mode           std_msgs/String   current mode (latched)
  out  /cmd_vel_robot          geometry_msgs/Twist  to the wheels
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, String

MODES = ('stopped', 'auto', 'assist', 'gesture', 'keyboard')
# Modes in which the robot drives itself (Nav2 / mission on /cmd_vel)
AUTONOMOUS = ('auto', 'assist')

MAX_LINEAR_LIMIT = 0.22      # TurtleBot3 Waffle Pi top speed, m/s
ANGULAR_PER_LINEAR = 0.8 / 0.15
LINEAR_ACCEL = 0.5           # m/s^2, manual only
ANGULAR_ACCEL = 3.0          # rad/s^2, manual only


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ControlMux(Node):

    def __init__(self):
        super().__init__('control_mux')

        self.declare_parameter('initial_mode', 'stopped')
        self.declare_parameter('auto_timeout', 0.5)
        self.declare_parameter('manual_timeout', 0.3)
        self.declare_parameter('max_speed', 0.15)
        self.declare_parameter('rate', 50.0)

        mode = self.get_parameter('initial_mode').value
        self.mode = mode if mode in MODES else 'stopped'
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.auto_timeout = self.get_parameter('auto_timeout').value
        self.manual_timeout = self.get_parameter('manual_timeout').value

        self.latest = {}             # source -> (Twist, receive time)
        self.out_lin = 0.0
        self.out_ang = 0.0
        self.last_tick = time.monotonic()

        self.mode_pub = self.create_publisher(String, '/control_mode',
                                              latched())
        self.speed_pub = self.create_publisher(Float32, '/control/max_speed',
                                               latched())
        self.wheel_pub = self.create_publisher(Twist, '/cmd_vel_robot', 10)

        self.create_subscription(String, '/control_mode/request',
                                 self._request_cb, 10)
        self.create_subscription(Float32, '/control/max_speed',
                                 self._speed_cb, latched())
        for source, topic in (('auto', '/cmd_vel'),
                              ('gesture', '/teleop/gesture/cmd_vel'),
                              ('keyboard', '/teleop/keyboard/cmd_vel')):
            self.create_subscription(
                Twist, topic,
                lambda msg, s=source: self._cmd_cb(s, msg), 10)

        self._publish_mode()
        self._publish_speed()
        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)
        self.get_logger().info(f'Control mode: {self.mode}')

    # -----------------------------------------

    def _publish_mode(self):
        self.mode_pub.publish(String(data=self.mode))

    def _publish_speed(self):
        self.speed_pub.publish(Float32(data=float(self.max_speed)))

    def _request_cb(self, msg):
        mode = msg.data.strip().lower()
        if mode not in MODES:
            self.get_logger().warn(f'Unknown control mode "{msg.data}"')
            return
        if mode != self.mode:
            self.get_logger().info(f'Control mode: {self.mode} -> {mode}')
            self.mode = mode
            # A mode change always starts from standstill
            self.out_lin = self.out_ang = 0.0
            self.wheel_pub.publish(Twist())
        self._publish_mode()

    def _speed_cb(self, msg):
        v = max(0.02, min(MAX_LINEAR_LIMIT, float(msg.data)))
        if abs(v - self.max_speed) > 1e-6:
            self.max_speed = v
            self.get_logger().info(f'Manual speed limit: {v:.2f} m/s')

    def _cmd_cb(self, source, msg):
        self.latest[source] = (msg, time.monotonic())

    def _fresh(self, source, timeout):
        entry = self.latest.get(source)
        if entry is None or time.monotonic() - entry[1] > timeout:
            return None
        return entry[0]

    # -----------------------------------------

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, min(0.1, now - self.last_tick))
        self.last_tick = now

        out = Twist()

        if self.mode in AUTONOMOUS:
            cmd = self._fresh('auto', self.auto_timeout)
            if cmd is not None:
                out = cmd
            self.out_lin, self.out_ang = out.linear.x, out.angular.z

        elif self.mode in ('gesture', 'keyboard'):
            cmd = self._fresh(self.mode, self.manual_timeout)
            lin = ang = 0.0
            if cmd is not None:
                lin = max(-1.0, min(1.0, cmd.linear.x)) * self.max_speed
                ang = (max(-1.0, min(1.0, cmd.angular.z)) * self.max_speed
                       * ANGULAR_PER_LINEAR)
            self.out_lin = self._ramp(self.out_lin, lin, LINEAR_ACCEL * dt)
            self.out_ang = self._ramp(self.out_ang, ang, ANGULAR_ACCEL * dt)
            out.linear.x = self.out_lin
            out.angular.z = self.out_ang

        else:
            self.out_lin = self.out_ang = 0.0

        self.wheel_pub.publish(out)

    @staticmethod
    def _ramp(current, target, step):
        if target > current + step:
            return current + step
        if target < current - step:
            return current - step
        return target


def main(args=None):
    rclpy.init(args=args)
    node = ControlMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Leave the robot standing
        node.wheel_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
