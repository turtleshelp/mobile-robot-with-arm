#!/usr/bin/env python3
# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Manual arm and gripper control.

Active only in the manual control modes (gesture, keyboard). The active
source sends an end-effector target; this node moves the end effector
toward it at a limited speed, solving the analytic IK every step (the
same kinematics as the mission), and streams the joint positions to the
arm controller. Targets the IK cannot reach are not followed: the arm
stops at the last reachable point.

Gripper: closing squeezes gently and then asks the simulation grasp
assist to attach the cube (it only does if the cube is really between
the jaws); opening releases it, like the mission does.

Topics
  in   /control_mode                       std_msgs/String
  in   /teleop/<source>/arm_target         geometry_msgs/PointStamped
  in   /teleop/<source>/gripper            std_msgs/Bool (true = close)
  in   /teleop/arm_home                    std_msgs/Empty
  in   /joint_states                       sensor_msgs/JointState
  out  /arm_controller/joint_trajectory    trajectory_msgs/JointTrajectory
  out  /gripper_controller/commands        std_msgs/Float64MultiArray
  i/o  /grasp/held                         std_msgs/Bool (latched)
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mobile_robot_control import arm_kinematics as K
from mobile_robot_control import pedestal as P

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
MANUAL = ('gesture', 'keyboard')

GRIPPER_OPEN = 0.4       # N per finger (same as the mission)
GRIPPER_GRASP = -0.2
GRIPPER_DEBOUNCE = 0.3   # s a new gripper request must hold
# Releasing a held cube anywhere but over a pedestal must be held this
# long (an open hand by accident must not drop it)
FORCED_RELEASE = 2.0     # s
GRIPPER_FRESH = 0.5      # s; older requests are ignored


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ArmTeleop(Node):

    def __init__(self):
        super().__init__('arm_teleop')

        self.declare_parameter('rate', 20.0)
        self.declare_parameter('max_speed', 0.10)        # m/s
        # A source that stops sending (gesture fist, hand out of view)
        # freezes the arm after this long
        self.declare_parameter('target_timeout', 0.25)   # s
        self.declare_parameter('horizon', 0.15)          # s

        self.rate = self.get_parameter('rate').value
        self.max_speed = self.get_parameter('max_speed').value
        self.target_timeout = self.get_parameter('target_timeout').value
        self.horizon = self.get_parameter('horizon').value

        self.mode = 'stopped'
        self.joints = None
        self.cmd = None              # current commanded EE (x, y, z)
        self.pitch = 0.0
        self.homing = False
        self.targets = {}            # source -> ((x, y, z), time)
        self.gripper_req = {}        # source -> (closed, time)
        self.gripper_closed = None
        self.req_baseline = None     # gripper request when the mode began
        self.req_change = None       # (new request, since) while debouncing
        self.held = False
        self.pending = None          # (time, 'attach' | 'detach')

        self.traj_pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.gripper_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)
        self.held_pub = self.create_publisher(Bool, '/grasp/held', latched())

        self.attach_client = self.create_client(Trigger,
                                                '/grasp_assist/attach')
        self.detach_client = self.create_client(Trigger,
                                                '/grasp_assist/detach')

        self.create_subscription(String, '/control_mode', self._mode_cb,
                                 latched())
        self.create_subscription(Bool, '/grasp/held', self._held_cb,
                                 latched())
        self.latest_scan = None
        self.create_subscription(LaserScan, '/scan', self._scan_cb,
                                 qos_profile_sensor_data)
        self.hint_pub = self.create_publisher(String, '/grasp/release_hint',
                                              latched())
        self.hint = None
        self.create_subscription(JointState, '/joint_states',
                                 self._joint_cb, 10)
        self.create_subscription(Empty, '/teleop/arm_home', self._home_cb, 10)
        for source in MANUAL:
            self.create_subscription(
                PointStamped, f'/teleop/{source}/arm_target',
                lambda m, s=source: self._target_cb(s, m), 10)
            self.create_subscription(
                Bool, f'/teleop/{source}/gripper',
                lambda m, s=source: self._gripper_cb(s, m), 10)

        self.last_tick = time.monotonic()
        self.create_timer(1.0 / self.rate, self._tick)

    # -----------------------------------------
    # Callbacks
    # -----------------------------------------

    def _mode_cb(self, msg):
        mode = msg.data
        if mode in MANUAL and self.mode not in MANUAL:
            # Take over from wherever the arm is now, without a jump
            self.cmd = None
            self.homing = False
            self.targets.clear()
        if mode != self.mode:
            # Every mode change re-arms the gripper baseline
            self.gripper_req.clear()
            self.req_baseline = None
            self.req_change = None
            self.gripper_closed = None
            self._set_hint(None)
        self.mode = mode

    def _held_cb(self, msg):
        self.held = msg.data

    def _joint_cb(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self.joints = [pos[j] for j in ARM_JOINTS]

    def _scan_cb(self, msg):
        self.latest_scan = msg

    def _over_pedestal(self):
        """(ok, reason) for releasing the held cube right now."""
        scan = self.latest_scan
        if scan is None or self.cmd is None:
            return False, 'no LiDAR data'
        ped = P.find_pedestal(scan.ranges, scan.angle_min,
                              scan.angle_increment, scan.range_min,
                              scan.range_max)
        x, y, z, _p = K.fk(self.joints) if self.joints else (*self.cmd, 0)
        return P.gripper_over_pedestal((x, y, z), ped)

    def _set_hint(self, text):
        if text != self.hint:
            self.hint = text
            self.hint_pub.publish(String(data=text or ''))

    def _home_cb(self, _msg):
        if self.mode in MANUAL:
            self.get_logger().info('Arm: going home')
            self.homing = True

    def _target_cb(self, source, msg):
        if msg.header.frame_id not in ('', 'base_footprint'):
            self.get_logger().warn(
                f'Ignoring arm target in frame {msg.header.frame_id}',
                throttle_duration_sec=5.0)
            return
        p = msg.point
        self.targets[source] = ((p.x, p.y, p.z), time.monotonic())

    def _gripper_cb(self, source, msg):
        self.gripper_req[source] = (bool(msg.data), time.monotonic())

    # -----------------------------------------
    # Control loop
    # -----------------------------------------

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, min(0.2, now - self.last_tick))
        self.last_tick = now

        self._service_pending(now)

        if self.mode not in MANUAL or self.joints is None:
            return

        if self.cmd is None:
            x, y, z, self.pitch = K.fk(self.joints)
            self.cmd = (x, y, z)

        self._update_gripper(now)

        if self.homing:
            target = K.fk(K.HOME)[:3]
        else:
            entry = self.targets.get(self.mode)
            if entry is None or now - entry[1] > self.target_timeout:
                target = self.cmd                 # hold
            else:
                target = entry[0]

        d = [t - c for t, c in zip(target, self.cmd)]
        dist = math.sqrt(sum(v * v for v in d))
        step = self.max_speed * dt
        if dist > step:
            d = [v * step / dist for v in d]
        elif self.homing:
            self.homing = False
            self.get_logger().info('Arm: home')

        candidate = tuple(c + v for c, v in zip(self.cmd, d))
        q, pitch = K.ik_any_pitch(*candidate, preferred=self.pitch)
        if q is None:
            # Unreachable: stay where we are
            q, pitch = K.ik_any_pitch(*self.cmd, preferred=self.pitch)
            if q is None:
                return
        else:
            self.cmd = candidate
        self.pitch = pitch

        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = Duration(
            sec=0, nanosec=int(self.horizon * 1e9))
        traj.points.append(pt)
        self.traj_pub.publish(traj)

    # -----------------------------------------
    # Gripper and grasp assist
    # -----------------------------------------

    def _update_gripper(self, now):
        """Act only on a deliberate change of the source's gripper
        request: the request seen first after entering the mode is just
        the baseline (switching to gesture control with an open hand in
        view must not drop a held cube), and a change must hold for
        `GRIPPER_DEBOUNCE` so a tracking flicker does nothing."""

        entry = self.gripper_req.get(self.mode)
        if entry is None:
            return
        req = entry[0]
        if now - entry[1] > GRIPPER_FRESH:
            # The source went quiet (hand out of view, keys released): a
            # change that was being held does not count any more
            self.req_change = None
            self._set_hint(None)
            return

        if self.req_baseline is None:
            self.req_baseline = req
            return
        if req == self.req_baseline:
            self.req_change = None
            self._set_hint(None)
            return
        if self.req_change is None or self.req_change[0] != req:
            self.req_change = (req, now)
            return

        hold = GRIPPER_DEBOUNCE
        if not req and self.held:
            ok, why = self._over_pedestal()
            if not ok:
                # Drop protection: only a long, deliberate release
                hold = FORCED_RELEASE
                left = max(0.0, FORCED_RELEASE - (now - self.req_change[1]))
                self._set_hint(
                    f'Release only above a pedestal ({why}). Keep it open '
                    f'{left:.1f} s more to drop the cube anyway.')
        if now - self.req_change[1] < hold:
            return
        self._set_hint(None)

        self.req_baseline = req
        self.req_change = None
        closed = req
        if closed == self.gripper_closed:
            return
        self.gripper_closed = closed

        effort = GRIPPER_GRASP if closed else GRIPPER_OPEN
        self.gripper_pub.publish(
            Float64MultiArray(data=[effort, effort]))
        self.get_logger().info(f'Gripper: {"close" if closed else "open"}')

        # Attach once the fingers have closed on the cube; detach once
        # they have opened (detaching while squeezing throws the cube)
        if closed and not self.held:
            self.pending = (now + 1.0, 'attach')
        elif not closed and self.held:
            self.pending = (now + 0.5, 'detach')
        else:
            self.pending = None

    def _service_pending(self, now):
        if self.pending is None or now < self.pending[0]:
            return
        action = self.pending[1]
        self.pending = None
        client = self.attach_client if action == 'attach' \
            else self.detach_client
        if not client.service_is_ready():
            self.get_logger().warn(f'Grasp assist {action} not available')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f, a=action: self._grasp_done(a, f))

    def _grasp_done(self, action, future):
        res = future.result()
        if res is None:
            return
        if action == 'attach':
            held = res.success or res.message == 'already attached'
        else:
            held = not (res.success or res.message == 'nothing attached')
        self.get_logger().info(
            f'Grasp assist {action}: {res.message}')
        if held != self.held:
            self.held = held
            self.held_pub.publish(Bool(data=held))


def main(args=None):
    rclpy.init(args=args)
    node = ArmTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
