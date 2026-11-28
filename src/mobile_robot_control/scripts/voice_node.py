#!/usr/bin/env python3
# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Offline voice commands (Vosk), from the default microphone of the
desktop's audio server (PulseAudio / PipeWire, via `parec`).

Recognition is limited to the phrases in mobile_robot_control/voice.py.
Nothing is sent anywhere: the model runs locally. The GUI can switch the
microphone off (/voice/enable).

Topics
  in   /voice/enable           std_msgs/Bool (latched)
  in   /control_mode           std_msgs/String
  in   /control/max_speed      std_msgs/Float32
  out  /control_mode/request   std_msgs/String
  out  /assist/request         std_msgs/String (JSON)
  out  /teleop/arm_home        std_msgs/Empty
  out  /gesture/calibrate      std_msgs/Empty
  out  /control/max_speed      std_msgs/Float32
  out  /voice/state            std_msgs/String (JSON: heard, did, mic)
"""

import json
import os
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import Bool, Empty, Float32, String

from mobile_robot_control import voice as V

RATE = 16000
CHUNK = 4000             # bytes = 0.125 s of 16-bit mono


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class VoiceNode(Node):

    def __init__(self):
        super().__init__('voice_node')
        self.declare_parameter('model', '/opt/vosk-model')
        self.declare_parameter('enabled', True)
        self.model_path = self.get_parameter('model').value
        self.enabled = bool(self.get_parameter('enabled').value)
        self.mode = 'stopped'
        self.max_speed = 0.15
        self.mic = 'starting'
        self.last = {'heard': '', 'did': ''}

        self.mode_pub = self.create_publisher(String,
                                              '/control_mode/request', 10)
        self.assist_pub = self.create_publisher(String, '/assist/request', 10)
        self.home_pub = self.create_publisher(Empty, '/teleop/arm_home', 10)
        self.calib_pub = self.create_publisher(Empty, '/gesture/calibrate',
                                               10)
        self.speed_pub = self.create_publisher(Float32, '/control/max_speed',
                                               latched())
        self.state_pub = self.create_publisher(String, '/voice/state',
                                               latched())

        self.create_subscription(Bool, '/voice/enable', self._enable_cb,
                                 latched())
        self.create_subscription(String, '/control_mode', self._mode_cb,
                                 latched())
        self.create_subscription(Float32, '/control/max_speed',
                                 self._speed_cb, latched())

        self._publish_state()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    # -----------------------------------------

    def _enable_cb(self, msg):
        self.enabled = bool(msg.data)
        self._publish_state()

    def _mode_cb(self, msg):
        self.mode = msg.data

    def _speed_cb(self, msg):
        self.max_speed = float(msg.data)

    def _publish_state(self):
        self.state_pub.publish(String(data=json.dumps(
            dict(self.last, mic=self.mic, enabled=self.enabled))))

    def _set_mic(self, state):
        if state != self.mic:
            self.mic = state
            self._publish_state()

    # -----------------------------------------
    # Audio and recognition
    # -----------------------------------------

    def _loop(self):
        try:
            import vosk
            vosk.SetLogLevel(-1)
            model = vosk.Model(self.model_path)
        except Exception as e:      # missing package or model
            self.get_logger().error(f'Voice commands off: {e}')
            self._set_mic(f'off: {e}')
            return
        if shutil.which('parec') is None:
            self._set_mic('off: parec not installed')
            return

        while self.running and rclpy.ok():
            rec = vosk.KaldiRecognizer(model, RATE,
                                       json.dumps(V.grammar()))
            rec.SetWords(True)
            proc = subprocess.Popen(
                ['parec', '--format=s16le', f'--rate={RATE}',
                 '--channels=1', '--latency-msec=100'],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self._set_mic('listening')
            self.get_logger().info('Voice commands: listening')
            while self.running and rclpy.ok():
                data = proc.stdout.read(CHUNK)
                if not data:
                    break
                if not self.enabled:
                    continue
                if rec.AcceptWaveform(data):
                    self._handle(json.loads(rec.Result()))
            proc.kill()
            err = proc.stderr.read().decode(errors='replace').strip()
            if self.running:
                self._set_mic('microphone not available'
                              + (f': {err[:80]}' if err else ''))
                self.get_logger().warn(
                    f'Microphone stream ended ({err[:200]}); retrying',
                    throttle_duration_sec=30.0)
                time.sleep(3.0)

    def _handle(self, result):
        hit = V.interpret(result)
        if hit is None:
            return
        text, (action, arg) = hit
        did = V.label(action, arg)
        self.get_logger().info(f'Voice: "{text}" -> {did}')

        if action == 'mode':
            self.mode_pub.publish(String(data=arg))
        elif action == 'arm_home':
            self.home_pub.publish(Empty())
        elif action == 'calibrate':
            self.calib_pub.publish(Empty())
        elif action == 'speed':
            v = max(0.05, min(0.22, self.max_speed + arg))
            self.speed_pub.publish(Float32(data=v))
            did += f' ({v:.2f} m/s)'
        elif action == 'assist':
            req = dict(arg)
            req['return_mode'] = self.mode if self.mode in (
                'gesture', 'keyboard') else 'stopped'
            self.assist_pub.publish(String(data=json.dumps(req)))

        self.last = {'heard': text, 'did': did, 'time': time.time()}
        self._publish_state()

    def stop(self):
        self.running = False


def main(args=None):
    os.environ.setdefault('PULSE_PROP', 'application.name=robot-voice')
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
