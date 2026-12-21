"""Keyboard control for the simulated Ackermann car."""

import math
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String

from driver_pkg.steering import SteeringGeometry

MODE_KEYS = {'1': 'four', '2': 'front', '3': 'rear'}
MODE_LABELS = {'four': '4WD', 'front': 'FWD', 'rear': 'RWD'}


class KeyboardTeleop(Node):
    def __init__(self, window):
        super().__init__('keyboard_teleop')
        self.acc = self.declare_parameter('acc', 1.0).value
        self.radius = self.declare_parameter('r', 8.0).value
        if not (math.isfinite(self.acc) and self.acc >= 0 and
                math.isfinite(self.radius) and self.radius > 0):
            raise ValueError("Expected finite acc >= 0 and r > 0")
        self.min_radius = SteeringGeometry.from_config().min_radius
        self.radius = max(self.radius, self.min_radius)
        self.acc_pub = self.create_publisher(Float64, '/car/target_acc', 1)
        self.radius_pub = self.create_publisher(Float64, '/car/turning_radius', 1)
        self.mode_pub = self.create_publisher(String, '/car/mode', 10)
        self.current_mode = None
        self.create_subscription(
            String, '/car/current_mode', self.mode_receiver,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.held = set()
        self.releases = {}
        self.window = window
        window.title('Ackermann | WASD')
        tk.Label(window, text='W / S   Forward / Reverse      A / D   Left / Right\n'
                 'I / K   Acceleration ±0.1 m/s²      O / L   Radius ±0.5 m\n'
                 '1   4WD      2   FWD      3   RWD\n'
                 'Space   Clear input      Q   Quit', padx=24, pady=12).pack()
        self.status = tk.Label(window, font=('Monospace', 12), pady=12)
        self.status.pack()
        window.bind('<KeyPress>', self.press)
        window.bind('<KeyRelease>', self.release)
        window.bind('<FocusOut>', lambda _: self.stop())
        window.protocol('WM_DELETE_WINDOW', window.quit)
        self.tick()

    def mode_receiver(self, msg):
        self.current_mode = msg.data

    def press(self, event):
        key = event.keysym.lower()
        if key in self.releases:
            self.window.after_cancel(self.releases.pop(key))
        if key == 'q':
            self.window.quit()
        elif key == 'space':
            self.stop()
        elif 'space' not in self.held:
            if key in ('w', 'a', 's', 'd'):
                self.held.add(key)
            elif key in ('i', 'k'):
                self.acc = max(0.0, round(self.acc + (0.1 if key == 'i' else -0.1), 6))
            elif key in ('o', 'l'):
                self.radius = max(self.min_radius, self.radius + (0.5 if key == 'o' else -0.5))
            elif key in MODE_KEYS and key not in self.held:
                self.held.add(key)
                self.mode_pub.publish(String(data=MODE_KEYS[key]))
            self.publish_command()
        if key == 'space':
            self.held.add(key)

    def release(self, event):
        # X11 自动重复会连续产生释放、按下事件，等事件队列清空再松键。
        key = event.keysym.lower()
        if key in self.held and key not in self.releases:
            self.releases[key] = self.window.after_idle(self.finish_release, key)

    def finish_release(self, key):
        self.releases.pop(key)
        self.held.discard(key)
        self.publish_command()

    def stop(self):
        self.held.clear()
        self.publish_command()

    def publish_command(self):
        acc = self.acc * (('w' in self.held) - ('s' in self.held))
        turn = ('a' in self.held) - ('d' in self.held)
        radius = self.radius * turn if turn else float('inf')
        self.radius_pub.publish(Float64(data=radius))
        self.acc_pub.publish(Float64(data=acc))
        mode = MODE_LABELS.get(self.current_mode, 'Waiting...')
        self.status.config(text=f'Drive mode: {mode}\n'
                                f'Acceleration {self.acc:g} m/s²    R {self.radius:g} m\n'
                                f'a = {acc:g} m/s²    r = {radius:g}')

    def tick(self):
        if not rclpy.ok():
            self.window.quit()
            return
        rclpy.spin_once(self, timeout_sec=0)
        self.publish_command()
        self.window.after(50, self.tick)


def main(args=None):
    window = tk.Tk()
    rclpy.init(args=args)
    node = KeyboardTeleop(window)
    try:
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        window.destroy()
        rclpy.try_shutdown()
