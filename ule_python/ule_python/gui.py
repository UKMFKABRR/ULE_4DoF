"""Tkinter control panel for the exoskeleton (replaces the ROS1 gui.py).

The ROS1 GUI had three buttons that ran roslaunch/rosrun. This panel is a
ROS 2 node itself:

* one slider per joint (degrees, limited to the URDF range) that sends
  targets to joint_commander while you drag it,
* live joint positions read from /joint_states,
* Home button (all joints to 0),
* Start/stop buttons for the sine test and for camera pose tracking, which
  run those nodes as child processes.

    ros2 run ule_python gui
"""
import math
import subprocess
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ule_python.joint_limits import JOINT_LABELS, JOINT_NAMES, limits_deg
from ule_python.targets import TARGET_TOPIC, make_target_msg


class GuiNode(Node):

    def __init__(self):
        super().__init__('ule_gui')
        self.pub = self.create_publisher(JointState, TARGET_TOPIC, 10)
        self.positions = {}
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)

    def on_joint_state(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def send(self, targets):
        self.pub.publish(make_target_msg(self, targets))


class ControlPanel:

    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.procs = {}
        root.title('ULE 4-DoF exoskeleton control')
        root.protocol('WM_DELETE_WINDOW', self.close)

        frame = ttk.Frame(root, padding=10)
        frame.grid(sticky='nsew')

        bold = ('TkDefaultFont', 10, 'bold')
        ttk.Label(frame, text='Joint', font=bold).grid(row=0, column=0, sticky='w')
        ttk.Label(frame, text='Target (deg)', font=bold).grid(row=0, column=1)
        ttk.Label(frame, text='Actual (deg)', font=bold).grid(row=0, column=2)

        self.sliders = {}
        self.actual = {}
        for row, name in enumerate(JOINT_NAMES, start=1):
            lower, upper = limits_deg(name)
            ttk.Label(frame, text=JOINT_LABELS[name]).grid(row=row, column=0, sticky='w')
            slider = tk.Scale(frame, from_=lower, to=upper, resolution=0.5, orient='horizontal',
                              length=320, command=lambda _v, n=name: self.on_slider(n))
            slider.set(0.0)
            slider.grid(row=row, column=1, padx=5)
            self.sliders[name] = slider
            label = ttk.Label(frame, text='--', width=8, anchor='e')
            label.grid(row=row, column=2)
            self.actual[name] = label

        buttons = ttk.Frame(frame, padding=(0, 10, 0, 0))
        buttons.grid(row=len(JOINT_NAMES) + 1, column=0, columnspan=3, sticky='ew')
        ttk.Button(buttons, text='Home (all 0)', command=self.home).pack(side='left', padx=3)
        ttk.Button(buttons, text='Sync sliders to arm', command=self.sync).pack(
            side='left', padx=3)
        self.sine_btn = ttk.Button(buttons, text='Start sine test',
                                   command=lambda: self.toggle('sine', self.sine_btn,
                                                               'sine test', 'sine_test'))
        self.sine_btn.pack(side='left', padx=3)
        self.pose_btn = ttk.Button(buttons, text='Start pose tracking',
                                   command=lambda: self.toggle('pose', self.pose_btn,
                                                               'pose tracking', 'pose_teleop'))
        self.pose_btn.pack(side='left', padx=3)

        self.status = tk.StringVar(value='Waiting for /joint_states ...')
        ttk.Label(frame, textvariable=self.status, foreground='gray').grid(
            row=len(JOINT_NAMES) + 2, column=0, columnspan=3, sticky='w', pady=(8, 0))

        self.refresh()

    def on_slider(self, name):
        self.node.send({name: math.radians(float(self.sliders[name].get()))})

    def home(self):
        for slider in self.sliders.values():
            slider.set(0.0)
        self.node.send({name: 0.0 for name in JOINT_NAMES})

    def sync(self):
        for name, slider in self.sliders.items():
            if name in self.node.positions:
                slider.set(math.degrees(self.node.positions[name]))

    def toggle(self, key, button, label, executable):
        proc = self.procs.get(key)
        if proc and proc.poll() is None:
            proc.terminate()
            self.procs.pop(key)
            button.config(text=f'Start {label}')
            self.status.set(f'Stopped {label}')
            return
        self.procs[key] = subprocess.Popen(['ros2', 'run', 'ule_python', executable])
        button.config(text=f'Stop {label}')
        self.status.set(f'Running {label}')

    def refresh(self):
        positions = dict(self.node.positions)
        if positions:
            for name, label in self.actual.items():
                if name in positions:
                    label.config(text=f'{math.degrees(positions[name]):7.1f}')
            if self.status.get().startswith('Waiting'):
                self.status.set('Connected')
        for key, button, label in (('sine', self.sine_btn, 'sine test'),
                                   ('pose', self.pose_btn, 'pose tracking')):
            proc = self.procs.get(key)
            if proc and proc.poll() is not None:
                self.procs.pop(key)
                button.config(text=f'Start {label}')
                self.status.set(f'{label} exited (code {proc.returncode})')
        self.root.after(100, self.refresh)

    def close(self):
        for proc in self.procs.values():
            if proc.poll() is None:
                proc.terminate()
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = GuiNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        root = tk.Tk()
        ControlPanel(root, node)
        root.mainloop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
