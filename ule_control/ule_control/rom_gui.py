#!/usr/bin/env python3
"""ULE range-of-motion exercise GUI.

Pick an exercise (shoulder: flexion/extension, abduction/adduction,
internal/external rotation, circumduction; elbow: flexion/extension), set the
range of motion, repetitions and speed, then Preview or Start it.

The window plots the planned (dashed) and measured (solid) clinical joint
angles over time, plus the planned/measured hand path in 3D. The same hand
paths are published as RViz markers on /ule_control/hand_path (frame `world`).

Needs the simulation with the trajectory controller running:
    ros2 launch ule_assembly_description rehab.launch.py
    ros2 run ule_control rom_gui
"""
import json
import signal
import threading
import time
import tkinter as tk
from tkinter import ttk

import matplotlib
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from .exercises import EXERCISES, move_plan, plan
from .kinematics import CLINICAL, HOME, JOINTS, hand_path

matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

PLAN_C, ACT_C = '#1f6fb4', '#e8710a'


def to_duration(t):
    return Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))


# ============================================================== ROS side
class UleInterface(Node):
    """Talks to rehab_trajectory_controller; records measured joint angles."""

    def __init__(self):
        super().__init__('ule_rom_gui',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('controller', 'rehab_trajectory_controller')
        ctrl = self.get_parameter('controller').value
        self.client = ActionClient(self, FollowJointTrajectory,
                                   f'/{ctrl}/follow_joint_trajectory')
        self.marker_pub = self.create_publisher(MarkerArray, '/ule_control/hand_path', 1)
        self.status_pub = self.create_publisher(String, '/rehab/status', 10)  # monitor
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 20)

        self.lock = threading.Lock()
        self.q = None                  # latest measured joint vector
        self.t0 = None                 # sim time the running trajectory started
        self.rec_t, self.rec_q = [], []
        self.goal_handle = None
        self.state = 'idle'
        self.message = ''

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in JOINTS):
            return
        q = np.array([pos[j] for j in JOINTS])
        with self.lock:
            self.q = q
            if self.t0 is not None and self.state == 'running':
                self.rec_t.append(self.now() - self.t0)
                self.rec_q.append(q)

    def recording(self):
        with self.lock:
            return np.array(self.rec_t), np.array(self.rec_q)

    def elapsed(self):
        return None if self.t0 is None else self.now() - self.t0

    # ------------------------------------------------------------ actions
    def execute(self, p):
        if not self.client.server_is_ready():
            self.state, self.message = 'error', 'trajectory controller not available'
            return
        traj = JointTrajectory(joint_names=JOINTS)
        traj.points = [JointTrajectoryPoint(positions=q.tolist(), velocities=v.tolist(),
                                            time_from_start=to_duration(t))
                       for t, q, v in zip(p.t, p.q, p.qd)]
        goal = FollowJointTrajectory.Goal(trajectory=traj)
        with self.lock:
            self.rec_t, self.rec_q = [], []
            self.t0 = None
        self.state, self.message = 'sending', ''
        self.client.send_goal_async(goal).add_done_callback(self._on_goal)

    def _on_goal(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.state, self.message = 'error', 'goal rejected'
            return
        self.goal_handle = gh
        with self.lock:
            self.t0 = self.now()
            self.state = 'running'
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        r = fut.result()
        self.goal_handle = None
        if r.status == GoalStatus.STATUS_SUCCEEDED and r.result.error_code == 0:
            self.state, self.message = 'done', ''
        elif r.status == GoalStatus.STATUS_CANCELED:
            self.state, self.message = 'stopped', 'stopped by user'
        else:
            self.state = 'aborted'
            self.message = r.result.error_string or f'status {r.status}'

    def stop(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.q is not None and self.client.server_is_ready():   # hold here
            traj = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
                positions=self.q.tolist(), velocities=[0.0] * len(JOINTS),
                time_from_start=to_duration(0.3))])
            self.client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))

    # ------------------------------------------------------------ markers
    def publish_paths(self, planned_xyz, actual_xyz):
        arr = MarkerArray()
        for i, (xyz, rgb, w) in enumerate(((planned_xyz, (0.12, 0.44, 0.71), 0.006),
                                           (actual_xyz, (0.91, 0.44, 0.04), 0.01))):
            m = Marker()
            m.header.frame_id = 'world'
            m.ns, m.id, m.type = 'ule_hand_path', i, Marker.LINE_STRIP
            m.action = Marker.ADD if xyz is not None and len(xyz) > 1 else Marker.DELETE
            m.scale.x = w
            m.pose.orientation.w = 1.0
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            if m.action == Marker.ADD:
                m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in xyz]
            arr.markers.append(m)
        self.marker_pub.publish(arr)


# ============================================================== GUI side
class RomGui:
    def __init__(self, root, ros):
        self.root, self.ros = root, ros
        self.plan = None
        self.planned_xyz = None
        root.title('ULE - Range of Motion Exercises')
        root.geometry('1400x820')
        root.protocol('WM_DELETE_WINDOW', self.on_close)

        left = ttk.Frame(root, padding=10)
        left.pack(side=tk.LEFT, fill=tk.Y)
        right = ttk.Frame(root)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        self._build_controls(left)
        self._build_plots(right)
        self.on_select()
        self.root.after(200, self.refresh)

    # ------------------------------------------------------------ layout
    def _build_controls(self, f):
        ttk.Label(f, text='Exercise', font=('TkDefaultFont', 12, 'bold')).pack(anchor='w')
        self.ex_var = tk.StringVar(value=EXERCISES[0].key)
        for group, dof in (('Shoulder', '3 DoF'), ('Elbow', '1 DoF')):
            box = ttk.LabelFrame(f, text=f'{group} ({dof})', padding=6)
            box.pack(fill=tk.X, pady=4)
            for e in (e for e in EXERCISES if e.group == group):
                ttk.Radiobutton(box, text=e.label, value=e.key, variable=self.ex_var,
                                command=self.on_select).pack(anchor='w')
        self.desc = ttk.Label(f, wraplength=260, justify=tk.LEFT, foreground='#444')
        self.desc.pack(fill=tk.X, pady=(4, 10))

        params = ttk.LabelFrame(f, text='Parameters', padding=6)
        params.pack(fill=tk.X)
        self.rom = self._slider(params, 'Range of motion (%)', 10, 100, 80, 5)
        self.reps = self._slider(params, 'Repetitions', 1, 20, 3, 1)
        self.cycle = self._slider(params, 'Cycle time (s)', 3, 20, 6, 0.5)
        self.hold = self._slider(params, 'Hold at end range (s)', 0, 5, 1, 0.5)

        btns = ttk.Frame(f, padding=(0, 10))
        btns.pack(fill=tk.X)
        for i, (txt, cmd) in enumerate((('Preview', self.on_preview), ('Start', self.on_start),
                                        ('Stop', self.on_stop), ('Home', self.on_home))):
            ttk.Button(btns, text=txt, command=cmd).grid(row=i // 2, column=i % 2,
                                                         sticky='ew', padx=2, pady=2)
        btns.columnconfigure((0, 1), weight=1)

        st = ttk.LabelFrame(f, text='Status', padding=6)
        st.pack(fill=tk.X)
        self.status = ttk.Label(st, text='', wraplength=260, justify=tk.LEFT)
        self.status.pack(anchor='w')
        self.progress = ttk.Progressbar(st, maximum=1.0)
        self.progress.pack(fill=tk.X, pady=4)

        ang = ttk.LabelFrame(f, text='Measured joint angles', padding=6)
        ang.pack(fill=tk.X, pady=6)
        self.angle_lbls = []
        for label, _, _ in CLINICAL:
            row = ttk.Frame(ang)
            row.pack(fill=tk.X)
            ttk.Label(row, text=label.split(' (')[0].replace('Shoulder ', 'Sh. ')).pack(side=tk.LEFT)
            v = ttk.Label(row, text='--', width=8, anchor='e', font=('TkFixedFont', 10))
            v.pack(side=tk.RIGHT)
            self.angle_lbls.append(v)

    def _slider(self, parent, text, lo, hi, init, res):
        var = tk.DoubleVar(value=init)
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, pady=2)
        ttk.Label(row, text=text).pack(anchor='w')
        val = ttk.Label(row, width=5, anchor='e')
        val.pack(side=tk.RIGHT)

        def show(*_):
            v = round(var.get() / res) * res
            var.set(v)
            val.config(text=f'{v:g}')
        ttk.Scale(row, from_=lo, to=hi, variable=var, command=show).pack(
            side=tk.LEFT, fill=tk.X, expand=True)
        show()
        return var

    def _build_plots(self, f):
        self.fig = Figure(figsize=(10, 7.5), dpi=90, constrained_layout=True)
        gs = self.fig.add_gridspec(4, 2, width_ratios=[1.4, 1])
        self.axes, self.plan_lines, self.act_lines = [], [], []
        for i, (label, _, _) in enumerate(CLINICAL):
            ax = self.fig.add_subplot(gs[i, 0])
            ax.set_ylabel('deg')
            ax.set_title(label, fontsize=10, loc='left')
            ax.grid(alpha=0.3)
            self.plan_lines.append(ax.plot([], [], '--', color=PLAN_C, lw=1.5, label='planned')[0])
            self.act_lines.append(ax.plot([], [], '-', color=ACT_C, lw=2, label='measured')[0])
            self.axes.append(ax)
        self.axes[0].legend(loc='upper right', fontsize=8)
        self.axes[-1].set_xlabel('time (s)')
        self.cursors = [ax.axvline(0, color='#888', lw=1, visible=False) for ax in self.axes]

        self.ax3d = self.fig.add_subplot(gs[:, 1], projection='3d')
        self.ax3d.set_title('Hand path (robot frame, m)', fontsize=10)
        self.p3d = self.ax3d.plot([], [], [], '--', color=PLAN_C, lw=1.5, label='planned')[0]
        self.a3d = self.ax3d.plot([], [], [], '-', color=ACT_C, lw=2.5, label='measured')[0]
        self.h3d = self.ax3d.plot([], [], [], 'o', color='k', ms=6, label='hand now')[0]
        self.ax3d.plot([0.073], [-0.203], [0.353], 's', color='gray', ms=7, label='shoulder')
        self.ax3d.legend(loc='upper left', fontsize=8)
        for set_lim, lim in ((self.ax3d.set_xlim, (-0.3, 0.6)), (self.ax3d.set_ylim, (-0.75, 0.15)),
                             (self.ax3d.set_zlim, (-0.3, 0.6))):
            set_lim(*lim)
        self.ax3d.set_xlabel('x (fwd)')
        self.ax3d.set_ylabel('y (left)')
        self.ax3d.set_zlabel('z (up)')
        self.ax3d.view_init(elev=18, azim=-60)

        self.canvas = FigureCanvasTkAgg(self.fig, master=f)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    # ------------------------------------------------------------ actions
    def exercise(self):
        return next(e for e in EXERCISES if e.key == self.ex_var.get())

    def on_select(self):
        e = self.exercise()
        self.desc.config(text=f'{e.description}\n[{e.dof}]')
        self.on_preview()

    def current_q(self):
        return self.ros.q if self.ros.q is not None else HOME

    def make_plan(self):
        return plan(self.exercise(), self.current_q(), rom=self.rom.get() / 100,
                    reps=int(self.reps.get()), cycle=self.cycle.get(), hold=self.hold.get())

    def show_plan(self, p):
        self.plan = p
        self.planned_xyz = hand_path(p.q)
        t = np.concatenate([[0.0], p.t])
        q = np.vstack([self.current_q(), p.q])
        for i, (_, j, f) in enumerate(CLINICAL):
            y = np.array([f(v) for v in q[:, j]])
            self.plan_lines[i].set_data(t, y)
            self.act_lines[i].set_data([], [])
            ax = self.axes[i]
            ax.set_xlim(0, max(t[-1], 1.0))
            ax.set_ylim(min(y.min(), -10) - 10, max(y.max(), 10) + 10)
        for c in self.cursors:
            c.set_visible(False)
        xyz = self.planned_xyz
        self.p3d.set_data(xyz[:, 0], xyz[:, 1])
        self.p3d.set_3d_properties(xyz[:, 2])
        self.a3d.set_data([], [])
        self.a3d.set_3d_properties([])
        self.ros.publish_paths(xyz, None)
        self.canvas.draw_idle()

    def on_preview(self):
        if self.ros.state in ('running', 'sending'):
            return
        self.show_plan(self.make_plan())
        self.ros.state, self.ros.message = 'preview', ''

    def on_start(self):
        if self.ros.state in ('running', 'sending'):
            return
        p = self.make_plan()
        self.show_plan(p)
        self.ros.execute(p)

    def on_home(self):
        if self.ros.state in ('running', 'sending'):
            return
        p = move_plan(self.current_q(), HOME)
        self.show_plan(p)
        self.ros.execute(p)

    def on_stop(self):
        self.ros.stop()

    # ------------------------------------------------------------ refresh
    def refresh(self):
        ros, q = self.ros, self.ros.q
        if q is not None:
            for lbl, (_, j, f) in zip(self.angle_lbls, CLINICAL):
                lbl.config(text=f'{f(q[j]):6.1f} deg')
            hx, hy, hz = hand_path([q])[0]
            self.h3d.set_data([hx], [hy])
            self.h3d.set_3d_properties([hz])

        t_rec, q_rec = ros.recording()
        if len(t_rec) > 1 and self.plan is not None:
            step = max(1, len(t_rec) // 1500)      # keep plotting light
            t_rec, q_rec = t_rec[::step], q_rec[::step]
            for i, (_, j, f) in enumerate(CLINICAL):
                self.act_lines[i].set_data(t_rec, [f(v) for v in q_rec[:, j]])
            xyz = hand_path(q_rec)
            self.a3d.set_data(xyz[:, 0], xyz[:, 1])
            self.a3d.set_3d_properties(xyz[:, 2])
            ros.publish_paths(self.planned_xyz, xyz)

        # status / progress / rep counter
        text = {'idle': 'Idle', 'preview': 'Preview (not executed)',
                'sending': 'Sending trajectory ...', 'running': 'Running',
                'done': 'Done', 'stopped': 'Stopped - holding position',
                'aborted': 'ABORTED - holding position', 'error': 'Error'}.get(ros.state, ros.state)
        el = ros.elapsed()
        if ros.state == 'running' and el is not None and self.plan is not None:
            frac = min(el / self.plan.duration, 1.0)
            self.progress['value'] = frac
            starts = self.plan.rep_starts
            if starts:
                rep = sum(1 for s in starts if el >= s)
                text += (f' - rep {rep}/{len(starts)}' if rep else ' - moving to start')
            for c in self.cursors:
                c.set_xdata([el, el])
                c.set_visible(True)
        elif ros.state == 'done':
            self.progress['value'] = 1.0
        if ros.message:
            text += f'\n{ros.message}'
        # session status for the patient monitor (rehab_monitor)
        ex = self.exercise()
        rep_now = 0
        if el is not None and self.plan is not None and self.plan.rep_starts:
            rep_now = sum(1 for s0 in self.plan.rep_starts if el >= s0)
        ros.status_pub.publish(String(data=json.dumps({
            'state': ros.state, 'exercise': f'{ex.group} {ex.label}',
            'rep': rep_now, 'reps': len(self.plan.rep_starts) if self.plan else None,
            'rom_scale': self.rom.get() / 100})))
        if not ros.client.server_is_ready():
            text += '\n(waiting for trajectory controller - is rehab.launch.py running?)'
        self.status.config(text=f'{self.exercise().group}: {self.exercise().label}\n{text}')

        self.canvas.draw_idle()
        self.root.after(200, self.refresh)

    def on_close(self):
        if self.ros.state == 'running':
            self.ros.stop()
            time.sleep(0.2)
        self.root.destroy()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    ros = UleInterface()
    executor = MultiThreadedExecutor()
    executor.add_node(ros)
    threading.Thread(target=executor.spin, daemon=True).start()
    root = tk.Tk()
    gui = RomGui(root, ros)
    # Ctrl-C in the terminal: stop the arm and close the window
    signal.signal(signal.SIGINT, lambda *_: root.after(0, gui.on_close))
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        ros.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
