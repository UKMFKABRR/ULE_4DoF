#!/usr/bin/env python3
"""Patient feedback monitor for the rehab clinic simulation.

Renders a clinical-style display of the running session and publishes it as an
image on /rehab/monitor_image, which the monitor screen in rehab_room.world shows
(gazebo_ros_video plugin):

  * header: exercise, repetition, session state, elapsed time
  * four strip charts (shoulder abduction, flexion, rotation; elbow flexion):
    target trajectory (blue band) vs measured angle (orange), last `window` seconds
  * current measured angle and range of motion reached in this session

Data: /rehab_trajectory_controller/controller_state (reference + feedback) and
/rehab/status (JSON, published by rehab_controller.py and rom_gui).

Parameters: controller [rehab_trajectory_controller], rate [4.0 Hz],
window [20.0 s], width [800], height [450].
"""
import json
import threading
from collections import deque

import matplotlib
import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .kinematics import CLINICAL

matplotlib.use('Agg')
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.backends.backend_agg import FigureCanvasAgg  # noqa: E402

BG, PANEL, FG, DIM = '#0d1b2a', '#13263a', '#e8f1f8', '#7f97ab'
TARGET_C, ACTUAL_C = '#4cc9f0', '#f8961e'
SHORT = ['Shoulder abduction', 'Shoulder flexion', 'Shoulder rotation (int +)',
         'Elbow flexion']


class RehabMonitor(Node):
    def __init__(self):
        super().__init__('rehab_monitor',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('controller', 'rehab_trajectory_controller')
        self.declare_parameter('rate', 4.0)
        self.declare_parameter('window', 20.0)
        self.declare_parameter('width', 800)
        self.declare_parameter('height', 450)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.window, self.w, self.h = float(g('window')), int(g('width')), int(g('height'))

        self.lock = threading.Lock()
        n = int(self.window * 60) + 10
        self.t = deque(maxlen=n)
        self.ref = deque(maxlen=n)
        self.act = deque(maxlen=n)
        self.rom = [[np.inf, -np.inf] for _ in CLINICAL]   # min/max reached
        self.status = {'state': 'waiting'}
        self.t_session = None

        self.create_subscription(JointTrajectoryControllerState,
                                 f'/{g("controller")}/controller_state', self.on_state, 20)
        self.create_subscription(String, '/rehab/status', self.on_status, 10)
        self.pub = self.create_publisher(Image, '/rehab/monitor_image', 1)

        self.fig = Figure(figsize=(self.w / 100, self.h / 100), dpi=100, facecolor=BG)
        self.canvas = FigureCanvasAgg(self.fig)
        self._build()
        self.create_timer(1.0 / float(g('rate')), self.render)

    # ------------------------------------------------------------ data
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        idx = {j: i for i, j in enumerate(msg.joint_names)}
        ref, fb = msg.reference.positions, msg.feedback.positions
        if not ref or not fb:
            return
        r, a = [], []
        for _, joint, f in CLINICAL:
            i = idx.get(f'Rev{joint + 1}')
            r.append(f(ref[i]) if i is not None else np.nan)
            a.append(f(fb[i]) if i is not None else np.nan)
        now = self.now()
        if now <= 0.0:                       # no /clock yet
            return
        with self.lock:
            if self.t and now < self.t[-1]:  # simulation reset: start a new plot
                self.t.clear()
                self.ref.clear()
                self.act.clear()
            self.t.append(now)
            self.ref.append(r)
            self.act.append(a)
            if self.status.get('state') in ('exercising', 'running'):
                for k, v in enumerate(a):
                    self.rom[k][0] = min(self.rom[k][0], v)
                    self.rom[k][1] = max(self.rom[k][1], v)

    def on_status(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            prev = self.status.get('state')
            self.status = st
            if st.get('state') in ('homing', 'positioning', 'running') and \
                    prev in (None, 'waiting', 'idle', 'done', 'stopped', 'preview'):
                self.t_session = self.now()
                self.rom = [[np.inf, -np.inf] for _ in CLINICAL]

    # ------------------------------------------------------------ drawing
    def _build(self):
        f = self.fig
        self.header = f.text(0.02, 0.93, '', color=FG, fontsize=15, weight='bold')
        self.sub = f.text(0.02, 0.875, '', color=DIM, fontsize=10)
        self.clock = f.text(0.98, 0.93, '', color=FG, fontsize=15, ha='right', weight='bold')
        self.badge = f.text(0.98, 0.875, '', color=BG, fontsize=10, ha='right', weight='bold',
                            bbox=dict(boxstyle='round,pad=0.3', fc='#90be6d', ec='none'))
        gs = f.add_gridspec(2, 2, left=0.06, right=0.98, top=0.82, bottom=0.08,
                            hspace=0.45, wspace=0.18)
        self.axes, self.lt, self.la, self.val = [], [], [], []
        for k in range(4):
            ax = f.add_subplot(gs[k // 2, k % 2], facecolor=PANEL)
            ax.set_title(SHORT[k], color=FG, fontsize=10, loc='left')
            ax.tick_params(colors=DIM, labelsize=8)
            for sp in ax.spines.values():
                sp.set_color('#24405c')
            ax.grid(color='#24405c', lw=0.6)
            ax.set_ylabel('deg', color=DIM, fontsize=8)
            # target as a wide translucent band, patient on top: both stay visible
            # when the patient tracks the target closely
            self.lt.append(ax.plot([], [], '-', color=TARGET_C, lw=7, alpha=0.45,
                                   solid_capstyle='round', label='target', zorder=2)[0])
            self.la.append(ax.plot([], [], '-', color=ACTUAL_C, lw=2.2, label='patient',
                                   zorder=3)[0])
            self.val.append(ax.text(0.98, 0.9, '', transform=ax.transAxes, ha='right',
                                    va='top', color=ACTUAL_C, fontsize=12, weight='bold'))
            self.axes.append(ax)
        leg = self.axes[1].legend(loc='lower right', fontsize=7, facecolor=PANEL,
                                  edgecolor='#24405c')
        for t in leg.get_texts():
            t.set_color(FG)
        for ax in self.axes[2:]:
            ax.set_xlabel('time (s)', color=DIM, fontsize=8)

    def render(self):
        with self.lock:
            if not self.t:
                t, ref, act = np.zeros(0), np.zeros((0, 4)), np.zeros((0, 4))
            else:
                t, ref, act = np.array(self.t), np.array(self.ref), np.array(self.act)
            st, t_session, rom = dict(self.status), self.t_session, [r[:] for r in self.rom]
        now = self.now()

        ex = st.get('exercise') or ''
        state = st.get('state', 'waiting')
        self.header.set_text(f'ULE Rehabilitation  |  {ex.replace("_", " ").title() or "Ready"}')
        rep, reps = st.get('rep', 0), st.get('reps')
        rom_s = st.get('rom_scale')
        sub = f'Repetition {rep} / {reps}' if reps else 'Repetition -'
        if rom_s is not None:
            sub += f'   |   Range of motion {float(rom_s):.0%}'
        self.sub.set_text(sub + '   |   keep the orange line in the blue band')
        el = now - t_session if t_session is not None else 0.0
        self.clock.set_text(f'{int(el // 60):02d}:{int(el % 60):02d}')
        colour = {'exercising': '#90be6d', 'running': '#90be6d', 'resting': '#f9c74f',
                  'holding': '#f94144', 'stopped': '#f94144', 'aborted': '#f94144',
                  'done': '#4cc9f0'}.get(state, '#7f97ab')
        self.badge.set_text(f' {state.upper()} ')
        self.badge.get_bbox_patch().set_facecolor(colour)

        m = t > now - self.window
        x = t[m] - now
        for k, ax in enumerate(self.axes):
            self.lt[k].set_data(x, ref[m, k] if len(x) else [])
            self.la[k].set_data(x, act[m, k] if len(x) else [])
            ax.set_xlim(-self.window, 0)
            if m.any() and np.isfinite(act[m, k][-1]):
                vals = np.concatenate([ref[m, k], act[m, k]])
                lo, hi = np.nanmin(vals), np.nanmax(vals)
                pad = max(10.0, 0.15 * (hi - lo))
                ax.set_ylim(lo - pad, hi + pad)
                cur = act[m, k][-1] + 0.0
                txt = f'{round(cur) + 0:d}\N{DEGREE SIGN}'
                if np.isfinite(rom[k][0]):
                    lo_r, hi_r = round(rom[k][0]) + 0, round(rom[k][1]) + 0
                    txt += f'\nROM {lo_r:d} to {hi_r:d}\N{DEGREE SIGN}'
                self.val[k].set_text(txt)

        self.canvas.draw()
        buf = np.asarray(self.canvas.buffer_rgba())[:, :, :3]
        img = Image()
        img.header.stamp = self.get_clock().now().to_msg()
        img.header.frame_id = 'rehab_monitor'
        img.height, img.width = buf.shape[:2]
        img.encoding, img.is_bigendian, img.step = 'rgb8', 0, buf.shape[1] * 3
        img.data = np.ascontiguousarray(buf).tobytes()
        self.pub.publish(img)


def main():
    rclpy.init()
    node = RehabMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
