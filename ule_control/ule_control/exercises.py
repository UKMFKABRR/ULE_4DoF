"""Range-of-motion (ROM) exercise library and trajectory planner.

Every repetition goes  A -> B (hold) -> A  along a minimum-jerk profile, or
follows a closed path for circular exercises. `rom` (0.1..1.0) scales the
excursion about the exercise's neutral pose, so a lower value gives a gentler,
smaller movement.
"""
import math
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np

from .kinematics import HOME, R1, R2, R3, R5, clamp


def pose(**joints):
    """Joint vector from keyword angles, e.g. pose(R2=-1.9, R3=1.2)."""
    q = HOME.copy()
    idx = {'R1': R1, 'R2': R2, 'R3': R3, 'R4': 3, 'R5': R5}
    for k, v in joints.items():
        q[idx[k]] = v
    return q


def min_jerk(tau):
    tau = np.clip(tau, 0.0, 1.0)
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


@dataclass
class Exercise:
    key: str
    group: str            # 'Shoulder' or 'Elbow'
    label: str
    dof: str              # anatomical DoF(s) exercised
    description: str
    neutral: np.ndarray   # pose the ROM is scaled about
    a: np.ndarray         # start / return pose (at rom = 1)
    b: Optional[np.ndarray] = None   # far end pose (point-to-point exercises)
    # closed path: (phase 0..1, rom) -> joint vector; used instead of a/b
    path: Optional[Callable] = field(default=None, repr=False)

    def scaled(self, q, rom):
        return clamp(self.neutral + rom * (q - self.neutral))

    def start(self, rom):
        return self.path(0.0, rom) if self.path else self.scaled(self.a, rom)

    def rep(self, t, rom, cycle, hold):
        """Pose at time t (0 .. cycle + hold) within one repetition."""
        if self.path:
            return clamp(self.path(min_jerk(t / cycle), rom))
        a, b, half = self.scaled(self.a, rom), self.scaled(self.b, rom), cycle / 2
        if t < half:
            s = min_jerk(t / half)
        elif t < half + hold:
            s = 1.0
        else:
            s = 1.0 - min_jerk((t - half - hold) / half)
        return a + (b - a) * s


def _circumduction(phase, rom):
    # Ellipse in (abduction, flexion), elbow slightly bent; starts at the
    # least-abducted point and goes forward -> out -> back.
    c_abd, c_flex, r_abd, r_flex = -0.5, -0.8, 0.45 * rom, 0.7 * rom
    ang = 2 * math.pi * phase
    return pose(R1=c_abd + r_abd * math.cos(ang), R2=c_flex - r_flex * math.sin(ang), R3=0.6)


ELBOW_STRAIGHTISH = 1.2  # Rev3 ~ 21 deg elbow flexion: arm almost straight

EXERCISES = [
    Exercise('shoulder_flexion', 'Shoulder', 'Flexion / extension',
             'shoulder flexion-extension (sagittal plane)',
             'Raise the near-straight arm forward and up, then lower it.',
             neutral=pose(R3=ELBOW_STRAIGHTISH), a=pose(R3=ELBOW_STRAIGHTISH),
             b=pose(R2=-1.9, R3=ELBOW_STRAIGHTISH)),
    Exercise('shoulder_abduction', 'Shoulder', 'Abduction / adduction',
             'shoulder abduction-adduction (frontal plane)',
             'Lift the near-straight arm out to the side, then bring it back.',
             neutral=pose(R3=ELBOW_STRAIGHTISH), a=pose(R3=ELBOW_STRAIGHTISH),
             b=pose(R1=-1.1, R3=ELBOW_STRAIGHTISH)),
    Exercise('shoulder_rotation', 'Shoulder', 'Internal / external rotation',
             'shoulder internal-external rotation (transverse plane)',
             'Elbow at 90 deg by the side: swing the forearm outwards, then in '
             'towards the stomach.',
             neutral=pose(), a=pose(R5=-0.95), b=pose(R5=0.7)),
    Exercise('shoulder_circumduction', 'Shoulder', 'Circumduction (combined)',
             'shoulder flexion + abduction combined',
             'Trace a smooth circle with the arm: forward, out to the side, '
             'back and in.',
             neutral=pose(R1=-0.5, R2=-0.8, R3=0.6), a=pose(), path=_circumduction),
    Exercise('elbow_flexion', 'Elbow', 'Flexion / extension',
             'elbow flexion-extension',
             'Upper arm by the side: straighten the elbow, then bend it fully.',
             neutral=pose(R3=0.4), a=pose(R3=1.4), b=pose(R3=-0.6)),
]
BY_KEY = {e.key: e for e in EXERCISES}


@dataclass
class Plan:
    t: np.ndarray        # (N,) seconds from trajectory start
    q: np.ndarray        # (N, 5) joint positions
    qd: np.ndarray       # (N, 5) joint velocities
    rep_starts: list     # start time of each repetition (after the approach)
    exercise: Exercise

    @property
    def duration(self):
        return float(self.t[-1])


def plan(ex, q_now, rom=0.8, reps=3, cycle=6.0, hold=1.0, approach=3.0, dt=0.05):
    """Approach from q_now to the exercise start, then `reps` repetitions."""
    rom = float(np.clip(rom, 0.1, 1.0))
    if ex.path:
        hold = 0.0
    q0, qs = clamp(np.asarray(q_now, float)), ex.start(rom)
    ts, qs_list = [], []

    n = max(2, int(round(approach / dt)))
    for i in range(1, n + 1):          # t = 0 (current pose) is implicit
        tau = i / n
        ts.append(tau * approach)
        qs_list.append(q0 + (qs - q0) * min_jerk(tau))

    rep_len = cycle + hold
    rep_starts = []
    m = max(2, int(round(rep_len / dt)))
    for r in range(reps):
        t_rep = approach + r * rep_len
        rep_starts.append(t_rep)
        for i in range(1, m + 1):
            t = i * rep_len / m
            ts.append(t_rep + t)
            qs_list.append(ex.rep(t, rom, cycle, hold))
    t = np.array(ts)
    q = np.array(qs_list)
    qd = np.gradient(q, t, axis=0)
    qd[-1] = 0.0
    return Plan(t, q, qd, rep_starts, ex)


def move_plan(q_now, q_target, duration=3.0, dt=0.05):
    """Plain min-jerk move (e.g. to HOME)."""
    q0, q1 = clamp(np.asarray(q_now, float)), clamp(np.asarray(q_target, float))
    n = max(2, int(round(duration / dt)))
    t = np.linspace(duration / n, duration, n)
    q = np.array([q0 + (q1 - q0) * min_jerk(ti / duration) for ti in t])
    qd = np.gradient(q, t, axis=0)
    qd[-1] = 0.0
    return Plan(t, q, qd, [], None)
