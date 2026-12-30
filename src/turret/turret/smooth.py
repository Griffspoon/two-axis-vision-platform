"""Continuous motion: streamed trajectories, target prediction and a rolling sweep.

The old scheme sent one move, waited for ``M400`` (motors fully stopped), let
the camera settle and only then looked again. Here the head never has to stop:

* ``StreamPlanner`` turns a wanted velocity into short overlapping ``G1``
  segments. About ``lead_s`` of travel is kept queued in Marlin, so its
  look-ahead joins the segments at speed. If the host stops sending, Marlin
  brakes by itself at the end of that short queue, so a Stop stays bounded.
* ``PoseHistory`` remembers where the head was at each instant. A frame taken
  while moving is still usable: room angle = head angle at capture + offset
  of the face in the picture.
* ``TargetEstimator`` filters those room angles and estimates how fast the
  person is moving, so the head moves *with* them instead of chasing.
* ``SweepProfile`` pans back and forth across a window without stopping, with
  gentle turnarounds.

No hardware access here; ``motion.py`` sends the segments.
"""
from __future__ import annotations

import collections
import math
import threading


def approach(cur: float, want: float, max_change: float) -> float:
    return cur + max(-max_change, min(max_change, want - cur))


def brake_speed(distance: float, accel: float) -> float:
    """Highest speed from which ``accel`` still stops within ``distance``."""
    return math.sqrt(max(0.0, 2.0 * accel * abs(distance)))


class PoseHistory:
    """(time, pan, tilt) knots of the commanded trajectory, linearly interpolated."""

    def __init__(self, keep_s: float = 3.0):
        self.keep_s = keep_s
        self._k: collections.deque = collections.deque()
        self._lock = threading.Lock()

    def clear(self) -> None:
        with self._lock:
            self._k.clear()

    def add(self, t: float, pan: float, tilt: float) -> None:
        with self._lock:
            while self._k and self._k[-1][0] >= t:
                self._k.pop()
            self._k.append((t, pan, tilt))
            while len(self._k) > 2 and self._k[1][0] < t - self.keep_s:
                self._k.popleft()

    def at(self, t: float) -> tuple[float, float] | None:
        with self._lock:
            if not self._k:
                return None
            if t >= self._k[-1][0]:
                return self._k[-1][1:]
            prev = None
            for knot in reversed(self._k):
                if knot[0] <= t:
                    f = (t - knot[0]) / (prev[0] - knot[0])
                    return (knot[1] + f * (prev[1] - knot[1]), knot[2] + f * (prev[2] - knot[2]))
                prev = knot
            return None             # older than anything remembered

    def velocity(self, t: float, span: float = 0.05) -> tuple[float, float]:
        a, b = self.at(t - span), self.at(t)
        if a is None or b is None:
            return 0.0, 0.0
        return (b[0] - a[0]) / span, (b[1] - a[1]) / span


class StreamPlanner:
    """Integrates wanted velocities into accel-limited, travel-limited segments."""

    def __init__(self, pos, now: float, limits, cfg: dict, history: PoseHistory):
        self.pos = [float(pos[0]), float(pos[1])]
        self.vel = [0.0, 0.0]
        self.sent = list(self.pos)                 # last position given to the board
        self.held_s = 0.0                          # planned time not yet sent
        self.limits = limits                       # ((lo, hi), (lo, hi))
        self.cfg = cfg
        self.hist = history
        self.t_end = now                           # when the queued travel runs out
        history.add(now, *self.pos)

    @property
    def at_rest(self) -> bool:
        return abs(self.vel[0]) < 1e-9 and abs(self.vel[1]) < 1e-9

    def segment_s(self, want) -> float:
        """Long enough that Marlin does not discard the block as too short."""
        base = float(self.cfg["segment_s"])
        need = float("inf")
        for i, spd in enumerate(self.cfg["steps_per_deg"]):
            v = max(abs(self.vel[i]), abs(want[i]))
            if v > 1e-6:
                need = min(need, 8.0 / (v * float(spd)))
        return base if need == float("inf") else min(max(base, need), 2.5 * base)

    def step(self, want, accel, dt: float):
        """Advance by ``dt``. Returns (pan, tilt, feed deg/s), or:

        None     nothing to do, at rest
        "merge"  too few microsteps to time properly; folded into the next segment
        "dwell"  practically still: let the queue run out before planning on
        """
        old_v = list(self.vel)
        for i in (0, 1):
            lo, hi = self.limits[i]
            a = float(accel[i])
            vmax = float(self.cfg["max_speed_deg_s"][i])
            v = max(-vmax, min(vmax, float(want[i])))
            room = (hi - self.pos[i]) if v > 0 else (self.pos[i] - lo)
            room = max(0.0, room - abs(self.vel[i]) * dt)
            v = math.copysign(min(abs(v), brake_speed(room, 0.8 * a)), v)
            nv = approach(self.vel[i], v, a * dt)
            if abs(nv) < 0.05 and abs(v) < 0.05:
                nv = 0.0
            p = self.pos[i] + 0.5 * (self.vel[i] + nv) * dt
            if p <= lo or p >= hi:
                p, nv = min(max(p, lo), hi), 0.0
            self.pos[i], self.vel[i] = p, nv
        move = [self.pos[i] - self.sent[i] for i in (0, 1)]
        d = math.hypot(*move)
        if self.at_rest and max(abs(x) for x in old_v) < 1e-9 and self.held_s == 0.0:
            return None
        self.held_s += dt
        # Marlin drops moves under 6 steps and rushes barely longer ones, which would
        # let the real head run ahead of the plan at every change of direction.
        if max(abs(move[i]) * float(self.cfg["steps_per_deg"][i]) for i in (0, 1)) < 8.0:
            if self.held_s < 0.08 and not self.at_rest:
                return "merge"
            self.t_end += self.held_s
            self.held_s = 0.0
            return "dwell"
        dt, self.held_s = self.held_s, 0.0
        self.sent = list(self.pos)
        # Marlin runs the segment at one speed and needs a moment to change to it;
        # allow for that so the pose estimate does not slowly run ahead of the head.
        fw = float(self.cfg["firmware_accel_deg_s2"])
        v0, v1 = math.hypot(*old_v), math.hypot(*self.vel)
        lag = (v1 - v0) ** 2 / (2.0 * fw * max(v0, v1, 1.0))
        self.t_end += dt + lag
        self.hist.add(self.t_end, *self.pos)
        return self.pos[0], self.pos[1], d / dt

    def idle(self, now: float) -> None:
        """Nothing to send: keep the timeline at the present."""
        self.t_end = max(self.t_end, now)


class TargetEstimator:
    """Alpha-beta filter on the target's room angles (pan, tilt)."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self._lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self.t: float | None = None
            self.x = [0.0, 0.0]
            self.v = [0.0, 0.0]
            self.n = 0

    def update(self, t: float, pan: float, tilt: float, head_vel=None) -> None:
        """``head_vel``: the head's own (pan, tilt) speed when the frame was taken.
        While the head swings much faster than the target, a small error in the
        camera delay looks like target motion, so speed is learned cautiously."""
        z = (pan, tilt)
        with self._lock:
            if self.t is not None and t <= self.t:
                return
            if self.t is None or t - self.t > float(self.cfg["reacquire_s"]):
                self.t, self.x, self.v, self.n = t, list(z), [0.0, 0.0], 1
                return
            dt = t - self.t
            if max(abs(z[i] - self.x[i] - self.v[i] * dt) for i in (0, 1)) > \
                    float(self.cfg["jump_deg"]):
                # too far for one frame: a new position, not a very fast person
                self.t, self.x, self.v, self.n = t, list(z), [0.0, 0.0], 1
                return
            # time-constant form: the same feel at 10 and at 30 frames per second
            alpha = 1.0 - math.exp(-dt / float(self.cfg["filter_s"]))
            beta = alpha * alpha / (2.0 - alpha)
            for i in (0, 1):
                pred = self.x[i] + self.v[i] * dt
                r = z[i] - pred
                self.x[i] = pred + alpha * r
                vm = float(self.cfg["max_target_speed_deg_s"])
                slip = 0.0 if head_vel is None else (head_vel[i] - self.v[i]) / 20.0
                b = beta / (1.0 + slip * slip)
                self.v[i] = max(-vm, min(vm, self.v[i] + b * r / dt))
            self.t = t
            self.n += 1

    def predict(self, t: float):
        """((pan, tilt), (v_pan, v_tilt)) at ``t``; motion fades out when unseen."""
        with self._lock:
            if self.t is None:
                return None
            tau = float(self.cfg["coast_s"])
            age = max(0.0, t - self.t)
            hold = float(self.cfg["predict_s"])     # normal camera + queue delay: full speed
            late = max(0.0, age - hold)
            fade = math.exp(-late / tau)
            reach = min(age, hold) + tau * (1.0 - fade)
            return (tuple(self.x[i] + self.v[i] * reach for i in (0, 1)),
                    tuple(self.v[i] * fade for i in (0, 1)))


def follow_velocity(est: TargetEstimator, planner: StreamPlanner, cfg: dict, window=None):
    """Velocity that matches the target and closes the remaining offset."""
    p = est.predict(planner.t_end)
    if p is None:
        return 0.0, 0.0
    x, v = p
    out = []
    for i in (0, 1):
        goal, speed = x[i], v[i]
        if window is not None:                 # never past the allowed follow window
            lo, hi = window[i]
            if goal <= lo or goal >= hi:
                goal, speed = min(max(goal, lo), hi), 0.0
        e = goal - planner.pos[i]
        # the dead band only stops hunting around a still face; none while they walk
        dead = float(cfg["deadband_deg"]) * max(0.0, 1.0 - abs(speed) / 8.0)
        soft = math.copysign(max(0.0, abs(e) - dead), e)    # no jump at the edge
        ff = speed if abs(speed) > float(cfg["still_speed_deg_s"]) else 0.0
        close = float(cfg["follow_gain"]) * soft
        cap = brake_speed(soft, 0.6 * float(cfg["accel_deg_s2"][i]))
        cmd = ff + max(-cap, min(cap, close))
        if window is not None:                 # leave room to brake at the window edge
            lo, hi = window[i]
            a = 0.6 * float(cfg["accel_deg_s2"][i])
            room = hi - planner.pos[i] if cmd > 0 else planner.pos[i] - lo
            room = max(0.0, room - abs(planner.vel[i]) * float(cfg["segment_s"]))
            if (goal - planner.pos[i]) * cmd < 0 or room < abs(cmd):
                cmd = math.copysign(min(abs(cmd), brake_speed(room, a)), cmd)
        out.append(cmd)
    return out[0], out[1]


class SweepProfile:
    """Endless back-and-forth pan; tilt drifts slowly over its own window."""

    def __init__(self, pan_window, tilt_window, cfg: dict, start):
        self.win = (tuple(sorted(pan_window)), tuple(sorted(tilt_window)))
        self.cfg = cfg
        self.dir = [1, 1]
        for i in (0, 1):                       # go to the farther edge first
            lo, hi = self.win[i]
            self.dir[i] = 1 if hi - start[i] >= start[i] - lo else -1
        pan_w = self.win[0][1] - self.win[0][0]
        tilt_w = self.win[1][1] - self.win[1][0]
        v = float(cfg["sweep_speed_deg_s"])
        self.speed = (v, v * tilt_w / pan_w / float(cfg["sweep_passes_per_tilt"])
                      if pan_w > 1 else 0.3 * v)

    def velocity(self, planner: StreamPlanner):
        a = float(self.cfg["sweep_accel_deg_s2"])
        out = []
        for i in (0, 1):
            lo, hi = self.win[i]
            p, v = planner.pos[i], planner.vel[i]
            if hi - lo < 1.0:                  # flat window: just hold the middle
                e = 0.5 * (lo + hi) - p
                out.append(max(-self.speed[0], min(self.speed[0], 2.0 * e)) if abs(e) > 0.3 else 0.0)
                continue
            # start turning so the edge is just reached (plus one segment of reaction)
            turn = v * v / (2.0 * a) + abs(v) * float(self.cfg["segment_s"])
            if self.dir[i] > 0 and p + (turn if v > 0 else 0) >= hi:
                self.dir[i] = -1
            elif self.dir[i] < 0 and p - (turn if v < 0 else 0) <= lo:
                self.dir[i] = 1
            out.append(self.dir[i] * self.speed[i])
        return out[0], out[1]


def goto_velocity(target, planner: StreamPlanner, speed: float, accel: float):
    e = [target[i] - planner.pos[i] for i in (0, 1)]
    d = math.hypot(*e)
    if d < 0.15:
        return 0.0, 0.0
    v = min(speed, 6.0 * d, brake_speed(d, 0.6 * accel))
    return v * e[0] / d, v * e[1] / d
