"""Continuous motion: no stops while tracking or sweeping, bounded Stop, body detector off."""
import math
import time

import numpy as np
import pytest

import turret.app as appmod
from turret.config import DEFAULT_CONFIG
from turret.follow import FaceFollower
from turret.observation import FOLLOWING, SWEEP
from turret.simulator import SimMarlin
from turret.smooth import PoseHistory, StreamPlanner, TargetEstimator

from test_app_integration import wait_for
from test_follow import _Res, core, install_virtual_face  # noqa: F401 (fixture)
from test_motion_sim import connected, make_cfg, wait

SC = DEFAULT_CONFIG["smooth"]


def record(seconds, axis="X"):
    sim, t, x = SimMarlin.last_instance, [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        with sim._lock:
            x.append(sim.phys[axis])
        t.append(time.monotonic() - t0)
        time.sleep(0.005)
    g = np.arange(0, seconds - 0.05, 0.02)
    p = np.interp(g, t, x)
    return p, np.diff(p) / 0.02


def test_planner_respects_limits_and_accel():
    pl = StreamPlanner((0, 0), 0.0, ((-10, 10), (-5, 5)), SC, PoseHistory())
    last = 0.0
    for _ in range(400):
        pl.step((120, 80), (500, 400), 0.04)
        assert abs(pl.vel[0] - last) <= 500 * 0.04 + 1e-6 or pl.pos[0] >= 10 - 1e-6
        last = pl.vel[0]
        assert -10 <= pl.pos[0] <= 10 and -5 <= pl.pos[1] <= 5
    assert pl.pos[0] > 9.5


def test_pose_history_interpolates():
    h = PoseHistory()
    h.add(1.0, 0, 0)
    h.add(2.0, 10, 4)
    assert h.at(1.5) == (5, 2) and h.at(3.0) == (10, 4) and h.at(0.5) is None


def test_estimator_learns_speed_and_ignores_jumps():
    e = TargetEstimator(SC)
    for k in range(60):
        e.update(k / 30, 20 * k / 30, 0.0)
    x, v = e.predict(59 / 30 + 0.2)
    assert v[0] == pytest.approx(20, abs=1.5) and x[0] == pytest.approx(20 * (59 / 30 + 0.2), abs=1)
    e.update(2.0, 80.0, 0.0)
    assert e.predict(2.0)[1] == (0.0, 0.0)
    assert abs(e.predict(30.0)[1][0]) < 1e-6


def test_lock_keeps_unrecognised_face_near_prediction():
    from turret.pipeline import FaceInfo
    f = FaceFollower(dict(DEFAULT_CONFIG["follow"]))
    f.label = "Griffin"
    box = (300, 220, 40, 40)
    assert f.observe_moving(_Res([FaceInfo(box, .9, "Griffin", .6)], mono=1.0), (0, 0), None, SC)
    blur = FaceInfo(box, .9, None, .2)
    assert f.observe_moving(_Res([blur], mono=1.5), (0, 0), (0, 0), SC)
    assert f.observe_moving(_Res([blur], mono=1.5), (0, 0), (30, 0), SC) is None     # elsewhere
    assert f.observe_moving(_Res([blur, blur], mono=1.5), (0, 0), (0, 0), SC) is None  # two faces
    assert f.observe_moving(_Res([blur], mono=9.0), (0, 0), (0, 0), SC) is None      # too long ago


def test_stop_during_stream_is_bounded():
    m, done = connected(make_cfg())
    tok = m.acquire("t")
    m.request_home(tok)
    wait(done)
    m.request_goto(tok, 150, 0, speed=100)
    time.sleep(0.9)
    sim = SimMarlin.last_instance
    x0 = sim.phys["X"]
    m.stop()
    assert wait_for(lambda: m.last_stop == "confirmed", timeout=3)
    assert sim.phys["X"] - x0 < 100 * 0.25
    assert abs(m.pos["pan"] - sim.logical["X"]) < 0.02
    m.shutdown()


def test_sweep_never_stops_and_hands_over_to_follow(core, monkeypatch):  # noqa: F811
    assert wait_for(lambda: core.mode == appmod.STANDBY and core.motion.stationary_pose()
                    is not None, timeout=30)
    assert not core.body_on and core.pipeline.detector is not None
    monkeypatch.setattr(type(core.faces), "can_recognize", property(lambda self: True))
    monkeypatch.setattr(core.storage, "template_counts", lambda: {"Griffin": 5})
    core.cfg["smooth"].update(sweep_pan_deg=[-40, 40], sweep_tilt_deg=[-5, 5])
    world = {"pan": None, "tilt": 0.0}
    install_virtual_face(core, world)
    core.set_follow_target("Griffin")
    core.start_monitoring()
    assert wait_for(lambda: core.obs.state == SWEEP, timeout=15), core.obs.state
    time.sleep(1.0)
    p, v = record(8.0)
    turning = np.abs(np.abs(p) - 40) < 8
    mid = np.abs(p) < 30
    assert mid.sum() > 100 and turning.any()
    assert np.abs(v[mid[:-1]]).min() > 15, "stopped in the middle of the sweep"
    # target appears: tracking starts without the head stopping first
    world["pan"], world["tilt"] = 0.0, 3.0
    assert wait_for(lambda: core.obs.state == FOLLOWING, timeout=10)
    phys = SimMarlin.last_instance.phys
    assert wait_for(lambda: abs(phys["X"]) < 1.5 and abs(phys["Y"] - 3) < 1.5, timeout=4), phys
    core.pause_monitoring() if hasattr(core, "pause_monitoring") else core.motion.stop()
    assert wait_for(lambda: core.motion.stationary_pose() is not None, timeout=4)
