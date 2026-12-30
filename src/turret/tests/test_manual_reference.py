"""Manual reference mode (no Hall sensors) and the face-follow limits around center."""
import json
import time
from pathlib import Path

import pytest

import turret.app as appmod
from turret.config import DEFAULT_CONFIG, deep_merge, motion_config_problems
from turret.motion import MotionController
from turret.observation import FOLLOWING

from test_app_integration import FakeCamera, ScriptedDetector, wait_for
from test_follow import install_virtual_face

APP_DIR = Path(__file__).resolve().parents[1]

MANUAL = {
    "controller": {"port": "SIM", "boot_wait_s": 3.0},
    "reference_mode": "manual",
    "axes": {"pan": {"min_deg": -180, "max_deg": 180},
             "tilt": {"min_deg": -90, "max_deg": 90}},
    "motion": {"goto_speed_deg_s": 120},
}


def test_manual_mode_needs_no_homing_values():
    cfg = deep_merge(DEFAULT_CONFIG, MANUAL)
    assert motion_config_problems(cfg) == []
    hall = deep_merge(DEFAULT_CONFIG, {**MANUAL, "reference_mode": "hall"})
    assert any("homing" in p for p in motion_config_problems(hall))


def test_motion_manual_reference_jog_and_rezero():
    cfg = deep_merge(DEFAULT_CONFIG, MANUAL)
    m = MotionController(cfg)
    done = []
    m.on_job_done = lambda k, ok, msg: done.append((k, ok, msg))
    r = []
    m.connect_async("SIM", lambda ok, msg: r.append(ok))
    assert wait_for(lambda: r, timeout=8) and r == [True]
    # connect position is the reference: jog works straight away
    assert m.referenced_all() and m.pos == {"pan": 0.0, "tilt": 0.0}
    assert m.stationary_pose() == (0.0, 0.0)
    tok = m.acquire("manual")
    ok, msg = m.request_home(tok)
    assert not ok and "manual" in msg
    assert m.request_step(tok, "pan", 1, 5)[0]
    assert wait_for(lambda: len(done) == 1, timeout=10)
    assert m.pos["pan"] == pytest.approx(5.0)
    # set reference here: logical position back to 0 without moving
    from turret.simulator import SimMarlin
    phys_before = dict(SimMarlin.last_instance.phys)
    assert m.request_set_reference(tok)[0]
    assert wait_for(lambda: len(done) == 2, timeout=10)
    assert done[-1][0] == "reference" and done[-1][1]
    assert m.pos == {"pan": 0.0, "tilt": 0.0}
    assert SimMarlin.last_instance.phys == phys_before
    m.shutdown()


@pytest.fixture
def core(tmp_path, monkeypatch):
    monkeypatch.setattr(appmod, "CameraWorker", FakeCamera)
    cfg = dict(MANUAL)
    cfg["camera"] = {"device": 0, "settle_s": 0.2}
    cfg["follow"] = {"hfov_deg": 60.0, "lost_s": 0.6, "speed_deg_s": 90.0,
                     "limit_pan_deg": 10.0, "limit_tilt_deg": 5.0}
    (tmp_path / "config.json").write_text(json.dumps(cfg))
    # a center left over from an earlier session must not survive a manual-reference connect
    (tmp_path / "settings.json").write_text(json.dumps({"center": {"pan": 7, "tilt": 3},
                                                        "hold_s": 1, "idle_s": 2}))
    c = appmod.AppCore(tmp_path, APP_DIR)
    c.pipeline.detector = ScriptedDetector()
    yield c
    c.shutdown()


def test_manual_center_and_follow_limits(core, monkeypatch):
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    assert wait_for(lambda: core.settings.center() is None and core.mode == appmod.SETUP,
                    timeout=5), core.mode
    with pytest.raises(appmod.UserError):
        core.home_and_center()

    # manual control: jog without any homing, then make this view the center
    core.take_manual()
    assert wait_for(lambda: not core.jog_blockers(), timeout=5), core.jog_blockers()
    core.manual_step("pan", 1, 5.0)
    assert wait_for(lambda: core.motion.stationary_pose() == pytest.approx((5.0, 0.0)), timeout=10)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    assert core.motion.pos == {"pan": 0.0, "tilt": 0.0}

    # follow limits are editable and validated
    with pytest.raises(appmod.UserError):
        core.set_follow_limits("-1", "5")
    core.set_follow_limits("10", "5")
    saved = json.loads((core.data_dir / "config.json").read_text())
    assert saved["follow"]["limit_pan_deg"] == 10.0 and saved["follow"]["limit_tilt_deg"] == 5.0

    # a face far outside the window: follow turns toward it but stops at center ± limit
    monkeypatch.setattr(type(core.faces), "can_recognize", property(lambda self: True))
    monkeypatch.setattr(core.storage, "template_counts", lambda: {"Griffin": 5})
    from turret.simulator import SimMarlin
    phys0 = dict(SimMarlin.last_instance.phys)          # physical angle at the new center
    world = {"pan": phys0["X"] + 25.0, "tilt": phys0["Y"] + 12.0}
    install_virtual_face(core, world)
    core.set_follow_target("Griffin")
    core.resume_automatic()
    assert wait_for(lambda: core.obs.state == FOLLOWING, timeout=10), core.obs.state
    margin = float(core.cfg["follow"]["limit_margin_deg"])

    def pinned():
        p = (core.motion.pos["pan"], core.motion.pos["tilt"])
        return p is not None and p[0] == pytest.approx(10 - margin, abs=0.6) \
            and p[1] == pytest.approx(5 - margin, abs=0.6)
    assert wait_for(pinned, timeout=20), core.motion.pos
    time.sleep(1.0)
    p = core.motion.stationary_pose() or (core.motion.pos["pan"], core.motion.pos["tilt"])
    assert p[0] <= 10.0 + 1e-6 and p[1] <= 5.0 + 1e-6      # never beyond the window

    # a narrower window takes effect on the next correction
    core.set_follow_limits("4", "2")
    world["pan"], world["tilt"] = phys0["X"] - 12.0, phys0["Y"] - 8.0   # still in view

    def pinned_narrow():
        p = (core.motion.pos["pan"], core.motion.pos["tilt"])
        return p is not None and p[0] == pytest.approx(-4 + margin, abs=0.6) \
            and p[1] == pytest.approx(-2 + margin, abs=0.6)
    assert wait_for(pinned_narrow, timeout=20), core.motion.pos
    assert core.motion.pos["pan"] >= -4.0 - 1e-6 and core.motion.pos["tilt"] >= -2.0 - 1e-6


def test_set_center_after_reconnect(core):
    """A reconnect (e.g. after a USB drop) must not leave Set center refusing with a stale owner."""
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.take_manual()
    core.connect_controller("SIM")                      # reconnect replaces the motion owner
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None
                    and not core.motion.valid(core.token), timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)


# ------------------------------------------------------------- scan sweep
def test_scan_stops_cover_window_in_serpentine_order():
    from turret.observation import scan_stops
    st = scan_stops({"pan": (-45, 45), "tilt": (-20, 20)}, 66.0, 40.1, 1.5)
    assert [(s["pan"], s["tilt"]) for s in st] == [
        (-45, 20), (0, 20), (45, 20), (45, 0), (0, 0), (-45, 0), (-45, -20), (0, -20), (45, -20)]
    assert all(s["dwell_s"] == 1.5 for s in st)
    # a zero-width axis gives a single row/column at its middle
    one = scan_stops({"pan": (-10, 10), "tilt": (5, 5)}, 66.0, 40.0, 1.0)
    assert [(s["pan"], s["tilt"]) for s in one] == [(-10, 5), (10, 5)]
    # neighbouring views always overlap: spacing never exceeds the field of view
    wide = scan_stops({"pan": (-170, 170), "tilt": (-60, 60)}, 50.0, 30.0, 1.0)
    pans = sorted({s["pan"] for s in wide})
    assert max(b - a for a, b in zip(pans, pans[1:])) <= 50.0 * 0.75 + 1e-6


def test_lost_person_triggers_window_scan_until_found(core, monkeypatch):
    core.cfg["smooth"]["enabled"] = False
    core.body_on = True
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    core.set_follow_limits("45", "20")
    core.cfg["sweep"]["scan_dwell_s"] = 0.6
    core.cfg["sweep"]["scan_speed_deg_s"] = 120.0
    monkeypatch.setattr(type(core.faces), "can_recognize", property(lambda self: True))
    monkeypatch.setattr(core.storage, "template_counts", lambda: {"Griffin": 5})
    from turret.simulator import SimMarlin
    phys0 = dict(SimMarlin.last_instance.phys)
    world = {"pan": phys0["X"] + 8.0, "tilt": phys0["Y"]}
    install_virtual_face(core, world)
    core.set_follow_target("Griffin")
    core.start_monitoring()
    assert wait_for(lambda: core.obs.state == FOLLOWING, timeout=10), core.obs.state

    # they walk out of view: hold, then a scan of the whole window
    world["pan"] = None
    from turret.observation import SWEEP
    assert wait_for(lambda: core.obs.state == SWEEP and core.sweep is not None, timeout=10), \
        core.obs.state
    assert len(core.sweep.stops) == 9 and core.sweep_note.startswith("Scanning")
    visited = set()

    def track():
        p = core.motion.stationary_pose()
        if p is not None:
            visited.add((round(p[0]), round(p[1])))
        return False
    wait_for(track, timeout=6)
    assert len(visited) >= 3, visited                     # it is really moving between views

    # they reappear near the right edge of the window, out of the current view: found again
    world["pan"], world["tilt"] = phys0["X"] + 42.0, phys0["Y"] - 15.0
    assert wait_for(lambda: core.obs.state == FOLLOWING, timeout=40), core.obs.state
    hist = [(h["event_type"], h["reason"]) for h in core.storage.history()]
    assert any(e == "sweep start" and "Scanning around center" in r for e, r in hist)
    p = core.motion.pos
    assert -45.0 <= p["pan"] <= 45.0 and -20.0 <= p["tilt"] <= 20.0


def test_scan_stops_for_someone_else(core, monkeypatch):
    core.cfg["smooth"]["enabled"] = False
    core.body_on = True
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    core.set_follow_limits("45", "20")
    core.cfg["sweep"]["scan_dwell_s"] = 0.6
    core.cfg["sweep"]["scan_speed_deg_s"] = 120.0
    core.start_monitoring()
    from turret.observation import OCCUPIED, SWEEP
    # empty room: Idle watch times out (idle_s = 2 in the fixture) and the scan starts
    assert wait_for(lambda: core.obs.state == SWEEP and core.sweep is not None, timeout=15), \
        core.obs.state
    core.pipeline.detector.x = 320                     # an unrecognised person walks in
    assert wait_for(lambda: core.obs.state == OCCUPIED, timeout=15), core.obs.state
    assert core.sweep is None


def test_sweep_window_pan_only_30(core):
    """Sweep window ±30° pan, 0° tilt: three views across at center height, independent of
    the follow limits."""
    core.cfg["smooth"]["enabled"] = False
    core.body_on = True
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    core.set_follow_limits("10", "5")
    core.set_sweep_window("30", "0")
    saved = json.loads((core.data_dir / "config.json").read_text())
    assert saved["sweep"]["scan_pan_deg"] == 30.0 and saved["sweep"]["scan_tilt_deg"] == 0.0
    st = core._scan_stops()
    assert [(s["pan"], s["tilt"]) for s in st] == [(-30.0, 0.0), (0.0, 0.0), (30.0, 0.0)]
    with pytest.raises(appmod.UserError):
        core.set_sweep_window("abc", "0")
    core.cfg["sweep"]["scan_dwell_s"] = 0.4
    core.cfg["sweep"]["scan_speed_deg_s"] = 120.0
    core.start_monitoring()
    from turret.observation import SWEEP
    assert wait_for(lambda: core.obs.state == SWEEP and core.sweep is not None, timeout=15)
    seen = set()

    def track():
        p = core.motion.stationary_pose()
        if p is not None:
            seen.add((round(p[0]), round(p[1])))
        return {(-30, 0), (30, 0)} <= seen
    assert wait_for(track, timeout=20), seen                # reaches both ends
    assert all(t == 0 and -30 <= p <= 30 for p, t in seen), seen


def test_faces_only_presence_ignores_body_boxes(core, monkeypatch):
    core.cfg["smooth"]["enabled"] = False
    core.body_on = True
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    core.set_sweep_window("30", "0")
    core.cfg["sweep"]["scan_dwell_s"] = 0.5
    core.cfg["sweep"]["scan_speed_deg_s"] = 120.0
    monkeypatch.setattr(type(core.faces), "can_detect", property(lambda self: True))
    core.set_presence_source(True)
    saved = json.loads((core.data_dir / "config.json").read_text())
    assert saved["presence"]["source"] == "faces"
    from turret.simulator import SimMarlin
    phys0 = dict(SimMarlin.last_instance.phys)
    world = {"pan": None, "tilt": phys0["Y"]}
    install_virtual_face(core, world)
    core.start_monitoring()
    from turret.observation import OCCUPIED, SWEEP
    assert wait_for(lambda: core.obs.state == SWEEP and core.sweep is not None, timeout=15)
    # a body box alone (green box) does not stop the sweep
    core.pipeline.detector.x = 320
    stops = set()

    def moving_on():
        p = core.motion.stationary_pose()
        if p is not None:
            stops.add(round(p[0]))
        return core.obs.state == SWEEP and {-30, 30} <= stops
    assert wait_for(moving_on, timeout=20), (core.obs.state, stops)
    # a face in view does
    world["pan"] = phys0["X"]
    assert wait_for(lambda: core.obs.state == OCCUPIED, timeout=20), core.obs.state
    # switching back restores body-box presence
    core.set_presence_source(False)
    assert json.loads((core.data_dir / "config.json").read_text())["presence"]["source"] == "bodies"


def test_diagonal_scan_moves_both_axes_and_covers_every_view():
    from turret.observation import scan_stops
    for win, pans, tilts in (({"pan": (-30, 30), "tilt": (-15, 15)}, 3, 2),
                             ({"pan": (-45, 45), "tilt": (-20, 20)}, 3, 3)):
        st = scan_stops(win, 66.0, 40.1, 1.0, pattern="diagonal")
        pts = [(s["pan"], s["tilt"]) for s in st]
        assert len(pts) == len(set(pts)) == pans * tilts        # every view exactly once
        both = sum(1 for a, b in zip(pts, pts[1:]) if a[0] != b[0] and a[1] != b[1])
        turns = tilts - 1                                         # pass ends: tilt-only steps
        assert both == len(pts) - 1 - turns
    # a single tilt row falls back to a plain pan sweep
    flat = scan_stops({"pan": (-30, 30), "tilt": (0, 0)}, 66.0, 40.1, 1.0, pattern="diagonal")
    assert [(s["pan"], s["tilt"]) for s in flat] == [(-30, 0), (0, 0), (30, 0)]


def test_continuous_sweep_uses_window_and_finds_person(core, monkeypatch):
    """Laptop setup: manual center, sweep window from the app, faces only, body detector off."""
    assert wait_for(lambda: core.motion.connected and core.motion.stationary_pose() is not None,
                    timeout=30)
    core.set_current_as_center()
    assert wait_for(lambda: core.settings.center() == (0.0, 0.0), timeout=10)
    core.set_follow_limits("60", "60")
    core.set_sweep_window("30", "15")
    monkeypatch.setattr(type(core.faces), "can_recognize", property(lambda self: True))
    monkeypatch.setattr(core.storage, "template_counts", lambda: {"Griffin": 5})
    from turret.observation import SWEEP
    from turret.simulator import SimMarlin
    sim = SimMarlin.last_instance
    phys0 = dict(sim.phys)
    world = {"pan": None, "tilt": 0.0}
    install_virtual_face(core, world)
    core.set_follow_target("Griffin")
    core.start_monitoring()
    assert wait_for(lambda: core.obs.state == SWEEP, timeout=15), core.obs.state
    assert "Continuous" in core.sweep_note
    pans, tilts = [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 14:
        pans.append(sim.phys["X"] - phys0["X"])
        tilts.append(sim.phys["Y"] - phys0["Y"])
        time.sleep(0.02)
    assert min(pans) < -27 and max(pans) > 27 and max(map(abs, pans)) < 30.5
    assert max(tilts) - min(tilts) > 10 and max(map(abs, tilts)) < 15.5
    still = sum(1 for a, b in zip(pans[50:], pans[55:]) if abs(a) < 24 and abs(b - a) < 0.5)
    assert still == 0                                      # never pauses mid-room
    core.set_sweep_window("10", "0")                       # edits apply while sweeping
    assert wait_for(lambda: core.sweep_profile.win[0] == (-10.0, 10.0), timeout=2)
    world["pan"], world["tilt"] = phys0["X"] + 25.0, phys0["Y"] + 5.0
    assert wait_for(lambda: core.obs.state == FOLLOWING, timeout=20), core.obs.state
    assert wait_for(lambda: abs(sim.phys["X"] - world["pan"]) < 1.5
                    and abs(sim.phys["Y"] - world["tilt"]) < 1.5, timeout=5), sim.phys
