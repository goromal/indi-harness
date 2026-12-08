"""Pure-logic tests for the flatness outer loop trajectory server (no rclpy): origin
shifting, trajectory-clock latching, battery case-switching, the ready-file
protocol that drives battery mode / the setpoint-staleness fallback, and the
takeoff-point latch for contingency routes."""
import json
import numpy as np
import pytest
from indi_harness.offboard.traj_server import RAMP_S, HomeLatch, TrajServer, read_ready
from indi_harness.sitl.baseline import BATTERY

CASES = {c.name: c for c in BATTERY}


def test_elapsed_latches_and_clamps():
    s = TrajServer(CASES["circle_slow"])
    # first call latches t0; time is relative and clamped to [0, duration],
    # where duration includes the terminal brake
    assert s.elapsed(100.0) == 0.0
    assert s.elapsed(105.0) == 5.0
    assert s.elapsed(100.0 + s.duration + 50.0) == s.duration


def test_sample_shifts_to_origin():
    s = TrajServer(CASES["circle_slow"])
    origin = np.array([10.0, -5.0, -9.7])
    s.set_origin(origin)
    # _Shifted convention: ref(t).p = origin + (traj(t) - traj(0))
    base0 = s.case.traj.ref(0.0).p
    fo = s.sample(0.0)
    assert np.allclose(fo.p, origin, atol=1e-9)
    # past the start ramp, reference time runs RAMP_S/2 behind path time
    fo3 = s.sample(3.0 + RAMP_S / 2)
    expected = origin + (s.case.traj.ref(3.0).p - base0)
    assert np.allclose(fo3.p, expected, atol=1e-9)


def test_set_case_relatches_clock():
    s = TrajServer(CASES["circle_slow"])
    s.elapsed(100.0)                      # latch t0 at 100
    assert s.elapsed(110.0) == 10.0
    s.set_case(CASES["lemniscate_slow"])  # switch -> clock must re-latch
    assert s.case is CASES["lemniscate_slow"]
    assert s.elapsed(200.0) == 0.0        # new t0
    assert s.elapsed(203.0) == 3.0


def test_set_case_noop_when_same():
    s = TrajServer(CASES["circle_slow"])
    s.elapsed(100.0)
    s.set_case(CASES["circle_slow"])      # same object -> no re-latch
    assert s.elapsed(104.0) == 4.0


def test_read_ready_roundtrip_and_missing(tmp_path):
    p = tmp_path / "trajectory_ready"
    assert read_ready(p) is None          # absent -> None (fallback)
    p.write_text(json.dumps({"case": "lemniscate_fast",
                             "origin": [1.0, 2.0, -9.7], "lease_id": 7}))
    name, origin, lease_id = read_ready(p)
    assert name == "lemniscate_fast"
    assert np.allclose(origin, [1.0, 2.0, -9.7])
    assert lease_id == 7
    # malformed / partial payloads degrade to None rather than raising
    p.write_text("{not json")
    assert read_ready(p) is None
    p.write_text(json.dumps({"case": "x"}))   # missing origin
    assert read_ready(p) is None
    p.write_text(json.dumps({"case": "x", "origin": [0, 0, 0]}))  # no lease
    assert read_ready(p) is None


def test_battery_switching_via_ready_file(tmp_path):
    """Simulate the battery-mode tick: follow the ready-file case-by-case,
    re-latching origin + clock on each switch, falling back when absent."""
    p = tmp_path / "trajectory_ready"
    s = TrajServer()

    def tick(sim_time):
        r = read_ready(p)
        if r is None:
            return None                    # no publish -> backend fallback
        name, origin, _ = r
        s.set_case(CASES[name])
        s.set_origin(origin)
        return s.sample(s.elapsed(sim_time))

    assert tick(0.0) is None               # nothing yet -> fallback

    p.write_text(json.dumps({"case": "circle_slow", "origin": [0, 0, -9.7], "lease_id": 1}))
    fo = tick(10.0)
    assert s.case is CASES["circle_slow"]
    assert np.allclose(fo.p, [0, 0, -9.7], atol=1e-9)   # t=0 at origin

    p.unlink()
    assert tick(15.0) is None              # between cases -> fallback

    p.write_text(json.dumps({"case": "lemniscate_slow", "origin": [2, 0, -9.7], "lease_id": 1}))
    tick(20.0)
    assert s.case is CASES["lemniscate_slow"]
    assert s.elapsed(21.0) == 1.0          # clock re-latched at the switch


@pytest.mark.parametrize("name", ["circle_slow", "lemniscate_fast"])
def test_reference_ends_at_rest_on_the_hold_point(name):
    # Holding ref(duration) kept commanding the path's end velocity at a fixed
    # position, so the vehicle coasted ~1 m before the stock fallback.
    s = TrajServer(CASES[name])
    origin = np.array([10.0, -5.0, -10.0])
    s.set_origin(origin)
    s.elapsed(100.0)
    fo = s.sample(s.elapsed(100.0 + s.duration + 5.0))
    assert np.allclose(fo.p, origin, atol=1e-9)
    assert np.allclose(fo.v, 0.0, atol=1e-9)
    assert np.allclose(fo.a, 0.0, atol=1e-9)


@pytest.mark.parametrize("name", ["circle_slow", "lemniscate_fast"])
def test_reference_starts_at_rest_on_the_engagement_origin(name):
    # The paths begin at full speed, so a vehicle engaging from hover lagged
    # the reference by ~0.8 m for the first second.
    s = TrajServer(CASES[name])
    origin = np.array([10.0, -5.0, -10.0])
    s.set_origin(origin)
    fo = s.sample(s.elapsed(100.0))
    assert np.allclose(fo.p, origin, atol=1e-9)
    assert np.allclose(fo.v, 0.0, atol=1e-9)
    assert np.allclose(fo.a, 0.0, atol=1e-9)


def test_home_latches_the_first_position_on_the_ground():
    h = HomeLatch()
    assert h.observe([5.0, 0.0, -10.0], landed_state=2) is None   # airborne
    assert h.observe([1.0, 2.0, -0.1], landed_state=1) == [1.0, 2.0, -0.1]
    assert h.observe([9.0, 9.0, 0.0], landed_state=1) == [1.0, 2.0, -0.1]
