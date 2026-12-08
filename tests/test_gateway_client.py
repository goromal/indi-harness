"""Pure helpers of the gateway client (no rclpy): the extrapolated autopilot
clock, the contingency route shape and the settled-handover check."""
import pytest
from indi_harness.gateway import AutopilotClock, contingency_route, settled_rates


def test_clock_extrapolates_between_samples_and_survives_reboot():
    t = [100.0]
    c = AutopilotClock(monotonic=lambda: t[0])
    assert c.now() is None
    c.update(5000)
    t[0] = 100.25
    assert c.now() == pytest.approx(5.25)
    c.update(5000)                  # a repeated stamp keeps the anchor
    assert c.now() == pytest.approx(5.25)
    c.update(5300)
    assert c.now() == pytest.approx(5.3)
    c.update(1000)                  # autopilot rebooted
    assert c.now() == pytest.approx(1.0)


def test_route_climbs_to_cruise_flies_home_and_lands():
    home = [0.0, 0.0, 0.0]
    # low and away: climb to 10 m, fly home, land
    assert contingency_route([20.0, -5.0, -3.0], home) == [
        (20.0, -5.0, -10.0), (0.0, 0.0, -10.0), (0.0, 0.0, 0.0)]
    # higher than cruise: keep the altitude
    assert contingency_route([20.0, -5.0, -15.0], home)[1] == (0.0, 0.0, -15.0)
    # on the ground before takeoff: a valid route straight up and back down
    assert contingency_route([0.1, 0.0, 0.0], home)[0] == (0.1, 0.0, -10.0)


def test_settled_rates_uses_the_recent_history_only():
    samples = [(0.0, 2.0, 0.0)] + [(1.0 + 0.1 * i, 0.1, 0.1) for i in range(30)]
    ev = settled_rates(samples, history_s=2.0, rate_limit=1.0)
    assert ev["peak_roll_pitch_rate_rad_s"] == pytest.approx(0.1414, abs=1e-3)
    with pytest.raises(RuntimeError):
        settled_rates(samples + [(4.1, 1.5, 0.0)], history_s=2.0, rate_limit=1.0)
    with pytest.raises(RuntimeError):
        settled_rates([], history_s=2.0, rate_limit=1.0)
