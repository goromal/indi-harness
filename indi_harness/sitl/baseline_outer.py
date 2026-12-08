"""Flatness outer-loop battery: fly the trajectory battery with the
in-firmware INDI outer loop (CC_TYPE=3, CC3_OUTER_EN=1) driven by the flat
reference that traj_server streams through the autopilot gateway.

The outer loop itself is in firmware: this runner only takes off, engages the
custom controller and hands each case to traj_server, which flies it. The
.BIN INDB message logs the reference vs measured position directly, so
flat-tracking is scored from the log (read_outer_health /
flat_tracking_score), not from anything recorded here.

Custom controller (default): the runner is a ROS 2 client of the gateway. It
takes the command lease as `mission_executive`, sets GUIDED, arms, takes off
and engages through the gateway's command service, then for each case writes
{case, origin, lease_id} to --ready-file and holds for the case's duration;
traj_server stamps its setpoints with that lease id. traj_server must be
running from the start: it also publishes the contingency route, without
which the gateway refuses TAKEOFF.

With --stock the custom controller is never engaged: the runner talks raw
MAVLink through the gateway's GCS relay and streams the same ramped reference
as GUIDED position/velocity/acceleration targets, so the stock position
controller flies it. Takeoff, the settled-handover check and the position
bounds are shared, so the two controllers differ only in who tracks the
reference. Each flown case then also records the (traj_t, boot_ms) pairs
that map the .BIN clock onto the reference clock for EKF scoring.

Usage (inside the drone VM, with traj_server running):
    python3 -m indi_harness.sitl.baseline_outer \
        --out /tmp/indi_flatness --ready-file /tmp/trajectory_ready \
        --cases circle_slow
"""
import argparse
import json
import pathlib
import time
import numpy as np
from pymavlink import mavutil
from .baseline import BATTERY, ALT_M
from .baseline_cc import _wait_gps_fix
from .mavflight import GATEWAY_RELAY_URL
from ..gateway import GatewayClient, MODE_GUIDED, settled_rates
from .streamer import GuidedStreamer
from ..offboard.traj_server import ramped_reference, reference_duration


def _wait_for_settled_handover(conn, duration=5.0):
    """Wait under stock control and reject an unsettled handover live (raw
    MAVLink ATTITUDE body rates)."""
    deadline = time.monotonic() + duration
    samples = []
    while time.monotonic() < deadline:
        m = conn.recv_match(type="ATTITUDE", blocking=True, timeout=.25)
        if m is not None:
            samples.append((m.time_boot_ms / 1000.0, m.rollspeed, m.pitchspeed))
    return settled_rates(samples, BOUNDS["handover_history_s"], BOUNDS["handover_rate_rad_s"])


BOUNDS = {"handover_rate_rad_s": 1.0, "handover_history_s": 2.0,
          "min_altitude_m": 2.0, "max_altitude_m": 14.0,
          "max_horizontal_displacement_m": 5.0, "runner_timeout_s": 600}


def check_bounds(position_ned, origin):
    """Raise if a position leaves the altitude band or the horizontal radius
    around the case origin."""
    altitude = -position_ned[2]
    horizontal = float(np.hypot(position_ned[0] - origin[0], position_ned[1] - origin[1]))
    if not BOUNDS["min_altitude_m"] <= altitude <= BOUNDS["max_altitude_m"]:
        raise RuntimeError(f"altitude bound exceeded: {altitude:.3f} m")
    if horizontal > BOUNDS["max_horizontal_displacement_m"]:
        raise RuntimeError(f"horizontal position bound exceeded: {horizontal:.3f} m")


def _settled(gw, duration):
    """Settled-handover check on the gateway's body rates over `duration` s."""
    samples = []

    def on_state(m):
        w = m.angular_velocity_frd
        samples.append((m.autopilot_time_boot_ms / 1000.0, w.x, w.y))

    gw.add_state_listener(on_state)
    try:
        time.sleep(duration)
    finally:
        gw.remove_state_listener(on_state)
    return settled_rates(samples, BOUNDS["handover_history_s"], BOUNDS["handover_rate_rad_s"])


def _take_off_over_gateway(gw, evidence):
    gw.wait_for(lambda s: s.link_up and s.gps_fix >= 3, 180, "link and GPS fix")
    print("GPS fix; letting the EKF settle", flush=True)
    time.sleep(10.0)
    gw.acquire()
    print(f"lease {gw.lease_id} acquired; waiting for a contingency route", flush=True)
    deadline = time.monotonic() + 90
    while not gw.route_active():
        if time.monotonic() > deadline:
            raise RuntimeError("no verified contingency route (is traj_server running?)")
        time.sleep(0.1)
    gw.command_ok("SET_MODE", mode="GUIDED")
    gw.wait_for(lambda s: s.custom_mode == MODE_GUIDED, 5, "GUIDED")
    print("arming (retries until prearm passes)...", flush=True)
    deadline = time.monotonic() + 120
    while not gw.accepted(gw.command("ARM")):
        if time.monotonic() > deadline:
            raise RuntimeError("arming failed")
        time.sleep(2.0)
    gw.wait_for(lambda s: s.armed, 5, "armed state")
    print(f"taking off to {ALT_M} m", flush=True)
    gw.command_ok("TAKEOFF", altitude_m=ALT_M)
    gw.wait_for(lambda s: -s.position_ned.z > ALT_M - 2.5 and abs(s.velocity_ned.z) < 0.4,
                150, "takeoff altitude")
    evidence["handover"] = _settled(gw, 5.0)
    print(f"settled handover: {evidence['handover']}", flush=True)


def _fly_custom(gw, cases, ready_file, settle_s, evidence, repeat=1):
    _take_off_over_gateway(gw, evidence)
    print("engaging custom controller", flush=True)
    gw.command_ok("ENGAGE_CUSTOM")
    gw.wait_for(lambda s: s.custom_controller_active, 5, "custom controller active")
    evidence["indi_settle"] = _settled(gw, settle_s)
    print(f"settled INDI before the reference: {evidence['indi_settle']}", flush=True)
    flown = []
    import itertools
    for case in (itertools.cycle(cases) if repeat == 0 else list(cases) * repeat):
        origin = gw.position()
        hold_s = reference_duration(case)
        print(f"holding for {case.name} ({hold_s:.1f} s) -- outer loop flies it", flush=True)
        pathlib.Path(ready_file).write_text(json.dumps(
            {"case": case.name, "origin": [float(x) for x in origin], "lease_id": gw.lease_id}))
        n = 0
        try:
            deadline = time.monotonic() + hold_s
            while time.monotonic() < deadline:
                check_bounds(gw.position(), origin)
                n += 1
                time.sleep(0.05)
        finally:
            pathlib.Path(ready_file).unlink(missing_ok=True)
        flown.append({"case": case.name, "origin": [float(x) for x in origin], "n_samples": n})
        time.sleep(3.0)
    return flown


def _fly_stock(url, cases, evidence):
    s = GuidedStreamer.connect(url)
    c = s.conn
    c.mav.request_data_stream_send(c.target_system, c.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
    print("waiting for GPS fix / EKF settle", flush=True)
    _wait_gps_fix(c)
    time.sleep(10.0)
    print("connected; entering GUIDED", flush=True)
    s.set_mode_guided()
    print("arming (retries until prearm passes)...", flush=True)
    s.arm()
    print(f"taking off to {ALT_M} m", flush=True)
    s.takeoff(ALT_M)
    evidence["handover"] = _wait_for_settled_handover(c)
    print(f"settled handover: {evidence['handover']}", flush=True)
    flown = []
    for case in cases:
        origin = s.local_position()
        hold_s = reference_duration(case)
        print(f"streaming {case.name} ({hold_s:.1f} s) -- stock GUIDED flies it", flush=True)
        rec = s.fly(ramped_reference(case), hold_s, origin,
                    on_position=lambda m: check_bounds([m.x, m.y, m.z], origin))
        flown.append({"case": case.name, "origin": [float(x) for x in origin],
                      "n_samples": len(rec.p),
                      "traj_t": [float(t) for t in rec.traj_t],
                      "boot_ms": [float(t) for t in rec.boot_ms]})
        time.sleep(3.0)
    return flown


def run_battery_outer(out_dir, ready_file=None, cases=None, settle_s=4.0,
                      stock=False, url=GATEWAY_RELAY_URL, repeat=1):
    out = pathlib.Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    evidence = {"bounds": dict(BOUNDS), "controller": "stock" if stock else "custom",
                "success": False}
    gw = None
    try:
        if stock:
            flown = _fly_stock(url, cases or BATTERY, evidence)
        else:
            if ready_file is None:
                raise ValueError("the custom controller needs --ready-file")
            gw = GatewayClient("mission_executive", node_name="flight_runner")
            flown = _fly_custom(gw, cases or BATTERY, ready_file, settle_s, evidence, repeat)
            gw.release()
        (out / "indi_flatness_flown.json").write_text(json.dumps(flown, indent=1))
        evidence["success"] = True
        print(f"wrote {out / 'indi_flatness_flown.json'}", flush=True)
        return flown
    except BaseException as error:
        evidence["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        if gw is not None:
            gw.close()
        (out / "handover.json").write_text(json.dumps(evidence, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--url", default=GATEWAY_RELAY_URL,
                    help="MAVLink URL for --stock (the gateway's GCS relay)")
    ap.add_argument("--out", default="/tmp/indi_flatness")
    ap.add_argument("--ready-file", default=None,
                    help="written with {case, origin, lease_id} for each case")
    ap.add_argument("--cases", default=None,
                    help="comma-separated case names (default: full battery)")
    ap.add_argument("--repeat", type=int, default=1,
                    help="fly the cases this many times without landing (0: until "
                         "interrupted); custom controller only")
    ap.add_argument("--stock", action="store_true",
                    help="fly the reference with stock GUIDED; never engage")
    args = ap.parse_args()
    cases = None
    if args.cases:
        names = set(args.cases.split(","))
        cases = [c for c in BATTERY if c.name in names]
    run_battery_outer(args.out, ready_file=args.ready_file, cases=cases,
                      stock=args.stock, url=args.url, repeat=args.repeat)


if __name__ == "__main__":
    main()
