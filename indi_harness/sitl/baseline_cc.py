"""legacy INDI rate controller battery: fly the stock-guided trajectory battery in GUIDED with the
in-firmware custom controller (CC_TYPE=INDI) engaged, scoring EKF tracking
RMSE from the .BIN .

Identical command path to stock-guided (stock GUIDED position streaming) -- legacy INDI rate controller keeps
the stock outer loop and only swaps the inner attitude/rate controller. The
custom controller is engaged mid-flight with the aux function command
(CUSTOM_CONTROLLER=109).

Usage (inside the drone VM, through the autopilot gateway's GCS relay):
    python3 -m indi_harness.sitl.baseline_cc \
        --logs-dir /data/drone/ardusitl/logs --out /tmp/indi_rate
"""
import argparse
import json
import pathlib
import time
from pymavlink import mavutil
from .baseline import BATTERY, ALT_M, evaluate_flown, results_json
from .mavflight import GATEWAY_RELAY_URL
from .streamer import GuidedStreamer


def engage_custom_controller(conn, repeats=8, dt=0.25):
    """Engage the custom controller with MAV_CMD_DO_AUX_FUNCTION (aux function
    CUSTOM_CONTROLLER=109, switch HIGH). Unlike an RC override, the command is
    accepted from any ground station, including tools attached through the
    autopilot gateway's relay. Returns True once the 'Custom controller is ON'
    STATUSTEXT is observed, else False (the caller should treat False as
    "engagement unconfirmed")."""
    # Drain any stale STATUSTEXT so we only match the ON emitted by this command.
    while conn.recv_match(type="STATUSTEXT", blocking=False) is not None:
        pass
    engaged = False
    for _ in range(repeats):
        conn.mav.command_long_send(conn.target_system, conn.target_component,
                                   mavutil.mavlink.MAV_CMD_DO_AUX_FUNCTION, 0,
                                   109, 2, 0, 0, 0, 0, 0)
        t0 = time.time()
        while time.time() - t0 < dt:
            m = conn.recv_match(type="STATUSTEXT", blocking=False)
            if m is not None and "custom controller is on" in m.text.lower():
                engaged = True
        if engaged:
            break
    print(f"engage_custom_controller: 'Custom controller is ON' seen={engaged}",
          flush=True)
    return engaged


def _wait_gps_fix(conn, timeout=90.0):
    """Wait for a sim GPS 3D fix so the EKF has an origin before arming --
    otherwise arm() may pass prearm before the estimate is ready and the
    GUIDED takeoff will not climb. No-op cost when a fix is already present."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        g = conn.recv_match(type="GPS_RAW_INT", blocking=True, timeout=2)
        if g is not None and g.fix_type >= 3:
            return True
    return False


def run_battery_cc(url, logs_dir, out_dir, cases=None):
    out = pathlib.Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    s = GuidedStreamer.connect(url)
    c = s.conn
    c.mav.request_data_stream_send(c.target_system, c.target_component,
                                   mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
    print("waiting for GPS fix / EKF settle", flush=True)
    _wait_gps_fix(c)
    time.sleep(10.0)  # let the EKF converge on the origin
    print("connected; entering GUIDED", flush=True)
    s.set_mode_guided()
    print("arming (retries until prearm passes)...", flush=True)
    s.arm()
    print(f"taking off to {ALT_M} m", flush=True)
    s.takeoff(ALT_M)
    time.sleep(5.0)  # settle under the stock controller first
    print("engaging custom controller (aux 109)", flush=True)
    engage_custom_controller(c)
    time.sleep(3.0)  # settle under INDI before the battery

    flown = []
    for case in cases or BATTERY:
        origin = s.local_position()
        print(f"flying {case.name} for {case.duration:.0f} s", flush=True)
        rec = s.fly(case.traj, case.duration, origin)
        flown.append((case, origin, rec))
        time.sleep(3.0)

    results = evaluate_flown(flown, logs_dir)
    (out / "indi_rate.json").write_text(results_json(results))
    print(f"wrote {out / 'indi_rate.json'}", flush=True)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--url", default=GATEWAY_RELAY_URL)
    ap.add_argument("--logs-dir", default="/data/drone/ardusitl/logs")
    ap.add_argument("--out", default="/tmp/indi_rate")
    args = ap.parse_args()
    run_battery_cc(args.url, args.logs_dir, args.out)


if __name__ == "__main__":
    main()
