"""Flatness outer-loop trajectory server: stream the flat reference to the
in-firmware INDI outer loop (AC_CustomControl_INDI, CC_TYPE=3,
CC3_OUTER_EN=1) through the autopilot gateway, and keep a contingency route
on board.

Design notes
------------
* Setpoints go to the gateway's flat_setpoint topic as the full flat
  reference {p,v,a,j,s, yaw,yaw_rate,yaw_accel} in the **NED world frame**
  (EKF origin); the gateway forwards them as FLAT_SETPOINT. They carry the
  flight runner's lease id, which the runner writes into the ready-file.
* Trajectory time follows the autopilot's clock (vehicle_state's
  autopilot_time_boot_ms, extrapolated between messages), never wall clock,
  so a slow simulator does not skew the feedforward phasing.
* Every 5 s, from start-up, the server publishes a contingency route: a
  straight line from the vehicle back to the takeoff point (the first
  position seen on the ground), ending in a landing there. The gateway only
  lets the vehicle take off with a fresh route on board and stops its
  failsafe heartbeat once airborne with a stale one.
* Visualization topics (reference path, current setpoint, tracking error)
  are published alongside; see traj_viz.
* Pure logic (TrajServer, read_ready) is offline-testable; the rclpy shell
  at the bottom is imported lazily (host test envs have no rclpy).
"""
import json
import pathlib
import time

import numpy as np

from ..trajectory import FlatOutput, SmoothStart, SmoothStop
from .node import _Shifted

# Ramp time [s] at each end of a case reference: it starts from rest at the
# engagement origin and comes to rest at its end point, which is the runner's
# GUIDED hold point. Each ramp adds RAMP_S/2 to the reference.
RAMP_S = 3.0


def reference_duration(case):
    """Length of a case's reference including its start and stop ramps;
    the runner must hold the ready-file this long."""
    return case.duration + RAMP_S


def ramped_reference(case):
    """A case's trajectory with its start and stop ramps: the reference every
    controller under comparison is asked to fly."""
    return SmoothStart(SmoothStop(case.traj, case.duration, RAMP_S), RAMP_S)


class TrajServer:
    """Pure flat-reference sampler. Holds a trajectory Case and, once an origin
    is set, produces FlatSetpoint field dicts (NED) at arbitrary trajectory
    time. Frame conversions and message construction live in the rclpy shell."""

    def __init__(self, case=None):
        self.case = case
        self.origin = None
        self._t0 = None

    @property
    def duration(self):
        return reference_duration(self.case)

    def set_origin(self, p_ned):
        self.origin = np.asarray(p_ned, float)

    def set_case(self, case):
        """Switch to a new trajectory case and re-latch the trajectory clock
        (battery mode: the runner advances case-by-case, each engaged relative
        to its own hover origin). No-op if the case is unchanged."""
        if case is self.case:
            return
        self.case = case
        self._t0 = None

    def elapsed(self, t_now):
        """Trajectory time from an absolute clock reading (latched on first
        call). Held at the reference duration after it completes, where the
        braked reference is at rest at its end point."""
        if self._t0 is None:
            self._t0 = t_now
        t = t_now - self._t0
        return min(max(t, 0.0), self.duration)

    def sample(self, t):
        """FlatOutput (NED) at trajectory time t, shifted to the origin."""
        traj = ramped_reference(self.case)
        if self.origin is not None:
            traj = _Shifted(traj, self.origin)
        return traj.ref(t)


# Contingency route publication period [s].
ROUTE_PERIOD_S = 5.0


def read_ready(path):
    """Parse a baseline_outer ready-file {case, origin, lease_id} (NED
    origin), or return None when it is absent/unreadable. The runner writes
    it per case (with the case's hover origin) and unlinks it between cases --
    so None starves the reference and the backend falls back to the stock
    loop, exercising the setpoint-staleness path between every case."""
    try:
        d = json.loads(pathlib.Path(path).read_text())
        return d["case"], np.asarray(d["origin"], float), int(d["lease_id"])
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return None


class HomeLatch:
    """The takeoff point: the first position observed on the ground."""

    def __init__(self):
        self.home = None

    def observe(self, position_ned, landed_state):
        from ..gateway import LANDED_ON_GROUND
        if self.home is None and landed_state == LANDED_ON_GROUND:
            self.home = [float(v) for v in position_ned]
        return self.home


def run_traj_server(server, ready_file, battery, rate_hz=50.0, client=None):
    """Stream setpoints while the runner's ready-file names a case, and a
    contingency route every ROUTE_PERIOD_S, until interrupted. Also publishes
    the visualization topics of traj_viz."""
    from ..gateway import GatewayClient, contingency_route
    from .traj_viz import TrajectoryViz

    gw = client or GatewayClient("trajectory_streamer")
    viz = TrajectoryViz(gw.node)
    home = HomeLatch()
    next_route = 0.0
    period = 1.0 / rate_hz
    next_tick = time.monotonic()
    try:
        while gw.ok():
            next_tick += period
            st = gw.state
            if st is not None:
                position = gw.position()
                home.observe(position, st.landed_state)
                now = time.monotonic()
                if home.home is not None and now >= next_route:
                    gw.publish_route(contingency_route(position, home.home))
                    next_route = now + ROUTE_PERIOD_S
                ready = read_ready(ready_file)
                t_ap = gw.clock.now()
                if ready is not None and t_ap is not None:
                    name, origin, lease_id = ready
                    server.set_case(battery[name])
                    server.set_origin(origin)
                    fo = server.sample(server.elapsed(t_ap))
                    gw.publish_setpoint(fo, lease_id)
                    viz.case(server, name)
                    viz.tick(fo, position)
                elif ready is None:
                    viz.case(server, None)
            time.sleep(max(0.0, next_tick - time.monotonic()))
    finally:
        if client is None:
            gw.close()


def main():
    import argparse
    from ..sitl.baseline import BATTERY
    ap = argparse.ArgumentParser(description="flat-setpoint and contingency-route server")
    ap.add_argument("--rate-hz", type=float, default=50.0)
    ap.add_argument("--ready-file", required=True,
                    help="follow this baseline_outer ready-file ({case, origin, "
                         "lease_id}) case by case")
    args = ap.parse_args()
    battery = {c.name: c for c in BATTERY}
    try:
        run_traj_server(TrajServer(), args.ready_file, battery, rate_hz=args.rate_hz)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
