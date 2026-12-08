"""Client side of the autopilot gateway's ROS 2 interface (namespace
/autopilot): command lease, vehicle commands, flat setpoints, contingency
routes and the observed vehicle state.

The pure pieces (AutopilotClock, contingency_route, settled_rates) are
testable without ROS; GatewayClient imports rclpy and the interface package
lazily, so host test environments need neither.
"""
import math
import threading
import time

NS = "/autopilot"
LANDED_ON_GROUND = 1
MODE_GUIDED = 4

# Lowest altitude [m above the takeoff point] the contingency route flies
# home at (the gateway rejects route points below 5 m above the EKF origin).
ROUTE_CRUISE_ALT_M = 10.0


class AutopilotClock:
    """Autopilot boot time [s], extrapolated between vehicle-state messages.

    Trajectory time follows the autopilot's clock so feedforward phasing
    stays right if the simulator runs slower than real time. Each sample
    pairs the autopilot's time_boot_ms with the local monotonic receipt time;
    between samples the clock advances at the local rate."""

    def __init__(self, monotonic=time.monotonic):
        self._monotonic = monotonic
        self._boot_s = None
        self._at = None

    def update(self, time_boot_ms):
        boot_s = time_boot_ms / 1000.0
        if self._boot_s is not None and boot_s < self._boot_s:
            # Autopilot reboot: start over rather than run backwards.
            self._boot_s = None
        if self._boot_s is None or boot_s > self._boot_s:
            self._boot_s, self._at = boot_s, self._monotonic()

    def now(self):
        """Autopilot time [s], or None before the first sample."""
        if self._boot_s is None:
            return None
        return self._boot_s + (self._monotonic() - self._at)


def contingency_route(position, home, cruise_alt_m=ROUTE_CRUISE_ALT_M):
    """A straight route from `position` back to `home` (both NED, EKF
    origin), ending in a landing at home: climb or hold to at least
    cruise_alt_m above home, fly to above home, land. The last point's
    altitude is ignored by the gateway."""
    px, py, pz = (float(v) for v in position)
    hx, hy, hz = (float(v) for v in home)
    cruise_z = min(pz, hz - cruise_alt_m)
    return [(px, py, cruise_z), (hx, hy, cruise_z), (hx, hy, hz)]


def settled_rates(samples, history_s, rate_limit):
    """Settled-handover check on (time_s, roll_rate, pitch_rate) samples:
    the peak roll/pitch rate over the last history_s must stay below
    rate_limit. Returns the evidence dict; raises RuntimeError if unsettled
    or empty."""
    if not samples:
        raise RuntimeError("no body-rate samples for the handover check")
    end = samples[-1][0]
    recent = [math.hypot(p, q) for t, p, q in samples if t >= end - history_s]
    peak = max(recent)
    if peak >= rate_limit:
        raise RuntimeError(f"unsettled handover: peak roll/pitch rate "
                           f"{peak:.3f} rad/s >= {rate_limit:.3f}")
    return {"end_boot_s": end, "history_s": history_s,
            "peak_roll_pitch_rate_rad_s": peak, "limit_rad_s": rate_limit,
            "n_samples": len(recent)}


class GatewayClient:
    """rclpy client of the gateway: a node spun on a background thread.

    Usage: client = GatewayClient("mission_executive"); client.acquire();
    client.command("ARM"); ... client.close()."""

    def __init__(self, client_id, node_name=None, keepalive_hz=5.0):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from autopilot_gateway_interfaces import msg, srv

        self.msg, self.srv = msg, srv
        self.client_id = client_id
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self.node = Node(node_name or f"{client_id}_client")
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        n = self.node
        self._setpoint_pub = n.create_publisher(msg.FlatSetpoint, f"{NS}/flat_setpoint", best_effort)
        self._keepalive_pub = n.create_publisher(msg.Keepalive, f"{NS}/keepalive", best_effort)
        self._route_pub = n.create_publisher(msg.ContingencyRoute, f"{NS}/contingency_route", reliable)
        self.state = None
        self.contingency = None
        self.gateway = None
        self.clock = AutopilotClock()
        self._state_listeners = []
        n.create_subscription(msg.VehicleState, f"{NS}/vehicle_state", self._on_state, reliable)
        n.create_subscription(msg.ContingencyStatus, f"{NS}/contingency_status",
                              lambda m: setattr(self, "contingency", m), reliable)
        n.create_subscription(msg.GatewayStatus, f"{NS}/gateway_status",
                              lambda m: setattr(self, "gateway", m), reliable)
        n.create_subscription(msg.StatusText, f"{NS}/status_text",
                              lambda m: print(f"[autopilot] {m.text}", flush=True),
                              QoSProfile(depth=50))
        self._acquire = n.create_client(srv.AcquireControl, f"{NS}/acquire_control")
        self._release = n.create_client(srv.ReleaseControl, f"{NS}/release_control")
        self._command = n.create_client(srv.Command, f"{NS}/command")
        self.lease_id = 0
        self._stop = threading.Event()
        self._spin = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin.start()
        self._keepalive_period = 1.0 / keepalive_hz
        self._keepalive = threading.Thread(target=self._keepalive_loop, daemon=True)
        self._keepalive.start()

    # ------------------------------------------------------------ plumbing
    def _spin_loop(self):
        from rclpy.executors import ExternalShutdownException
        try:
            while not self._stop.is_set() and self._rclpy.ok():
                self._rclpy.spin_once(self.node, timeout_sec=0.05)
        except ExternalShutdownException:
            pass  # SIGINT/SIGTERM: rclpy shut the context down

    def ok(self):
        """False once rclpy has shut down (e.g. on SIGINT)."""
        return self._rclpy.ok()

    def _keepalive_loop(self):
        while not self._stop.wait(self._keepalive_period):
            if self.lease_id:
                self._keepalive_pub.publish(self.msg.Keepalive(lease_id=self.lease_id))

    def _on_state(self, m):
        self.state = m
        self.clock.update(m.autopilot_time_boot_ms)
        for listener in list(self._state_listeners):
            listener(m)

    def add_state_listener(self, fn):
        self._state_listeners.append(fn)

    def remove_state_listener(self, fn):
        self._state_listeners.remove(fn)

    def _call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"gateway service {client.srv_name} unavailable")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise RuntimeError(f"gateway service {client.srv_name} timed out")
            time.sleep(0.005)
        return future.result()

    def close(self):
        self._stop.set()
        self._spin.join(timeout=1.0)
        self.node.destroy_node()

    # ------------------------------------------------------------- queries
    def wait_for(self, predicate, timeout, what="condition", period=0.02):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.state is not None and predicate(self.state):
                return self.state
            time.sleep(period)
        raise RuntimeError(f"timed out after {timeout:.0f} s waiting for {what}")

    def position(self):
        p = self.state.position_ned
        return [p.x, p.y, p.z]

    def route_active(self):
        c = self.contingency
        return c is not None and c.active_slot not in ("", "none")

    # ------------------------------------------------------------ commands
    def acquire(self):
        r = self._call(self._acquire, self.srv.AcquireControl.Request(client_id=self.client_id))
        if not r.granted:
            raise RuntimeError(f"lease refused: {r.reason} (holder {r.holder_client_id})")
        self.lease_id = r.lease_id
        return r.lease_id

    def release(self):
        if self.lease_id:
            self._call(self._release, self.srv.ReleaseControl.Request(lease_id=self.lease_id))
            self.lease_id = 0

    def command(self, kind, mode="", altitude_m=0.0):
        """Send a command (kind: ARM, DISARM, SET_MODE, TAKEOFF,
        ENGAGE_CUSTOM, DISENGAGE_CUSTOM, EXECUTE_CONTINGENCY). Returns the
        reply; reply.result == ACCEPTED means the autopilot accepted it."""
        req = self.srv.Command.Request(lease_id=self.lease_id,
                                       kind=getattr(self.srv.Command.Request, kind),
                                       mode=mode, altitude_m=float(altitude_m))
        return self._call(self._command, req)

    def accepted(self, reply):
        return reply is not None and reply.result == self.srv.Command.Response.ACCEPTED

    def command_ok(self, kind, **kw):
        r = self.command(kind, **kw)
        if not self.accepted(r):
            raise RuntimeError(f"{kind} not accepted: result={r.result} "
                               f"mav_result={r.mav_result} {r.reason}")
        return r

    # ------------------------------------------------------------- streams
    def publish_setpoint(self, fo, lease_id=None):
        """Publish a FlatOutput (NED) as a flat setpoint under lease_id
        (default: this client's lease)."""
        from geometry_msgs.msg import Vector3
        m = self.msg.FlatSetpoint(lease_id=lease_id if lease_id is not None else self.lease_id)
        m.p, m.v, m.a, m.j, m.s = (Vector3(x=float(a[0]), y=float(a[1]), z=float(a[2]))
                                   for a in (fo.p, fo.v, fo.a, fo.j, fo.s))
        m.yaw, m.yaw_rate, m.yaw_accel = float(fo.psi), float(fo.dpsi), float(fo.ddpsi)
        self._setpoint_pub.publish(m)

    def publish_route(self, points):
        from geometry_msgs.msg import PoseStamped
        m = self.msg.ContingencyRoute(client_id=self.client_id)
        m.path.header.frame_id = "local_ned"
        for x, y, z in points:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            m.path.poses.append(pose)
        self._route_pub.publish(m)
