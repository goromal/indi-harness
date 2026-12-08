"""Visualization topics for the trajectory server, in ROS conventions (REP
103: `map` is ENU at the EKF origin), next to the gateway's own `~/pose`
and `/tf`:

- /trajectory/reference_path  nav_msgs/Path, the whole reference of the
  active case (latched, so a late subscriber still gets it)
- /trajectory/setpoint        geometry_msgs/PoseStamped, the setpoint
  being streamed (position and yaw)
- /trajectory/tracking_error  std_msgs/Float64, |reference - vehicle| [m]
- /trajectory/case            std_msgs/String, the active case ("" between)

The conversions are pure and tested; the rclpy publishers are created
lazily on the gateway client's node.
"""
import math

import numpy as np

FRAME = "map"
PATH_SAMPLES = 400


def ned_to_enu(p):
    return (float(p[1]), float(p[0]), -float(p[2]))


def yaw_enu(psi_ned):
    """Heading from north, clockwise (NED) as heading from east,
    counter-clockwise (ENU)."""
    return math.atan2(math.cos(psi_ned), math.sin(psi_ned))


def yaw_quaternion(yaw):
    """(x, y, z, w) for a rotation about the vertical axis."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def reference_path_enu(server, samples=PATH_SAMPLES):
    """The active case's reference, start to end, as ENU points."""
    ts = np.linspace(0.0, server.duration, samples)
    return [ned_to_enu(server.sample(t).p) for t in ts]


def tracking_error(reference_ned, vehicle_ned):
    return float(np.linalg.norm(np.asarray(reference_ned, float) - np.asarray(vehicle_ned, float)))


class TrajectoryViz:
    def __init__(self, node):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Float64, String

        self._types = (PoseStamped, Path, Float64, String)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node = node
        self.path_pub = node.create_publisher(Path, "/trajectory/reference_path", latched)
        self.case_pub = node.create_publisher(String, "/trajectory/case", latched)
        self.setpoint_pub = node.create_publisher(PoseStamped, "/trajectory/setpoint", 10)
        self.error_pub = node.create_publisher(Float64, "/trajectory/tracking_error", 10)
        self._shown = None  # (case name, origin) whose path is published

    def _header(self, msg):
        msg.header.frame_id = FRAME
        msg.header.stamp = self.node.get_clock().now().to_msg()
        return msg

    def case(self, server, name):
        """Publish the reference path when the case or its origin changes;
        name None clears the case."""
        _, Path, _, String = self._types
        key = None if name is None else (name, tuple(np.round(server.origin, 3)))
        if key == self._shown:
            return
        self._shown = key
        self.case_pub.publish(String(data=name or ""))
        if name is None:
            return
        PoseStamped = self._types[0]
        path = self._header(Path())
        for x, y, z in reference_path_enu(server):
            pose = PoseStamped()
            pose.header.frame_id = FRAME
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            path.poses.append(pose)
        self.path_pub.publish(path)

    def tick(self, fo, vehicle_ned):
        PoseStamped, _, Float64, _ = self._types
        sp = self._header(PoseStamped())
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = ned_to_enu(fo.p)
        q = yaw_quaternion(yaw_enu(fo.psi))
        sp.pose.orientation.x, sp.pose.orientation.y, sp.pose.orientation.z, sp.pose.orientation.w = q
        self.setpoint_pub.publish(sp)
        if vehicle_ned is not None:
            self.error_pub.publish(Float64(data=tracking_error(fo.p, vehicle_ned)))
