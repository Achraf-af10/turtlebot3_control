"""Read-only RViz publisher isolated from the hardware control executor."""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String

from trajectory_controller.finite_trajectory import FiniteTrajectory


class CascadePaths(Node):
    """Consume lossy display telemetry; never publish commands or call services."""

    def __init__(self, **kwargs):
        """Build a separate graph endpoint with bounded display histories."""
        super().__init__("cascade_paths", **kwargs)
        self.run_id = self.last_stamp = None
        self.frame = "odom"
        self.reference, self.actual = Path(), Path()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_pub = self.create_publisher(Path, "reference_path", qos)
        self.actual_pub = self.create_publisher(Path, "actual_path", qos)
        self.sub = self.create_subscription(
            String,
            "cascade_status",
            self.receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.timer = self.create_timer(1.0, self.publish_paths)

    def pose(self, values):
        """Build a display pose in the controller's odometry frame."""
        x, y, theta = values
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Pose non finie")
        pose = PoseStamped()
        pose.header.frame_id = self.frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
        return pose

    def receive(self, message):
        """Create the reference once per run and sample measured poses at <=5 Hz."""
        try:
            data = json.loads(message.data)
            spec = data.get("visualization")
            if spec is None:
                return
            if spec["run_id"] != self.run_id:
                self.frame = spec["frame"]
                path = FiniteTrajectory(
                    **{k: spec[k] for k in ("kind", "origin", "speed", "radius", "a", "b", "ramp")}
                )
                self.reference, self.actual = Path(), Path()
                self.reference.poses = [
                    self.pose(path.reference(path.duration * i / 180)[:3]) for i in range(181)
                ]
                self.actual.poses = [self.pose(spec["origin"])]
                self.run_id, self.last_stamp = spec["run_id"], None
            stamp = data.get("odom_stamp")
            if data["state"] == "RUNNING" and stamp != self.last_stamp:
                self.actual.poses.append(self.pose(data["pose"]))
                self.actual.poses = self.actual.poses[-1000:]
                self.last_stamp = stamp
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning("Telemetrie de visualisation invalide : " + str(exc))

    def publish_paths(self):
        """Send at 1 Hz only when a consumer is connected, independently of control."""
        for path, publisher in ((self.reference, self.ref_pub), (self.actual, self.actual_pub)):
            if not path.poses or publisher.get_subscription_count() == 0:
                continue
            path.header.frame_id = self.frame
            path.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(path)


def main(args=None):
    """Run visualization in its own process; its failure does not command the robot."""
    rclpy.init(args=args)
    node = CascadePaths()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
