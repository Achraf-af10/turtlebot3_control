"""Exercise the complete ROS cascade and independent guard without a robot."""

import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Twist, TwistStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from trajectory_controller.command_guard import CommandGuard  # noqa: E402
from trajectory_controller.cascade_paths import CascadePaths  # noqa: E402
from trajectory_controller.paper_tracking_node import PaperTrackingNode  # noqa: E402

pytestmark = pytest.mark.ros


class Rig:
    """Fake sensor sources, real services/timers/relay, unique private namespace."""

    def __init__(self, stamped, directory):
        """Create the isolated graph and temporary output directory."""
        namespace = "/cascade_test_" + uuid.uuid4().hex
        self.peer = Node("fake_base", namespace=namespace)
        params = [Parameter("stamped_cmd_vel", value=stamped)]
        self.tracker = PaperTrackingNode(
            namespace=namespace,
            parameter_overrides=params + [Parameter("output_directory", value=str(directory))],
        )
        self.guard = CommandGuard(namespace=namespace, parameter_overrides=params)
        self.visual = CascadePaths(namespace=namespace)
        self.executor = SingleThreadedExecutor()
        for node in (self.peer, self.tracker, self.guard, self.visual):
            self.executor.add_node(node)
        self.commands = []
        self.sub = self.peer.create_subscription(
            TwistStamped if stamped else Twist,
            "cmd_vel",
            lambda msg: self.commands.append(msg.twist if stamped else msg),
            10,
        )
        self.odom = self.peer.create_publisher(Odometry, "odom", 1)
        self.imu = self.peer.create_publisher(Imu, "imu", 1)
        self.clients = {
            name: self.peer.create_client(Trigger, topic)
            for name, topic in [
                ("start", "paper_tracking/start"),
                ("stop", "paper_tracking/stop"),
                ("disable", "command_guard/disable"),
            ]
        }
        self.send_imu = True
        self.last_publication = 0.0

    def pump(self, duration):
        """Publish stationary measurements at 30 Hz and dispatch callbacks."""
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - self.last_publication >= 1 / 30:
                stamp = self.peer.get_clock().now().to_msg()
                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id, odom.child_frame_id = "odom", "base_footprint"
                odom.pose.pose.orientation.w = 1.0
                self.odom.publish(odom)
                if self.send_imu:
                    imu = Imu()
                    imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
                    self.imu.publish(imu)
                self.last_publication = now
            self.executor.spin_once(timeout_sec=0.005)

    def call(self, name):
        """Wait for a service response while keeping synthetic sensors alive."""
        client = self.clients[name]
        assert client.wait_for_service(timeout_sec=2.0)
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            self.pump(0.01)
        assert future.done()
        return future.result()

    def close(self):
        """Close logs and remove all test nodes."""
        self.executor.shutdown()
        self.tracker.close_log()
        for node in (self.tracker, self.guard, self.visual, self.peer):
            node.destroy_node()


@pytest.fixture(params=[False, True])
def rig(request, tmp_path):
    """Run both Twist variants in an isolated namespace."""
    rclpy.init()
    instance = Rig(request.param, tmp_path)
    try:
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            instance.pump(0.05)
            try:
                instance.tracker.check_inputs(stationary=True)
                if instance.commands and instance.guard.supervisor.sample:
                    break
            except ValueError:
                pass
        instance.tracker.check_inputs(stationary=True)
        yield instance
    finally:
        instance.close()
        rclpy.shutdown()


def zero(msg):
    """Recognize a zero planar command."""
    return msg.linear.x == 0.0 and msg.angular.z == 0.0


def start(rig):
    """Arm through the controller, without separately enabling the guard."""
    assert all(zero(msg) for msg in rig.commands)
    assert rig.call("start").success
    rig.pump(0.8)
    assert rig.tracker.state == "RUNNING"
    assert len(rig.visual.reference.poses) == 181
    assert len(rig.visual.actual.poses) > 1
    assert rig.visual.reference.poses[0].header.frame_id == "odom"
    assert not hasattr(rig.tracker, "path_timer")
    assert any(msg.linear.x > 0 for msg in rig.commands)


def test_start_stop_and_one_attempt(rig):
    """One service starts the cascade; stop latches zero and forbids replay."""
    start(rig)
    assert rig.call("stop").success
    rig.pump(0.15)
    assert zero(rig.commands[-1])
    assert rig.tracker.state == "STOPPED"
    assert not rig.call("start").success


def test_missing_imu_stops_and_does_not_restart(rig):
    """Fresh odometry cannot hide a missing angular-rate measurement."""
    start(rig)
    rig.send_imu = False
    rig.pump(0.6)
    assert rig.tracker.state == "FAULT"
    assert zero(rig.commands[-1])
    reason = rig.tracker.reason
    assert rig.call("stop").success
    assert rig.tracker.state == "FAULT" and rig.tracker.reason == reason
    rig.send_imu = True
    rig.pump(0.2)
    assert rig.tracker.state == "FAULT"
    assert zero(rig.commands[-1])


def test_guard_disabled_is_detected(rig):
    """A guard publishing zero must not silently let the trajectory continue."""
    start(rig)
    assert rig.call("disable").success
    rig.pump(1.0)
    assert zero(rig.commands[-1])
    assert rig.tracker.state == "FAULT"
    assert not rig.guard.supervisor.active


def test_monitor_is_not_a_base_receiver(rig):
    """Our cmd_vel subscriber alone must not satisfy the external-receiver check."""
    rig.peer.destroy_subscription(rig.sub)
    rig.pump(0.6)
    response = rig.call("start")
    assert not response.success
    assert "recepteur cmd_vel externe" in response.message
