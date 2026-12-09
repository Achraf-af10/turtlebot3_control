"""Hardware cascade: kinematics, regularized dynamic law, identified interface."""

import csv
from dataclasses import asdict
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import uuid
import zipfile

from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions

from trajectory_controller.acceleration_interface import LINEAR, ANGULAR
from trajectory_controller.control import Gains, lyapunov_metrics
from trajectory_controller.dynamic_control import (
    Cascade,
    DynamicGains,
    VelocityFilter,
    checked_odom_rate,
)
from trajectory_controller.finite_trajectory import FiniteTrajectory
from trajectory_controller.safety import Sample, Supervisor, quaternion_yaw
from trajectory_controller.tracking_error import compute_tracking_error
from trajectory_controller.trajectory import require_finite


class PaperTrackingNode(Node):
    """One explicit, logged run; no physical torque claim or startup motion."""

    def __init__(self, **kwargs):
        """Create validated, immutable parameters and inactive interfaces."""
        super().__init__("paper_tracking", **kwargs)
        defaults = dict(
            trajectory="circle",
            radius=0.4,
            eight_a=0.6,
            eight_b=0.3,
            reference_speed=0.05,
            ramp_time=3.0,
            settle_time=3.0,
            max_run_time=150.0,
            k1=0.5,
            k2=8.0,
            k3=1.0,
            lambda_v=1.0,
            lambda_w=1.5,
            rho_v=0.006,
            rho_w=0.025,
            phi_v=0.015,
            phi_w=0.06,
            v_filter_time=0.10,
            w_filter_time=0.06,
            odom_frame="odom",
            base_frame="base_footprint",
            imu_frame="imu_link",
            timeout=0.3,
            future_tolerance=0.05,
            max_control_gap=0.2,
            max_position_error=0.35,
            max_heading_error=1.2,
            max_distance=1.5,
            max_measured_v=0.15,
            max_measured_w=0.7,
            stamped_cmd_vel=False,
            output_directory=str(Path.home() / "turtlebot3_results"),
        )
        self.config = {
            k: self.declare_parameter(k, v, ParameterDescriptor(read_only=True)).value
            for k, v in defaults.items()
        }
        p = self.config
        for key, value in defaults.items():
            if isinstance(value, float):
                require_finite(p[key])
                if p[key] <= 0:
                    raise ValueError(f"{key} doit etre positif.")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("use_sim_time interdit sur le robot reel.")
        self.path = self.make_path((0.0, 0.0, 0.0))
        if self.path.duration + p["settle_time"] > p["max_run_time"]:
            raise ValueError("La trajectoire depasse max_run_time.")
        for k in range(1001):
            ref = self.path.reference(self.path.duration * k / 1000)
            if (
                ref[3] > 0.09 + 1e-9
                or abs(ref[4]) > 0.45 + 1e-9
                or abs(ref[5]) > 0.05 + 1e-9
                or abs(ref[6]) > 0.30 + 1e-9
            ):
                raise ValueError("Reference hors du domaine identifie : ralentir/agrandir.")
        self.cascade = Cascade(
            Gains(p["k1"], p["k2"], p["k3"]),
            DynamicGains(
                *(p[k] for k in ("lambda_v", "lambda_w", "rho_v", "rho_w", "phi_v", "phi_w"))
            ),
        )
        self.v_filter = VelocityFilter(p["v_filter_time"])
        self.w_filter = VelocityFilter(p["w_filter_time"])
        self.supervisor = Supervisor(
            p["timeout"], p["future_tolerance"], p["odom_frame"], p["base_frame"]
        )
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.state, self.reason = "IDLE", "Attente de /paper_tracking/start."
        self.previous_time, self.previous_epoch = self.times()
        self.start_time = self.start_epoch = self.arm_time = None
        self.origin = None
        self.imu = self.actual_command = None
        self.previous_odom = None
        self.odom_wrap_repairs = 0
        self.reference_path, self.actual_path = RosPath(), RosPath()
        self.command_history = []
        self.first_mismatch = None
        self.future = None
        self.started_once = False
        self.shutdown_requested = False
        self.io_failed = False
        self.last_state_report = None
        self.latest = {}
        self.publisher = self.create_publisher(TwistStamped, "tracking_cmd_vel", 1)
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_path_pub = self.create_publisher(RosPath, "reference_path", path_qos)
        self.actual_path_pub = self.create_publisher(RosPath, "actual_path", path_qos)
        self.path_timer = self.create_timer(0.2, self.publish_paths, clock=self.clock)
        self.telemetry = self.create_publisher(String, "cascade_status", 1)
        self.odom_sub = self.create_subscription(
            Odometry, "odom", self.on_odom, qos_profile_sensor_data
        )
        self.imu_sub = self.create_subscription(Imu, "imu", self.on_imu, qos_profile_sensor_data)
        cmd_type = TwistStamped if p["stamped_cmd_vel"] else Twist
        self.cmd_sub = self.create_subscription(cmd_type, "cmd_vel", self.on_command, 10)
        self.enable = self.create_client(Trigger, "command_guard/enable")
        self.disable = self.create_client(Trigger, "command_guard/disable")
        self.start_service = self.create_service(Trigger, "~/start", self.on_start)
        self.stop_service = self.create_service(Trigger, "~/stop", self.on_stop)
        label = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:6]
        self.folder = Path(p["output_directory"]).expanduser() / (p["trajectory"] + "_" + label)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.log_file = (self.folder / "events.csv").open("x", newline="")
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(
            ["event", "record_epoch", "header_epoch", "v", "w", "x", "y", "yaw", "data"]
        )
        self.manifest = dict(
            version="paper_cascade_v1",
            config=p,
            models=dict(linear=asdict(LINEAR), angular=asdict(ANGULAR)),
            path_duration=self.path.duration,
            start_epoch=None,
            torque_control=False,
            paper="10.5370/JEET.2016.11.4.1012",
        )
        self.write_manifest()
        self.timer = self.create_timer(0.05, self.tick, clock=self.clock)
        self.get_logger().info(
            f"Cascade prete, immobile. {p['trajectory']}, "
            f"{self.path.duration + p['settle_time']:.1f} s. Journal : {self.folder}"
        )

    def times(self):
        """Use steady time for control and ROS time for sensor age."""
        return self.clock.now().nanoseconds * 1e-9, self.get_clock().now().nanoseconds * 1e-9

    def make_path(self, origin):
        """Anchor the entire curve, including its initial tangent."""
        p = self.config
        return FiniteTrajectory(
            p["trajectory"],
            origin,
            p["reference_speed"],
            p["radius"],
            p["eight_a"],
            p["eight_b"],
            p["ramp_time"],
        )

    @staticmethod
    def stamp(msg):
        """Convert measurement stamps without replacing them with reception time."""
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def write_manifest(self):
        """Persist configuration and final status alongside the data."""
        (self.folder / "manifest.json").write_text(json.dumps(self.manifest, indent=2))

    def log(self, event, header="", v="", w="", x="", y="", yaw="", data=""):
        """Stop control if the local record can no longer be written."""
        if self.io_failed:
            return
        try:
            self.writer.writerow(
                [
                    event,
                    f"{self.times()[1]:.9f}",
                    f"{header:.9f}" if header != "" else "",
                    v,
                    w,
                    x,
                    y,
                    yaw,
                    json.dumps(data, allow_nan=False) if isinstance(data, dict) else data,
                ]
            )
        except (OSError, ValueError) as exc:
            self.io_failed = True
            self.halt("FAULT", "Journal indisponible : " + str(exc))

    def publish(self, command=(0.0, 0.0)):
        """Send a stamped, finite planar command through the independent guard."""
        require_finite(*command)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.config["base_frame"]
        msg.twist.linear.x, msg.twist.angular.z = command
        self.publisher.publish(msg)
        now, _ = self.times()
        self.command_history.append((now, tuple(command)))
        self.command_history = [(t, c) for t, c in self.command_history if now - t <= 0.3]

    def halt(self, state, reason):
        """Latch zero without normal slew limiting; never automatically restart."""
        self.state, self.reason = state, reason
        self.supervisor.stop(reason)
        self.cascade.reset()
        self.publish()

    def on_odom(self, msg):
        """Validate pose/body speed and filter speed using unique measurement times."""
        try:
            pos, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            now, epoch = self.times()
            theta = quaternion_yaw(q.x, q.y, q.z, q.w)
            stamp = self.stamp(msg)
            raw_rate = tw.angular.z
            imu = None if self.imu is None else (self.imu[1], self.imu[2])
            rate, repaired = checked_odom_rate(
                self.previous_odom, (stamp, theta, raw_rate), imu, self.config["max_measured_w"]
            )
            sample = Sample(
                stamp,
                now,
                pos.x,
                pos.y,
                theta,
                tw.linear.x,
                rate,
                msg.header.frame_id,
                msg.child_frame_id,
            )
            self.supervisor.accept(sample, epoch)
            self.v_filter.update(sample.v, sample.stamp)
            self.previous_odom = (stamp, theta, raw_rate)
            self.log("odom", sample.stamp, sample.v, raw_rate, pos.x, pos.y, theta)
            if repaired:
                self.odom_wrap_repairs += 1
                self.log(
                    "odom_wrap_repair",
                    data=dict(stamp=stamp, raw=raw_rate, checked=rate, imu=imu[1]),
                )
                self.get_logger().warning(
                    f"Artefact odometrique 2*pi confirme : {raw_rate:.3f} -> {rate:.3f} rad/s"
                )
            if self.state == "RUNNING":
                self.actual_path.poses.append(self.path_pose(pos.x, pos.y, theta))
                self.actual_path.poses = self.actual_path.poses[-2000:]
        except (ValueError, OverflowError) as exc:
            self.halt("FAULT", "Odometre invalide : " + str(exc))

    def on_imu(self, msg):
        """Use the aligned IMU yaw rate; stop on invalid or stale input."""
        try:
            now, epoch = self.times()
            stamp, w = self.stamp(msg), msg.angular_velocity.z
            require_finite(stamp, w)
            if (
                msg.header.frame_id != self.config["imu_frame"]
                or msg.angular_velocity_covariance[0] < 0
            ):
                raise ValueError("Repere IMU inattendu ou vitesse indisponible.")
            age = epoch - stamp
            if stamp <= 0 or not -self.config["future_tolerance"] <= age <= self.config["timeout"]:
                raise ValueError(f"Age IMU invalide : {age:.6f} s.")
            self.w_filter.update(w, stamp)
            self.imu = (now, stamp, w)
            self.log("imu", stamp, w=w)
        except (ValueError, OverflowError) as exc:
            self.halt("FAULT", str(exc))

    def on_command(self, msg):
        """Monitor what the relay actually publishes, including a zero-only fault."""
        tw = msg.twist if self.config["stamped_cmd_vel"] else msg
        now, _ = self.times()
        self.actual_command = (now, tw.linear.x, tw.angular.z)
        self.log("cmd", v=tw.linear.x, w=tw.angular.z)

    def check_inputs(self, stationary=False):
        """Require fresh sources and unique publishers before and during motion."""
        now, epoch = self.times()
        p = self.config
        if not self.supervisor.fresh(now, epoch):
            raise ValueError("Odometre absent ou perime.")
        if (
            self.imu is None
            or not 0 <= now - self.imu[0] <= p["timeout"]
            or not -p["future_tolerance"] <= epoch - self.imu[1] <= p["timeout"]
        ):
            raise ValueError("IMU absente ou perimee.")
        for topic in ("tracking_cmd_vel", "cmd_vel", "odom", "imu"):
            if self.count_publishers(topic) != 1:
                raise ValueError(f"{topic} : un seul producteur requis.")
        if self.publisher.get_subscription_count() == 0:
            raise ValueError("Aucun relais tracking_cmd_vel.")
        # Our output monitor must not count as the base driver's receiver.
        expected_type = "geometry_msgs/msg/" + (
            "TwistStamped" if p["stamped_cmd_vel"] else "Twist"
        )
        receivers = self.get_subscriptions_info_by_topic("cmd_vel")
        if not any(
            info.topic_type == expected_type
            and (info.node_name, info.node_namespace) != (self.get_name(), self.get_namespace())
            for info in receivers
        ):
            raise ValueError("Aucun recepteur cmd_vel externe compatible ; verifier le bringup.")
        if stationary:
            s = self.supervisor.sample
            if abs(s.v) > 0.01 or abs(s.w) > 0.05 or abs(self.imu[2]) > 0.05:
                raise ValueError("Le robot doit etre immobile.")
        if self.v_filter.value is None or self.w_filter.value is None:
            raise ValueError("Filtres non initialises.")

    def on_start(self, request, response):
        """Ask the guard asynchronously; anchor and start only after its agreement."""
        del request
        try:
            if self.started_once:
                raise ValueError(
                    "Une tentative par journal : relancer le lancement pour un nouvel essai."
                )
            if self.io_failed or self.get_parameter("use_sim_time").value:
                raise ValueError("Journal indisponible ou use_sim_time interdit.")
            self.check_inputs(stationary=True)
            if not self.enable.service_is_ready():
                raise ValueError("Service command_guard/enable absent.")
            self.publish()
            self.future = self.enable.call_async(Trigger.Request())
            self.arm_time = self.times()[0]
            self.state, self.reason = "ARMING", "Attente du relais."
            self.started_once = True
            response.success, response.message = True, "Demande acceptee ; attendre RUNNING."
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response

    def on_stop(self, request, response):
        """Stop immediately; the independent guard also receives a disable request."""
        del request
        if self.state not in ("FAULT", "DONE"):
            self.halt("STOPPED", "Arret operateur.")
        else:
            self.publish()
        if self.disable.service_is_ready():
            self.disable.call_async(Trigger.Request())
        response.success, response.message = True, self.reason
        return response

    def begin(self, now, epoch):
        """Capture the origin after guard acceptance, with stationary fresh sensors."""
        self.check_inputs(stationary=True)
        self.supervisor.start(now, epoch)
        s = self.supervisor.sample
        self.origin = (s.x, s.y, s.theta)
        self.path = self.make_path(self.origin)
        self.reference_path, self.actual_path = RosPath(), RosPath()
        self.reference_path.poses = [
            self.path_pose(*self.path.reference(self.path.duration * i / 600)[:3])
            for i in range(601)
        ]
        self.actual_path.poses = [self.path_pose(s.x, s.y, s.theta)]
        self.publish_paths()
        self.cascade.reset()
        self.start_time, self.start_epoch = now, epoch
        self.manifest.update(start_epoch=epoch, origin=self.origin)
        self.write_manifest()
        self.state, self.reason = "RUNNING", "Cascade active."

    def path_pose(self, x, y, theta):
        """Construct an odom-frame pose for RViz without modifying control."""
        pose = PoseStamped()
        pose.header.frame_id = self.config["odom_frame"]
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(theta / 2)
        pose.pose.orientation.w = math.cos(theta / 2)
        return pose

    def publish_paths(self):
        """Republish bounded paths for late RViz subscribers, also after stopping."""
        for path, publisher in (
            (self.reference_path, self.ref_path_pub),
            (self.actual_path, self.actual_path_pub),
        ):
            path.header.frame_id = self.config["odom_frame"]
            path.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(path)

    def check_output(self, now):
        """Detect missing or inconsistent guard outputs without re-enabling it."""
        if now - self.start_time < 0.3:
            return
        actual = self.actual_command
        if actual is None or now - actual[0] > self.config["timeout"]:
            raise ValueError("Sortie du relais absente/perimee.")
        match = any(
            all(abs(c[i] - actual[i + 1]) < 1e-7 for i in range(2))
            for t, c in self.command_history
            if now - t <= 0.2
        )
        self.first_mismatch = None if match else (self.first_mismatch or now)
        if self.first_mismatch is not None and now - self.first_mismatch > 0.5:
            raise ValueError("Le relais ne reproduit pas les commandes (zero ou ecretage).")

    def tick(self):
        """Compute and record the complete cascade at 20 Hz on a steady clock."""
        try:
            now, epoch = self.times()
            dt, epoch_dt = now - self.previous_time, epoch - self.previous_epoch
            self.previous_time, self.previous_epoch = now, epoch
            if self.get_parameter("use_sim_time").value or abs(dt - epoch_dt) > 0.1:
                raise ValueError("Horloge ROS interrompue/modifiee.")
            if self.state in ("ARMING", "RUNNING"):
                if not 0 < dt <= self.config["max_control_gap"]:
                    raise ValueError(f"Periode de commande excessive : {dt:.6f} s.")
                self.check_inputs()
            if self.state == "ARMING":
                if now - self.arm_time > 2:
                    raise ValueError("Relais sans reponse.")
                if self.future.done():
                    result = self.future.result()
                    if result is None or not result.success:
                        raise ValueError(
                            "Activation du relais refusee : " + (result.message if result else "")
                        )
                    self.begin(now, epoch)
            if self.state == "RUNNING":
                self.check_output(now)
                elapsed = now - self.start_time
                s, p = self.supervisor.sample, self.config
                ref = self.path.reference(elapsed)
                error = compute_tracking_error(s.x, s.y, s.theta, *ref[:3])
                checks = [
                    ("position_error_m", math.hypot(*error[:2]), p["max_position_error"]),
                    ("heading_error_rad", abs(error[2]), p["max_heading_error"]),
                    (
                        "distance_m",
                        math.hypot(s.x - self.origin[0], s.y - self.origin[1]),
                        p["max_distance"],
                    ),
                    ("abs_v_mps", abs(s.v), p["max_measured_v"]),
                    ("abs_odom_w_radps", abs(s.w), p["max_measured_w"]),
                    ("abs_imu_w_radps", abs(self.imu[2]), p["max_measured_w"]),
                ]
                for name, value, limit in checks:
                    if value > limit:
                        raise ValueError(f"{name}={value:.6f} > {limit:.6f}")
                if elapsed >= self.path.duration + p["settle_time"]:
                    self.halt("DONE", "Un tour termine ; commande nulle maintenue.")
                else:
                    command, data = self.cascade.step(
                        (s.x, s.y, s.theta), (self.v_filter.value, self.w_filter.value), ref, dt
                    )
                    # These envelope checks must remain compatible with the existing guard.
                    if (
                        abs(command[0]) > 0.1 + 1e-9
                        or abs(command[1]) > 0.8 + 1e-9
                        or max(
                            abs(command[0] - 0.08 * command[1]),
                            abs(command[0] + 0.08 * command[1]),
                        )
                        > 0.15 + 1e-9
                    ):
                        raise ValueError("Interface hors enveloppe du relais.")
                    self.publish(command)
                    lv, ideal, actual = lyapunov_metrics(
                        error,
                        ref[3],
                        ref[4],
                        self.v_filter.value,
                        self.w_filter.value,
                        self.cascade.kinematic,
                    )
                    self.latest = dict(
                        data,
                        elapsed_s=elapsed,
                        control_dt_s=dt,
                        pose=[s.x, s.y, s.theta],
                        path_reference=list(ref),
                        odom_stamp=s.stamp,
                        imu_stamp=self.imu[1],
                        measured_raw=[s.v, self.imu[2]],
                        L_kinematic=lv,
                        Ldot_ideal=ideal,
                        Ldot_model_measured=actual,
                    )
            if self.state != "RUNNING":
                self.publish()
            if self.io_failed:
                raise ValueError("Journal indisponible.")
        except Exception as exc:
            self.halt("FAULT", f"{type(exc).__name__}: {exc}")
        data = dict(self.latest, state=self.state, reason=self.reason)
        if self.state != "RUNNING":
            data["command"] = [0.0, 0.0]
        self.log("tick", data=data)
        self.telemetry.publish(String(data=json.dumps(data, allow_nan=False)))
        key = self.state, self.reason
        if key != self.last_state_report:
            self.get_logger().info(" | ".join(key))
            self.last_state_report = key
            if self.state == "DONE":
                self.get_logger().info(
                    "Attendre 3 s et immobilisation puis Ctrl+C pour fermer le ZIP."
                )

    def close_log(self):
        """Finalize compact data; a killed process may leave an incomplete folder."""
        self.log_file.flush()
        self.log_file.close()
        self.manifest.update(
            final_state=self.state,
            final_reason=self.reason,
            logging_failed=self.io_failed,
            odom_wrap_repairs=self.odom_wrap_repairs,
        )
        self.write_manifest()
        archive = self.folder.with_suffix(".zip")
        with zipfile.ZipFile(archive, "x", zipfile.ZIP_DEFLATED) as z:
            z.write(self.folder / "events.csv", "events.csv")
            z.write(self.folder / "manifest.json", "manifest.json")
        self.get_logger().info(f"RESULTAT : {archive}")


def main(args=None):
    """Keep the ROS context alive for a final zero command and log closure."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node, old = None, {}
    try:
        node = PaperTrackingNode()

        def interrupted(signum, frame):
            del signum, frame
            node.shutdown_requested = True

        for sig in (signal.SIGINT, signal.SIGTERM):
            old[sig] = signal.signal(sig, interrupted)
        while rclpy.ok() and not node.shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish()
            if node.state in ("ARMING", "RUNNING"):
                node.state, node.reason = "STOPPED", "Processus interrompu avant fin."
            try:
                node.close_log()
            finally:
                node.destroy_node()
        for sig, handler in old.items():
            signal.signal(sig, handler)
        if rclpy.ok():
            rclpy.shutdown()
