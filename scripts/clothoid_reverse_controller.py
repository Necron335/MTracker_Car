#!/usr/bin/env python3
"""Run a reverse clothoid through the MTracker raw calibration interface.

The node publishes mtrackercar/msg/CarRawCommand on /calibration/raw_command:
  rear_velocity_rad_s = negative reverse speed magnitude [m/s] / wheel radius [m]
  raw_servo           = physical steering angle mapped to the measured,
                        asymmetric normalized servo range

The physical steering angle is limited to +/- max_steering_angle_rad before
normalization. Motion is disabled by default and starts only through /start.
"""

from __future__ import annotations

import json
import math
import time

from datetime import datetime, timezone

import numpy as np
import rclpy

from mtrackercar.msg import CarRawCommand
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from clothoid_planner import (
    build_plan,
    project_pose_to_path,
    transform_plan_to_pose,
    wrap_angle,
)


class ClothoidReverseController(Node):
    """Reverse clothoid tracker with raw-command conversion and odom safety."""

    def __init__(self):
        super().__init__("clothoid_reverse_controller")

        defaults = {
            # Motion is always opt-in at launch and then via /start.
            "enable_motion": False,
            "constant_speed_mps": 0.05,
            "wheelbase": 0.190,
            "delta_max_deg": 14.9,
            # Path geometry.
            # Geometria wyznaczana automatycznie z punktu koncowego.
            # xf/yf sa wspolrzednymi wzglednymi w ukladzie odniesienia MATLAB.
            "ds": 0.01,
            "x0": 0.0,
            "y0": 0.0,
            "xf": 2.5,
            "yf": 2.0,
            # Kierunek stycznej trajektorii w ukladzie odniesienia MATLAB [rad].
            # Nadwozie jedzie tylem, wiec jego yaw = theta0 + pi.
            "theta0": 0.0,
            # Larc/Lmin. 1.0 oznacza Larc=Lmin.
            "arcRatio": 1.0,
            # Raw hardware command and conversion parameters.
            "topic_raw_command": "/calibration/raw_command",
            "wheel_radius": 0.033,
            "max_raw_speed_mps": 0.10,
            "max_steering_angle_rad": 0.26,
            # Measured raw-servo endpoints supplied for this vehicle:
            # raw +1.0 -> +0.263 rad; raw -1.0 -> -0.3289 rad.
            "servo_positive_full_scale_rad": 0.263,
            "servo_negative_full_scale_rad": 0.3289,
            # Topics and frames.
            "topic_odometry": "/wheel/odom",
            "topic_diagnostics": "/diagnostics",
            "base_frame": "base_link",
            "require_serial_diagnostics": True,
            # The driver watchdog is 0.20 s; command at 20 Hz as in manual use.
            "command_rate_hz": 20.0,
            "odom_timeout_s": 0.15,
            "diagnostics_timeout_s": 2.5,
            # Safety supervision.
            "max_odom_step_m": 0.05,
            "max_cross_track_error_m": 0.15,
            "max_heading_error_deg": 35.0,
            # Stanley-style path-tracking feedback. cross_track_gain has units 1/s.
            "cross_track_gain": 0.20,
            "heading_gain": 0.80,
            "steering_speed_softening_mps": 0.08,
            "cross_track_deadband_m": 0.004,
            "heading_deadband_deg": 0.5,
            "max_steering_rate_deg_s": 45.0,
            "max_measured_speed_mps": 0.40,
            "endpoint_tolerance_m": 0.01,
            "no_progress_timeout_s": 3.0,
            # 6.4 m at 0.05 m/s takes about 128 s; allow margin.
            "max_run_time_s": 300.0,
            "finish_stop_timeout_s": 3.0,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.params = {name: self.get_parameter(name).value for name in defaults}

        self.enabled = bool(self.params["enable_motion"])
        self.base_frame = str(self.params["base_frame"])
        self.command_topic = str(self.params["topic_raw_command"])
        self.odom_topic = str(self.params["topic_odometry"])
        self.wheel_radius = float(self.params["wheel_radius"])
        self.max_raw_speed = float(self.params["max_raw_speed_mps"])
        self.max_steering_angle = float(self.params["max_steering_angle_rad"])
        self.servo_positive_full_scale = float(
            self.params["servo_positive_full_scale_rad"]
        )
        self.servo_negative_full_scale = float(
            self.params["servo_negative_full_scale_rad"]
        )
        self.diag_topic = str(self.params["topic_diagnostics"])
        self.constant_speed = float(self.params["constant_speed_mps"])
        self.max_heading_error = math.radians(
            float(self.params["max_heading_error_deg"])
        )

        if self.constant_speed <= 0.0:
            raise ValueError("constant_speed_mps must be a positive reverse speed magnitude")
        if self.wheel_radius <= 0.0 or not math.isfinite(self.wheel_radius):
            raise ValueError("wheel_radius must be finite and positive")
        if not 0.0 < self.max_raw_speed <= 0.10:
            raise ValueError("max_raw_speed_mps must be in (0, 0.10] for calibration_raw")
        if not 0.0 < self.max_steering_angle < math.pi / 2.0:
            raise ValueError("max_steering_angle_rad must be in (0, pi/2)")
        for parameter_name in (
            "cross_track_gain",
            "heading_gain",
            "steering_speed_softening_mps",
            "cross_track_deadband_m",
            "heading_deadband_deg",
            "max_steering_rate_deg_s",
        ):
            value = float(self.params[parameter_name])
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{parameter_name} must be finite and nonnegative")
        if float(self.params["steering_speed_softening_mps"]) <= 0.0:
            raise ValueError("steering_speed_softening_mps must be positive")

        if (
            not math.isfinite(self.servo_positive_full_scale)
            or not math.isfinite(self.servo_negative_full_scale)
            or self.servo_positive_full_scale <= 0.0
            or self.servo_negative_full_scale <= 0.0
        ):
            raise ValueError("Servo full-scale angle magnitudes must be finite and positive")

        self.plan = build_plan(self.params)
        self.s = self.plan["s"]
        self.path_length = float(self.plan["length"])
        speed_profile = np.asarray(self.plan["v"], dtype=float)
        if not np.all(np.isfinite(speed_profile)):
            raise ValueError("Planner produced a nonfinite speed profile")
        if np.any(speed_profile > 1e-9):
            raise ValueError("Reverse planner must provide a nonpositive speed profile")
        if np.any(np.abs(speed_profile) > self.max_raw_speed + 1e-9):
            raise ValueError(
                "Reverse clothoid speed magnitude exceeds max_raw_speed_mps; "
                "calibration_raw is limited to 0.10 m/s by the driver"
            )
        if np.max(np.abs(np.asarray(self.plan["delta"], dtype=float))) > self.max_steering_angle + 1e-6:
            raise ValueError("Clothoid steering profile exceeds max_steering_angle_rad")

        self.phase = "ready"
        self.pose = None
        self.measured_speed = 0.0
        self.odom_received_at = 0.0
        self.odom_frame = None
        self.previous_pose = None
        self.total_odom_distance = 0.0
        self.current_s = 0.0
        self.segment_index = 0
        self.last_progress_at = 0.0
        self.path_x_world = None
        self.path_y_world = None
        self.path_theta_world = None
        self.serial_ok = False
        self.serial_received_at = 0.0
        self.run_started_at = 0.0
        self.finish_started_at = 0.0
        self.stopped_stable_since = None
        self.signed_cross_track_error = 0.0
        self.heading_error = 0.0
        self.last_steering_command = 0.0
        self.last_control_update = time.monotonic()
        self.last_tracking_log = 0.0

        self.command_pub = self.create_publisher(CarRawCommand, self.command_topic, 1)
        self.path_pub = self.create_publisher(Path, "~/reference_path", 1)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        
        metadata_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.metadata_pub = self.create_publisher(
            String, "~/run_metadata", metadata_qos
        )
        self.steering_angle_pub = self.create_publisher(
            Float64, "~/steering_angle_command", 20
        )
        self._publish_run_metadata()
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._on_odometry, 20
        )
        self.diag_sub = self.create_subscription(
            DiagnosticArray, self.diag_topic, self._on_diagnostics, 10
        )
        self.start_srv = self.create_service(Trigger, "~/start", self._start)
        self.cancel_srv = self.create_service(Trigger, "~/cancel", self._cancel)

        command_rate = float(self.params["command_rate_hz"])
        if command_rate <= 0.0:
            raise ValueError("command_rate_hz must be positive")
        self.timer = self.create_timer(1.0 / command_rate, self._update)

        self._status(
            f"Reverse double-clothoid prepared: endpoint=({self.plan['end_x']:.3f}, "
            f"{self.plan['end_y']:.3f}) m, "
            f"Rmin={self.plan['Rmin']:.4f} m, Lmin={self.plan['Lmin']:.4f} m, "
            f"Larc={self.plan['Larc']:.4f} m, "
            f"turn signs=({self.plan['turnSign1']:+d}, {self.plan['turnSign2']:+d}), "
            f"length={self.path_length:.3f} m, "
            f"speed={-self.constant_speed:.3f} m/s, "
            f"max steering={self.plan['max_delta_deg']:.2f} deg. "
            "Commands use /calibration/raw_command; motion starts only via /start."
        )
        self.get_logger().info(
            f"Waiting for /start. Motion enabled={self.enabled}. "
            f"Commands: {self.command_topic}; odometry: {self.odom_topic}."
        )

    # ----------------------------- ROS I/O -------------------------------
    def _steering_to_raw_servo(self, steering_rad: float) -> float:
        """Map physical steering angle to the measured asymmetric raw range.

        The mechanical steering command is first limited to +/-0.26 rad.
        Positive and negative directions have different measured full-scale
        angles, so they must be normalized with separate denominators.
        """
        steering = float(steering_rad)
        if not math.isfinite(steering):
            raise ValueError("Nonfinite steering angle")
        steering = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, steering),
        )
        if steering >= 0.0:
            raw = steering / self.servo_positive_full_scale
        else:
            raw = steering / self.servo_negative_full_scale
        # The raw protocol path inverts the servo sign; negate here so that
        # positive physical steering remains positive in the vehicle frame.
        return max(-1.0, min(1.0, -raw))

    def _send(self, speed_mps: float = 0.0, steering_rad: float = 0.0) -> bool:
        """Convert m/s and rad to rear rad/s and normalized raw servo."""
        if not self.context.ok():
            return False

        speed = float(speed_mps)
        if not math.isfinite(speed) or abs(speed) > self.max_raw_speed + 1e-9:
            raise ValueError(
                f"Requested speed must be finite and <= {self.max_raw_speed:.3f} m/s"
            )

        # The signed speed from the reverse planner is negative. Do not take
        # abs() here: the sign is what selects reverse motor rotation.
        steering = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, float(steering_rad))
        )

        rear_velocity_rad_s = speed / self.wheel_radius
        raw_servo = self._steering_to_raw_servo(steering)

        msg = CarRawCommand()
        msg.rear_velocity_rad_s = float(rear_velocity_rad_s)
        msg.raw_servo = float(raw_servo)
        try:
            self.command_pub.publish(msg)
            self.steering_angle_pub.publish(
                Float64(data=float(steering))
            )
        except Exception:
            # During Ctrl+C the ROS context or publisher can become invalid
            # before Python's finally block runs. Only suppress the exception
            # when shutdown is already in progress; otherwise preserve the
            # original error so a genuine publishing problem is visible.
            if self.context.ok():
                raise
            return False
        return True

    def _status(self, message: str) -> None:
        self.get_logger().info(message)
        if self.context.ok():
            self.status_pub.publish(String(data=message))

    @staticmethod
    def _json_safe(value):
        value = float(value)
        if math.isinf(value):
            return "Infinity" if value > 0 else "-Infinity"
        if math.isnan(value):
            return "NaN"
        return value

    def _publish_run_metadata(self):
        geometry_keys = (
            "Rmin", "Lmin", "Larc", "turnSign1", "turnSign2",
            "alphaLocal", "Rmin_allowed", "max_delta_deg",
        )
        summary_keys = (
            "length", "endpoint_error", "end_x", "end_y",
            "sequence1_length", "sequence2_length",
        )
        geometry = {}
        for key in geometry_keys:
            if key in self.plan:
                value = self.plan[key]
                geometry[key] = int(value) if key.startswith("turnSign") else self._json_safe(value)
        summary = {
            key: self._json_safe(self.plan[key])
            for key in summary_keys if key in self.plan
        }
        payload = {
            "created_at_utc": datetime.now(timezone.utc).isoformat(),
            "controller_node": self.get_fully_qualified_name(),
            "parameters": self.params,
            "computed_geometry": geometry,
            "plan_summary": summary,
        }
        self.metadata_pub.publish(String(data=json.dumps(
            payload, ensure_ascii=False, allow_nan=False
        )))


    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        now = time.monotonic()
        for item in msg.status:
            if item.name != "mtrackercar/serial":
                continue

            raw_level = item.level
            if isinstance(raw_level, (bytes, bytearray)):
                level = raw_level[0] if len(raw_level) == 1 else 255
            else:
                level = int(raw_level)

            self.serial_ok = level == 0
            self.serial_received_at = now
            if not self.serial_ok and self.phase == "running":
                self._safety_stop("MTracker serial diagnostics report an error")
            return

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not math.isfinite(norm) or abs(norm - 1.0) > 0.01:
            raise ValueError("Invalid odometry quaternion")
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_odometry(self, msg: Odometry) -> None:
        now_mono = time.monotonic()
        try:
            stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            now_ros = self.get_clock().now().nanoseconds * 1e-9
            age = now_ros - stamp
            if stamp <= 0.0 or not -0.05 <= age <= float(self.params["odom_timeout_s"]):
                raise ValueError("Stale odometry timestamp")

            if not msg.header.frame_id or msg.child_frame_id != self.base_frame:
                raise ValueError(
                    f"Expected odometry child_frame_id='{self.base_frame}' "
                    "and a nonempty frame_id"
                )
            if self.odom_frame and self.odom_frame != msg.header.frame_id:
                raise ValueError("Odometry frame changed during the run")

            position = msg.pose.pose.position
            yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
            pose = (float(position.x), float(position.y), yaw)
            speed = float(msg.twist.twist.linear.x)
            if not all(math.isfinite(value) for value in (*pose, speed)):
                raise ValueError("Nonfinite odometry value")

            if self.phase == "running" and self.previous_pose is not None:
                self._update_progress(pose)

            self.previous_pose = pose
            self.pose = pose
            self.measured_speed = speed
            self.odom_received_at = now_mono
            self.odom_frame = msg.header.frame_id

            if self.phase == "running":
                if abs(speed) > float(self.params["max_measured_speed_mps"]):
                    raise ValueError("Measured vehicle speed exceeded safety limit")
                if speed > 0.03:
                    raise ValueError(
                        "Robot is moving forward while reverse motion was requested"
                    )
        except ValueError as exc:
            self.odom_received_at = 0.0
            if self.phase == "running":
                self._safety_stop(str(exc))

    def _update_progress(self, pose) -> None:
        x, y, yaw = pose
        previous_x, previous_y, previous_yaw = self.previous_pose
        dx = x - previous_x
        dy = y - previous_y
        step = math.hypot(dx, dy)

        if step > float(self.params["max_odom_step_m"]):
            raise ValueError("Odometry position jump detected")

        self.total_odom_distance += step
        if self.total_odom_distance > self.path_length + 0.20:
            raise ValueError("Odometry travel exceeded planned path length")

        # Reverse displacement must have a negative component along body x.
        signed_longitudinal = dx * math.cos(previous_yaw) + dy * math.sin(previous_yaw)
        if step > 0.004 and signed_longitudinal > 0.012:
            raise ValueError("Unexpected forward displacement during reverse run")

        projected_s, cross_track, segment = project_pose_to_path(
            x,
            y,
            self.path_x_world,
            self.path_y_world,
            self.s,
            self.segment_index,
            search_back=4,
            search_ahead=80,
        )

        if cross_track > float(self.params["max_cross_track_error_m"]):
            raise ValueError(
                f"Cross-track error {cross_track:.3f} m exceeds the configured limit"
            )
        if projected_s < self.current_s - 0.025:
            raise ValueError("Path projection moved opposite to the planned reverse direction")
        if projected_s - self.current_s > 0.20:
            raise ValueError("Path progress jumped unexpectedly")

        if projected_s > self.current_s + 0.002:
            self.current_s = projected_s
            self.last_progress_at = time.monotonic()
        self.segment_index = segment

        # Signed cross-track error is measured relative to the reverse travel
        # tangent. Positive means the robot is left of that tangent. Because
        # the vehicle is reversing, the required steering correction sign is
        # opposite to forward tracking (see _reference_command()).
        self.signed_cross_track_error = self._signed_cross_track_from_segment(
            x, y, segment
        )
        theta_ref = float(np.interp(projected_s, self.s, self.path_theta_world))
        self.heading_error = wrap_angle(theta_ref - yaw)
        if abs(self.heading_error) > self.max_heading_error:
            raise ValueError(
                f"Heading error {math.degrees(abs(self.heading_error)):.1f} deg "
                "exceeds safety limit"
            )

    def _signed_cross_track_from_segment(self, x: float, y: float, segment: int) -> float:
        """Return signed lateral position error relative to the local path segment.

        Positive means the robot lies on the left-hand side of the path when
        looking in the direction of increasing path s.
        """
        i = max(0, min(int(segment), len(self.path_x_world) - 2))
        ax = float(self.path_x_world[i])
        ay = float(self.path_y_world[i])
        bx = float(self.path_x_world[i + 1])
        by = float(self.path_y_world[i + 1])
        vx = bx - ax
        vy = by - ay
        length_sq = vx * vx + vy * vy
        if length_sq <= 1e-16:
            return 0.0
        t = ((x - ax) * vx + (y - ay) * vy) / length_sq
        t = max(0.0, min(1.0, t))
        qx = ax + t * vx
        qy = ay + t * vy
        segment_length = math.sqrt(length_sq)
        tangent_x = vx / segment_length
        tangent_y = vy / segment_length
        normal_left_x = -tangent_y
        normal_left_y = tangent_x
        return (x - qx) * normal_left_x + (y - qy) * normal_left_y

    # --------------------------- Services --------------------------------
    def _check_start_conditions(self) -> None:
        if not self.enabled:
            raise ValueError("Motion is disabled. Launch with enable_motion:=true")
        if self.phase != "ready":
            raise ValueError("This controller is one-shot; restart the node for another run")
        if self.command_pub.get_subscription_count() != 1:
            raise ValueError(
                "Expected exactly one /calibration/raw_command subscriber (the MTracker driver)"
            )
        if self.count_publishers(self.command_topic) != 1:
            raise ValueError(
                "Another node is publishing raw motion commands; stop it before starting"
            )
        if self.pose is None or time.monotonic() - self.odom_received_at > float(
            self.params["odom_timeout_s"]
        ):
            raise ValueError("Fresh /wheel/odom data is required")
        if abs(self.measured_speed) > 0.01:
            raise ValueError("Robot must be stationary before starting")
        if bool(self.params["require_serial_diagnostics"]):
            if (
                not self.serial_ok
                or time.monotonic() - self.serial_received_at
                > float(self.params["diagnostics_timeout_s"])
            ):
                raise ValueError("Fresh OK mtrackercar/serial diagnostics are required")

    def _start(self, request, response):
        del request
        try:
            self._check_start_conditions()
            (
                self.path_x_world,
                self.path_y_world,
                self.path_theta_world,
            ) = transform_plan_to_pose(self.plan, self.pose)

            self.current_s = 0.0
            self.segment_index = 0
            self.previous_pose = self.pose
            self.total_odom_distance = 0.0
            self.signed_cross_track_error = 0.0
            self.heading_error = 0.0
            self.last_steering_command = 0.0
            self.run_started_at = time.monotonic()
            self.last_control_update = self.run_started_at
            self.last_tracking_log = self.run_started_at
            self.last_progress_at = self.run_started_at
            self.phase = "running"
            self._publish_reference_path()

            response.success = True
            response.message = (
                f"Reverse clothoid run started; length={self.path_length:.2f} m, "
                f"speed={-self.constant_speed:.2f} m/s"
            )
            self._status(response.message)
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def _cancel(self, request, response):
        del request
        self._safety_stop("Cancelled by operator")
        response.success = True
        response.message = "Zero-speed command sent"
        return response

    def _publish_reference_path(self) -> None:
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.odom_frame or "odom"

        for i in range(len(self.s)):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(self.path_x_world[i])
            pose.pose.position.y = float(self.path_y_world[i])
            pose.pose.position.z = 0.0
            yaw = float(self.path_theta_world[i])
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)

        self.path_pub.publish(path)

    # -------------------------- Controller -------------------------------
    def _feedback_is_fresh(self) -> None:
        now = time.monotonic()
        if self.pose is None or now - self.odom_received_at > float(
            self.params["odom_timeout_s"]
        ):
            raise ValueError("Odometry timeout")
        if bool(self.params["require_serial_diagnostics"]):
            if (
                not self.serial_ok
                or now - self.serial_received_at
                > float(self.params["diagnostics_timeout_s"])
            ):
                raise ValueError("Serial diagnostics missing, stale or not OK")

    def _reference_command(self, now: float):
        """Return speed and feedback-corrected physical steering angle.

        Feed-forward: curvature-derived angle from the clothoid.
        Feedback: heading correction plus Stanley-style lateral correction.
        The cross-track sign convention is documented in
        _signed_cross_track_from_segment().
        """
        steering_ff = float(np.interp(self.current_s, self.s, self.plan["delta"]))
        speed = float(np.interp(self.current_s, self.s, self.plan["v"]))

        cross_track = self.signed_cross_track_error
        if abs(cross_track) < float(self.params["cross_track_deadband_m"]):
            cross_track = 0.0
        heading_error = self.heading_error
        if abs(heading_error) < math.radians(float(self.params["heading_deadband_deg"])):
            heading_error = 0.0

        speed_for_feedback = max(abs(self.measured_speed), 0.5 * abs(speed))
        denominator = speed_for_feedback + float(
            self.params["steering_speed_softening_mps"]
        )
        cross_track_correction = math.atan2(
            float(self.params["cross_track_gain"]) * cross_track,
            max(denominator, 1e-4),
        )
        heading_correction = float(self.params["heading_gain"]) * heading_error

        # Reverse kinematics invert BOTH feedback signs compared with forward
        # travel: positive heading error needs negative delta, while positive
        # left-of-reverse-path error needs positive delta.
        steering_unlimited = (
            steering_ff - heading_correction + cross_track_correction
        )
        steering_limit = min(
            self.max_steering_angle,
            math.radians(float(self.params["delta_max_deg"])),
        )
        steering_desired = max(
            -steering_limit, min(steering_limit, steering_unlimited)
        )

        # Limit rate of commanded steering to avoid abrupt servo steps.
        dt = max(0.0, min(now - self.last_control_update, 0.10))
        max_step = math.radians(float(self.params["max_steering_rate_deg_s"])) * dt
        steering_command = max(
            self.last_steering_command - max_step,
            min(self.last_steering_command + max_step, steering_desired),
        )
        self.last_steering_command = steering_command
        self.last_control_update = now
        return speed, steering_command, steering_ff, steering_desired

    def _update(self) -> None:
        if self.phase == "running":
            try:
                self._feedback_is_fresh()
                now = time.monotonic()

                if now - self.run_started_at > float(self.params["max_run_time_s"]):
                    raise ValueError("Maximum run time reached")
                if now - self.last_progress_at > float(self.params["no_progress_timeout_s"]):
                    raise ValueError("No measurable odometry progress; stopping the reverse run")

                if self.path_length - self.current_s <= float(
                    self.params["endpoint_tolerance_m"]
                ):
                    self.phase = "finishing"
                    self.finish_started_at = now
                    self.stopped_stable_since = None
                    self._send(0.0, 0.0)
                    self._status(
                        "End of reference path reached; waiting for the vehicle to stop"
                    )
                    return

                speed, steering, steering_ff, steering_desired = self._reference_command(now)
                if abs(steering) > self.max_steering_angle + 1e-6:
                    raise ValueError("Steering command exceeds the physical angle limit")

                

                # Convert speed [m/s] to rear rad/s and the corrected physical
                # angle [rad] to the asymmetric normalized raw-servo command.
                self._send(speed, steering)

                if now - self.last_tracking_log >= 0.5:
                    raw_servo = self._steering_to_raw_servo(steering)
                    self.get_logger().info(
                        "Tracking: "
                        f"s={self.current_s:.2f}/{self.path_length:.2f} m, "
                        f"e_y={self.signed_cross_track_error:+.3f} m, "
                        f"e_heading={math.degrees(self.heading_error):+.2f} deg, "
                        f"delta_ff={math.degrees(steering_ff):+.2f} deg, "
                        f"delta_cmd={math.degrees(steering):+.2f} deg, "
                        f"raw_servo={raw_servo:+.3f}"
                    )
                    self.last_tracking_log = now

            except ValueError as exc:
                self._safety_stop(str(exc))

        elif self.phase == "finishing":
            self._send(0.0, 0.0)
            now = time.monotonic()
            if abs(self.measured_speed) <= 0.015:
                if self.stopped_stable_since is None:
                    self.stopped_stable_since = now
                elif now - self.stopped_stable_since >= 0.25:
                    self.phase = "completed"
                    self._status(
                        "Reverse clothoid completed; "
                        f"odometry distance={self.total_odom_distance:.3f} m"
                    )
            else:
                self.stopped_stable_since = None

            if now - self.finish_started_at > float(
                self.params["finish_stop_timeout_s"]
            ):
                self.phase = "stopped"
                self._status(
                    "Stop requested at path end; measured velocity did not settle "
                    "before timeout"
                )

        elif self.phase in ("completed", "stopped"):
            self._send(0.0, 0.0)

    def _safety_stop(self, reason: str) -> None:
        if self.phase in ("stopped", "completed"):
            self._send(0.0, 0.0)
            return
        self.phase = "stopped"
        self._send(0.0, 0.0)
        self._status(
            f"STOP: {reason}; odometry distance={self.total_odom_distance:.3f} m"
        )

    def shutdown_stop(self) -> None:
        """Try to send a few fresh stop commands before destroying the node."""
        if not self.context.ok():
            return
        for _ in range(3):
            if not self._send(0.0, 0.0):
                break
            time.sleep(0.02)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ClothoidReverseController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print(f"Failed to initialize clothoid controller: {exc}")
    finally:
        if node is not None:
            try:
                node.shutdown_stop()
            except Exception:
                # ROS may already have invalidated the context on SIGINT.
                # Do not let a shutdown-time publish error hide cleanup.
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
