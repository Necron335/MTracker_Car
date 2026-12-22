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
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from clothoid_planner import project_pose_to_path, wrap_angle
from obstacle_aware_planner import (
    CorrectionPointPlanningError,
    load_obstacles,
    build_paper_correction_point_plan,
)
from visualization_msgs.msg import Marker, MarkerArray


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
            # Goal is relative to the starting rear axle in the reverse-path frame:
            # +X points opposite the vehicle's forward direction.
            "ds": 0.01,
            "goal_x": 1.75,
            "goal_y": 0.0,
            "initial_yaw_deg": 0.0,
            # Fixed orientation of the parking slot in odom.  Unlike
            # initial_yaw_deg, this does not change with the vehicle pose.
            "parking_yaw_deg": 180.0,
            "correction_clothoid_speed_mps": 0.05,
            "arcRatio": 1.0,
            # Obstacle map and automatic arc-ratio search.
            "obstacle_file": "",
            "arc_ratio_search_min": 1.00,
            "arc_ratio_search_max": 3.00,
            "arc_ratio_search_step": 0.25,
            "approach_search_max_m": 3.00,
            "approach_search_step_m": 0.10,
            "correction_radius_margin": 1.05,
            "collision_sample_step_m": 0.01,
            "collision_clearance_m": 0.005,
            # Vehicle footprint relative to the rear-axle midpoint.
            "vehicle_length_m": 0.29,
            "vehicle_width_m": 0.22,
            "vehicle_rear_offset_m": 0.035,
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
            # The path has a geometric cusp when the vehicle changes from a
            # forward straight approach to reverse clothoid tracking. Ignore
            # small projection jitter at that cusp, but keep physical-motion
            # direction, cross-track and heading checks active.
            "gear_change_projection_backtrack_tolerance_m": 0.06,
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

        projection_tolerance = float(
            self.params["gear_change_projection_backtrack_tolerance_m"]
        )
        if (
            not math.isfinite(projection_tolerance)
            or not 0.0 <= projection_tolerance <= 0.15
        ):
            raise ValueError(
                "gear_change_projection_backtrack_tolerance_m must be in [0, 0.15]"
            )

        if (
            not math.isfinite(self.servo_positive_full_scale)
            or not math.isfinite(self.servo_negative_full_scale)
            or self.servo_positive_full_scale <= 0.0
            or self.servo_negative_full_scale <= 0.0
        ):
            raise ValueError("Servo full-scale angle magnitudes must be finite and positive")

        obstacle_file = str(self.params["obstacle_file"]).strip()
        self.obstacle_map = load_obstacles(obstacle_file) if obstacle_file else None
        self.plan = None
        self.s = None
        self.path_length = 0.0
        self.arc_search_info = None
        # The preview records the odometry pose used to place the checked path.
        # /start may activate it only while the vehicle remains at this pose.
        self.plan_start_pose = None
        self.gear_change_s = None
        self.gear_change_pending = False
        self.gear_change_done = False
        self.gear_change_started_at = 0.0
        self.gear_change_stable_since = None
        self.correction_point_world = None
        self.diagnostic_goal_world = None
        self.diagnostic_paths = []
        self.diagnostic_geometry_rejections = []
        self.diagnostic_path_marker_count = 0
        self.diagnostic_visualization_dirty = False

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
        path_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.path_pub = self.create_publisher(Path, "~/reference_path", path_qos)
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
        marker_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "~/visualization", marker_qos
        )
        self.diagnostic_marker_pub = self.create_publisher(
            MarkerArray, "~/diagnostic_trajectories", marker_qos
        )
        # Remove any latched/stale rejected curves as soon as this controller
        # instance starts. Diagnostics are only shown after a preview fails.
        self._clear_diagnostic_trajectories()
        self._publish_visualization()
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._on_odometry, 20
        )
        self.diag_sub = self.create_subscription(
            DiagnosticArray, self.diag_topic, self._on_diagnostics, 10
        )
        self.preview_srv = self.create_service(Trigger, "~/preview", self._preview)
        self.start_srv = self.create_service(Trigger, "~/start", self._start)
        self.cancel_srv = self.create_service(Trigger, "~/cancel", self._cancel)

        command_rate = float(self.params["command_rate_hz"])
        if command_rate <= 0.0:
            raise ValueError("command_rate_hz must be positive")
        self.timer = self.create_timer(1.0 / command_rate, self._update)

        obstacle_count = (
            len(self.obstacle_map["rectangles"]) if self.obstacle_map else 0
        )
        self._status(
            "Obstacle-aware straight-correction-point clothoid controller ready. "
            f"Obstacle rectangles={obstacle_count}; "
            f"automatic arcRatio search="
            f"{self.obstacle_map is not None} "
            f"({self.params['arc_ratio_search_min']:.2f}.."
            f"{self.params['arc_ratio_search_max']:.2f}, "
            f"step {self.params['arc_ratio_search_step']:.2f}). "
            "A collision-free plan is calculated by /preview. "
            "/start activates that preview only after checking fresh odometry. "
            "Commands use /calibration/raw_command."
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
            "alphaLocal", "Rmin_allowed", "max_delta_deg", "arcRatio",
            "r_min_first", "r_min_second", "max_steering_rate_deg_s",
        )
        summary_keys = (
            "length", "endpoint_error", "end_x", "end_y",
            "sequence1_length", "sequence2_length",
            "approach_length", "correction_to_goal_length",
        )
        geometry = {}
        for key in geometry_keys:
            if key in self.plan:
                value = self.plan[key]
                geometry[key] = (
                    int(value)
                    if key.startswith("turnSign")
                    else self._json_safe(value)
                )
        summary = {
            key: self._json_safe(self.plan[key])
            for key in summary_keys if key in self.plan
        }
        payload = {
            "created_at_utc": datetime.now(timezone.utc).isoformat(),
            "controller_node": self.get_fully_qualified_name(),
            "parameters": self.params,
            "obstacle_file": (
                self.obstacle_map["source"] if self.obstacle_map else None
            ),
            "computed_geometry": geometry,
            "plan_summary": summary,
            "planning_mode": self.plan.get("planning_mode"),
            "correction_point": self.plan.get("correction_point"),
            "maneuver_count": self.plan.get("maneuver_count"),
            "first_segment_direction": self.plan.get("first_segment_direction"),
            "approach_length_m": self.plan.get("approach_length"),
            "gear_change_s": self.plan.get("gear_change_s"),
            "arc_ratio_search": self.arc_search_info,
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
            self._publish_visualization()

            if self.phase == "running":
                if abs(speed) > float(self.params["max_measured_speed_mps"]):
                    raise ValueError("Measured vehicle speed exceeded safety limit")
                expected_forward = (
                    self.gear_change_pending and not self.gear_change_done
                )
                if expected_forward and speed < -0.03:
                    raise ValueError(
                        "Robot is moving backward while forward approach was requested"
                    )
                if not expected_forward and speed > 0.03:
                    raise ValueError("Robot is moving forward while reverse motion was requested")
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

        # Before the correction point, the path is searched in both local
        # directions. After the gear change, the polyline contains a cusp:
        # the forward approach and reverse clothoid share the same position
        # but travel in opposite directions. Lock projection to the reverse
        # branch so nearest-point tie-breaking cannot jump back onto the
        # already completed forward segment.
        reverse_leg_active = (
            self.gear_change_pending and self.gear_change_done
        )
        projected_s, cross_track, segment = project_pose_to_path(
            x,
            y,
            self.path_x_world,
            self.path_y_world,
            self.s,
            self.segment_index,
            search_back=0 if reverse_leg_active else 4,
            search_ahead=80,
        )

        expected_forward = (
            self.gear_change_pending and not self.gear_change_done
        )
        signed_longitudinal = dx * math.cos(previous_yaw) + dy * math.sin(previous_yaw)
        if step > 0.004:
            if expected_forward and signed_longitudinal < -0.012:
                raise ValueError("Odometry moved opposite to the forward approach")
            if not expected_forward and signed_longitudinal > 0.012:
                raise ValueError("Odometry moved forward during the reverse segment")

        if cross_track > float(self.params["max_cross_track_error_m"]):
            raise ValueError(
                f"Cross-track error {cross_track:.3f} m exceeds the configured limit"
            )
        backtrack = self.current_s - projected_s
        backtrack_tolerance = (
            float(self.params["gear_change_projection_backtrack_tolerance_m"])
            if reverse_leg_active
            else 0.025
        )
        if backtrack > backtrack_tolerance:
            raise ValueError(
                "Path projection moved backward by "
                f"{backtrack:.3f} m (allowed numerical tolerance "
                f"{backtrack_tolerance:.3f} m)"
            )
        if projected_s - self.current_s > 0.20:
            raise ValueError("Path progress jumped unexpectedly")

        # A small backward projection is localization/polyline noise, not
        # actual reverse motion. Keep progress monotonic; the independent
        # signed-odometry check above still stops real motion in the wrong
        # direction.
        if backtrack > 0.0:
            projected_s = self.current_s
            segment = max(segment, self.segment_index)

        if projected_s > self.current_s + 0.002:
            self.current_s = projected_s
            self.last_progress_at = time.monotonic()
        self.segment_index = segment

        # Signed cross-track error is measured relative to the direction of
        # increasing path distance. Its controller sign is selected from the
        # active motion direction in _reference_command().
        self.signed_cross_track_error = self._signed_cross_track_from_segment(
            x, y, segment
        )
        theta_ref = float(np.interp(projected_s, self.s, self.path_theta_world))
        self.heading_error = wrap_angle(theta_ref - yaw)
        if abs(self.heading_error) > self.max_heading_error:
            raise ValueError(
                f"Heading error {math.degrees(abs(self.heading_error)):.1f} deg "
                f"exceeds safety limit; reference yaw={math.degrees(theta_ref):.1f} deg, "
                f"measured yaw={math.degrees(yaw):.1f} deg"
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

    def _select_collision_free_plan(self):
        """Select, validate and publish a plan without sending a drive command."""
        if (
            self.obstacle_map is not None
            and self.obstacle_map["frame_id"] != self.odom_frame
        ):
            raise ValueError(
                "Obstacle frame_id "
                f"'{self.obstacle_map['frame_id']}' does not match odometry "
                f"frame_id '{self.odom_frame}'"
            )

        if self.pose is None:
            raise ValueError("Fresh /wheel/odom data is required for planning")
        planning_pose = tuple(float(value) for value in self.pose)

        expected_yaw = math.radians(float(self.params["initial_yaw_deg"]))
        yaw_error = abs(wrap_angle(planning_pose[2] - expected_yaw))
        if yaw_error > math.radians(5.0):
            raise ValueError(
                "Measured odometry yaw does not match initial_yaw_deg "
                f"({math.degrees(yaw_error):.1f} deg difference). "
                "Set the initial yaw to the robot's physical orientation and reset odometry."
            )

        (
            selected_plan,
            path_x,
            path_y,
            path_theta,
            search_info,
        ) = build_paper_correction_point_plan(
            self.params,
            self.obstacle_map,
            planning_pose,
            parking_yaw_deg=float(self.params["parking_yaw_deg"]),
            arc_ratio_min=float(self.params["arc_ratio_search_min"]),
            arc_ratio_max=float(self.params["arc_ratio_search_max"]),
            arc_ratio_step=float(self.params["arc_ratio_search_step"]),
            vehicle_length=float(self.params["vehicle_length_m"]),
            approach_search_max_m=float(self.params["approach_search_max_m"]),
            approach_search_step_m=float(self.params["approach_search_step_m"]),
            correction_radius_margin=float(self.params["correction_radius_margin"]),
            vehicle_width=float(self.params["vehicle_width_m"]),
            rear_offset=float(self.params["vehicle_rear_offset_m"]),
            clearance=float(self.params["collision_clearance_m"]),
            sample_step=float(self.params["collision_sample_step_m"]),
        )

        speed_profile = np.asarray(selected_plan["v"], dtype=float)
        steering_profile = np.asarray(selected_plan["delta"], dtype=float)
        if not np.all(np.isfinite(speed_profile)):
            raise ValueError("Planner produced a nonfinite speed profile")
        if np.any(speed_profile > self.max_raw_speed + 1e-9):
            raise ValueError("Planner speed profile exceeds the configured forward speed limit")
        if np.any(np.abs(speed_profile) > self.max_raw_speed + 1e-9):
            raise ValueError(
                "Reverse clothoid speed magnitude exceeds max_raw_speed_mps; "
                "calibration_raw is limited to 0.10 m/s by the driver"
            )
        if np.max(np.abs(steering_profile)) > self.max_steering_angle + 1e-6:
            raise ValueError(
                "Clothoid steering profile exceeds max_steering_angle_rad"
            )

        self.plan = selected_plan
        self.s = self.plan["s"]
        self.path_length = float(self.plan["length"])
        self.arc_search_info = search_info
        self.params["arcRatio"] = float(self.plan["arcRatio"])
        self.path_x_world = path_x
        self.path_y_world = path_y
        self.path_theta_world = path_theta
        self.plan_start_pose = planning_pose
        self.gear_change_s = selected_plan.get("gear_change_s")
        self.gear_change_pending = self.gear_change_s is not None
        self.gear_change_done = False
        self.gear_change_started_at = 0.0
        self.gear_change_stable_since = None
        correction = selected_plan.get("correction_point", {})
        self.correction_point_world = (
            (float(correction["world_x"]), float(correction["world_y"]))
            if correction else None
        )
        self._publish_run_metadata()
        self._publish_reference_path()
        self._publish_visualization()
        return search_info

    def _preview(self, request, response):
        """Generate and visualize a safe plan without enabling vehicle motion."""
        del request
        try:
            if self.phase != "ready":
                raise ValueError("Preview is available only before the one-shot run starts")
            if self.pose is None or time.monotonic() - self.odom_received_at > float(
                self.params["odom_timeout_s"]
            ):
                raise ValueError("Fresh /wheel/odom data is required for preview")
            if abs(self.measured_speed) > 0.01:
                raise ValueError("Robot must be stationary to preview a trajectory")

            # A new preview replaces any previous solution or diagnostic
            # overlay. Publish an empty reference path so RViz cannot leave a
            # stale green path visible after the new candidate search fails.
            self.plan = None
            self.arc_search_info = None
            self.plan_start_pose = None
            self.path_x_world = None
            self.path_y_world = None
            self.path_theta_world = None
            self.correction_point_world = None
            self.diagnostic_goal_world = None
            self.diagnostic_paths = []
            self.diagnostic_geometry_rejections = []
            self.diagnostic_visualization_dirty = False
            self._clear_diagnostic_trajectories()
            self._publish_empty_reference_path()
            self._publish_visualization()

            search_info = self._select_collision_free_plan()
            # Even if the direct search rejected several candidates before
            # finding a valid direct/fallback plan, do not display those
            # rejected paths when a safe plan exists.
            self._clear_diagnostic_trajectories()
            response.success = True
            if self.plan.get("planning_mode") == "direct":
                response.message = (
                    "Direct one-manoeuvre reverse plan ready "
                    "(no motion command sent): "
                    f"length={self.path_length:.2f} m, "
                    f"arcRatio={self.plan['arcRatio']:.2f}, "
                    f"safe direct candidates={search_info['collision_free']}/"
                    f"{search_info['candidates_tested']}. "
                    "The fixed approach point is not needed."
                )
            else:
                approach = self.plan["correction_point"]
                first_segment_description = (
                    "straight backward, then continue reversing"
                    if self.plan["first_segment_direction"] == "reverse"
                    else "straight forward, stop, then reverse"
                )
                correction_side = approach.get("side", "unknown")
                response.message = (
                    "Paper correction-point plan ready (no motion command sent): "
                    f"initial heading error="
                    f"{self.plan['initial_yaw_error_deg']:+.1f} deg, "
                    f"parking yaw={self.plan['parking_yaw_deg']:.1f} deg, "
                    f"correction point {correction_side} at "
                    f"({approach['world_x']:.3f}, "
                    f"{approach['world_y']:.3f}) m, "
                    f"first segment is {first_segment_description}, "
                    f"manoeuvres={self.plan['maneuver_count']}, "
                    f"straight approach={self.plan['approach_length']:.2f} m, "
                    f"clothoid connector={self.plan['correction_to_goal_length']:.2f} m, "
                    f"arcRatio seed={self.plan['arcRatio']:.2f}, "
                    f"collision-free candidates={search_info['collision_free']}/"
                    f"{search_info['candidates_tested']}"
                )
            self._status(response.message)
        except CorrectionPointPlanningError as exc:
            # These paths deliberately violate a vehicle or obstacle
            # constraint. Keep them out of self.plan and /reference_path.
            self.plan = None
            self.arc_search_info = None
            self.plan_start_pose = None
            self.path_x_world = None
            self.path_y_world = None
            self.path_theta_world = None
            self.correction_point_world = exc.correction_point_world
            self.diagnostic_goal_world = exc.goal_world
            self.diagnostic_paths = exc.diagnostic_paths
            self.diagnostic_geometry_rejections = exc.geometry_rejections
            self.diagnostic_visualization_dirty = True
            self._publish_visualization()
            for candidate in self.diagnostic_paths:
                self.get_logger().warning(
                    "Rejected arcRatio="
                    f"{candidate['arc_ratio']:.2f}: {candidate['reason']}"
                )
            for rejected in self.diagnostic_geometry_rejections:
                self.get_logger().warning(
                    "Unconstructable arcRatio="
                    f"{rejected['arc_ratio']:.2f}: {rejected['reason']}"
                )
            response.success = False
            response.message = (
                f"{exc}. RViz displays {len(self.diagnostic_paths)} generated "
                "but rejected trajectories: red=steering limit, "
                "orange=collision, purple=both. Diagnostic paths cannot be started."
            )
            self.get_logger().error(response.message)
            self._status(response.message)
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            self.get_logger().error(response.message)
        return response

    def _start(self, request, response):
        del request
        try:
            self._check_start_conditions()

            # Planning sweeps nine arcRatio candidates and may also inspect
            # several rear correction-point distances. Do this in /preview
            # while stationary; keep /start short so the executor can continue
            # servicing odometry and the controller timer.
            if (
                self.plan is None
                or self.arc_search_info is None
                or self.plan_start_pose is None
            ):
                raise ValueError(
                    "No prepared collision-free plan. Call "
                    "/clothoid_reverse_controller/preview first, wait for "
                    "fresh odometry, then call /start."
                )

            current_pose = tuple(float(value) for value in self.pose)
            pose_distance = math.hypot(
                current_pose[0] - self.plan_start_pose[0],
                current_pose[1] - self.plan_start_pose[1],
            )
            yaw_difference = abs(
                wrap_angle(current_pose[2] - self.plan_start_pose[2])
            )
            if (
                pose_distance > 0.03
                or yaw_difference > math.radians(3.0)
            ):
                raise ValueError(
                    "Vehicle pose changed since preview "
                    f"({pose_distance:.3f} m, "
                    f"{math.degrees(yaw_difference):.1f} deg). "
                    "Stop the vehicle and call /preview again."
                )

            search_info = self.arc_search_info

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
            self.gear_change_done = False
            self.gear_change_stable_since = None
            self.phase = "running"

            response.success = True
            if self.plan.get("planning_mode") == "direct":
                selected_description = "Direct one-manoeuvre reverse plan"
                approach_description = ""
            else:
                selected_description = "Straight correction-point fallback plan"
                approach = self.plan["correction_point"]
                approach_description = (
                    f"approach={approach['world_x']:.3f},"
                    f"{approach['world_y']:.3f} m, "
                )
            response.message = (
                f"{selected_description} selected: "
                f"manoeuvres={self.plan['maneuver_count']}, "
                f"{approach_description}"
                f"initial heading error={self.plan.get('initial_yaw_error_deg', 0.0):+.1f} deg, "
                f"parking yaw={self.plan.get('parking_yaw_deg', 0.0):.1f} deg, "
                f"arcRatio seed={self.plan['arcRatio']:.2f}, "
                f"length={self.path_length:.2f} m, "
                f"safe candidates={search_info['collision_free']}/"
                f"{search_info['candidates_tested']}, "
                f"first direction={self.plan['first_segment_direction']}, "
                f"clothoid reverse speed={-float(self.plan['constant_speed_mps']):.2f} m/s"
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

    def _publish_empty_reference_path(self) -> None:
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.odom_frame or "odom"
        self.path_pub.publish(path)

    def _publish_reference_path(self) -> None:
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.odom_frame or "odom"

        for i in range(len(self.s)):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(self.path_x_world[i])
            pose.pose.position.y = float(self.path_y_world[i])
            # Lift the reference path slightly above RViz's z=0 grid to avoid
            # depth-buffer z-fighting and make the path visible on the floor.
            pose.pose.position.z = 0.025
            yaw = float(self.path_theta_world[i])
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)

        self.path_pub.publish(path)

    def _clear_diagnostic_trajectories(self) -> None:
        """Remove every rejected-candidate marker from the RViz diagnostic display.

        This topic is separate from the valid reference path. DELETEALL makes
        cleanup robust across previews and controller restarts, where the
        previous marker count is no longer available.
        """
        marker = Marker()
        marker.header.frame_id = self.odom_frame or "odom"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.action = Marker.DELETEALL
        array = MarkerArray()
        array.markers.append(marker)
        self.diagnostic_marker_pub.publish(array)
        self.diagnostic_path_marker_count = 0
        self.diagnostic_visualization_dirty = False

    def _publish_visualization(self) -> None:
        """Publish the wall/recess, rear-axle-referenced vehicle and goal markers."""
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        if self.obstacle_map is not None:
            for index, box in enumerate(self.obstacle_map["rectangles"]):
                marker = Marker()
                marker.header.frame_id = self.obstacle_map["frame_id"]
                marker.header.stamp = stamp
                marker.ns = "obstacles"
                marker.id = index
                marker.type = Marker.CUBE
                marker.action = Marker.ADD
                marker.pose.position.x = box["center_x"]
                marker.pose.position.y = box["center_y"]
                marker.pose.position.z = box["height"] / 2.0
                marker.pose.orientation.z = math.sin(box["yaw"] / 2.0)
                marker.pose.orientation.w = math.cos(box["yaw"] / 2.0)
                marker.scale.x = box["length"]
                marker.scale.y = box["width"]
                marker.scale.z = box["height"]
                marker.color.r = 0.82
                marker.color.g = 0.16
                marker.color.b = 0.12
                marker.color.a = 0.95
                marker_array.markers.append(marker)

        vehicle = Marker()
        vehicle.header.frame_id = self.odom_frame or "odom"
        vehicle.header.stamp = stamp
        vehicle.ns = "vehicle"
        vehicle.id = 1000
        vehicle.type = Marker.CUBE
        vehicle.action = Marker.ADD if self.pose is not None else Marker.DELETE
        if self.pose is not None:
            x, y, yaw = self.pose
            center_offset = (
                float(self.params["vehicle_length_m"]) / 2.0
                - float(self.params["vehicle_rear_offset_m"])
            )
            vehicle.pose.position.x = x + center_offset * math.cos(yaw)
            vehicle.pose.position.y = y + center_offset * math.sin(yaw)
            vehicle.pose.position.z = 0.045
            vehicle.pose.orientation.z = math.sin(yaw / 2.0)
            vehicle.pose.orientation.w = math.cos(yaw / 2.0)
            vehicle.scale.x = float(self.params["vehicle_length_m"])
            vehicle.scale.y = float(self.params["vehicle_width_m"])
            vehicle.scale.z = 0.09
            vehicle.color.r = 0.10
            vehicle.color.g = 0.35
            vehicle.color.b = 0.95
            vehicle.color.a = 0.90
        marker_array.markers.append(vehicle)

        # A plain rectangular vehicle marker is visually unchanged by a
        # 180-degree yaw rotation. Add an arrow so the body heading is clear.
        heading = Marker()
        heading.header.frame_id = self.odom_frame or "odom"
        heading.header.stamp = stamp
        heading.ns = "vehicle"
        heading.id = 1004
        heading.type = Marker.ARROW
        heading.action = (
            Marker.ADD if self.pose is not None else Marker.DELETE
        )
        if self.pose is not None:
            x, y, yaw = self.pose
            heading.pose.position.x = float(x)
            heading.pose.position.y = float(y)
            heading.pose.position.z = 0.12
            heading.pose.orientation.z = math.sin(yaw / 2.0)
            heading.pose.orientation.w = math.cos(yaw / 2.0)
            heading.scale.x = 0.24
            heading.scale.y = 0.045
            heading.scale.z = 0.07
            heading.color.r = 1.0
            heading.color.g = 0.75
            heading.color.b = 0.05
            heading.color.a = 1.0
        marker_array.markers.append(heading)

        goal = Marker()
        goal.header.frame_id = self.odom_frame or "odom"
        goal.header.stamp = stamp
        goal.ns = "goal"
        goal.id = 1001
        goal.type = Marker.SPHERE
        has_planned_goal = (
            self.path_x_world is not None and len(self.path_x_world) > 0
        )
        has_diagnostic_goal = self.diagnostic_goal_world is not None
        goal.action = (
            Marker.ADD
            if has_planned_goal or has_diagnostic_goal
            else Marker.DELETE
        )
        if goal.action == Marker.ADD:
            if has_planned_goal:
                goal_x = float(self.path_x_world[-1])
                goal_y = float(self.path_y_world[-1])
            else:
                goal_x = float(self.diagnostic_goal_world[0])
                goal_y = float(self.diagnostic_goal_world[1])
            goal.pose.position.x = goal_x
            goal.pose.position.y = goal_y
            goal.pose.position.z = 0.10
            goal.pose.orientation.w = 1.0
            goal.scale.x = 0.09
            goal.scale.y = 0.09
            goal.scale.z = 0.09
            goal.color.r = 0.10
            goal.color.g = 0.95
            goal.color.b = 0.20
            goal.color.a = 1.0
        marker_array.markers.append(goal)

        correction = Marker()
        correction.header.frame_id = self.odom_frame or "odom"
        correction.header.stamp = stamp
        correction.ns = "correction_point"
        correction.id = 1002
        correction.type = Marker.SPHERE
        correction.action = (
            Marker.ADD if self.correction_point_world is not None else Marker.DELETE
        )
        if self.correction_point_world is not None:
            correction.pose.position.x = float(self.correction_point_world[0])
            correction.pose.position.y = float(self.correction_point_world[1])
            correction.pose.position.z = 0.12
            correction.pose.orientation.w = 1.0
            correction.scale.x = 0.14
            correction.scale.y = 0.14
            correction.scale.z = 0.14
            correction.color.r = 1.0
            correction.color.g = 0.65
            correction.color.b = 0.05
            correction.color.a = 1.0
        marker_array.markers.append(correction)

        # Keep the orange correction-point sphere only. Publish DELETE for
        # the former text marker so it is also removed from latched RViz state.
        correction_label = Marker()
        correction_label.header.frame_id = self.odom_frame or "odom"
        correction_label.header.stamp = stamp
        correction_label.ns = "correction_point"
        correction_label.id = 1003
        correction_label.action = Marker.DELETE
        marker_array.markers.append(correction_label)

        if self.diagnostic_visualization_dirty:
            diagnostic_array = MarkerArray()
            # Visualize every generated candidate that was rejected. These
            # LINE_STRIP markers are intentionally separate from /reference_path:
            # rejected curves are diagnostics only and cannot be activated.
            for index, candidate in enumerate(self.diagnostic_paths):
                rejected = Marker()
                rejected.header.frame_id = self.odom_frame or "odom"
                rejected.header.stamp = stamp
                rejected.ns = "invalid_trajectories"
                rejected.id = index
                rejected.type = Marker.LINE_STRIP
                rejected.action = Marker.ADD
                rejected.pose.orientation.w = 1.0
                rejected.scale.x = 0.014
                rejected.color.a = 0.78
                reason_code = candidate["reason_code"]
                if reason_code == "steering_limit":
                    rejected.color.r = 1.0
                    rejected.color.g = 0.08
                    rejected.color.b = 0.08
                elif reason_code == "collision":
                    rejected.color.r = 1.0
                    rejected.color.g = 0.48
                    rejected.color.b = 0.02
                else:
                    rejected.color.r = 0.78
                    rejected.color.g = 0.12
                    rejected.color.b = 1.0

                for x_value, y_value in zip(candidate["x"], candidate["y"]):
                    rejected.points.append(
                        Point(
                            x=float(x_value),
                            y=float(y_value),
                            z=0.045,
                        )
                    )
                diagnostic_array.markers.append(rejected)

            # Delete markers left over from a previous failed preview when the
            # new preview has fewer rejected candidates or succeeds completely.
            for old_id in range(
                len(self.diagnostic_paths),
                self.diagnostic_path_marker_count,
            ):
                deleted = Marker()
                deleted.header.frame_id = self.odom_frame or "odom"
                deleted.header.stamp = stamp
                deleted.ns = "invalid_trajectories"
                deleted.id = old_id
                deleted.action = Marker.DELETE
                diagnostic_array.markers.append(deleted)
            self.diagnostic_path_marker_count = len(self.diagnostic_paths)

            diagnostic_summary = Marker()
            diagnostic_summary.header.frame_id = self.odom_frame or "odom"
            diagnostic_summary.header.stamp = stamp
            diagnostic_summary.ns = "diagnostic_summary"
            diagnostic_summary.id = 0
            diagnostic_summary.type = Marker.TEXT_VIEW_FACING
            has_diagnostics = bool(
                self.diagnostic_paths or self.diagnostic_geometry_rejections
            )
            diagnostic_summary.action = (
                Marker.ADD if has_diagnostics else Marker.DELETE
            )
            if has_diagnostics:
                if self.pose is not None:
                    diagnostic_summary.pose.position.x = float(self.pose[0])
                    diagnostic_summary.pose.position.y = float(self.pose[1])
                diagnostic_summary.pose.position.z = 0.48
                diagnostic_summary.pose.orientation.w = 1.0
                diagnostic_summary.scale.z = 0.075
                diagnostic_summary.color.r = 1.0
                diagnostic_summary.color.g = 1.0
                diagnostic_summary.color.b = 1.0
                diagnostic_summary.color.a = 1.0
                diagnostic_summary.text = (
                    f"NO VALID PLAN: {len(self.diagnostic_paths)} rejected paths; "
                    "RED=steering limit, ORANGE=collision, PURPLE=both; "
                    f"{len(self.diagnostic_geometry_rejections)} candidates "
                    "could not be constructed"
                )
            diagnostic_array.markers.append(diagnostic_summary)


            self.diagnostic_marker_pub.publish(diagnostic_array)
        self.marker_pub.publish(marker_array)
        self.diagnostic_visualization_dirty = False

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
        planned_speed = float(
            np.interp(self.current_s, self.s, np.asarray(self.plan["v"], dtype=float))
        )
        if self.gear_change_pending and not self.gear_change_done:
            # Only the forward straight approach is active before the
            # confirmed stop at the correction point.
            speed = max(0.0, planned_speed)
        else:
            # After the gear change, or for a one-manoeuvre reverse approach,
            # the planned profile is strictly nonpositive.
            speed = min(0.0, planned_speed)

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

        # For forward travel, positive heading error requires positive
        # steering and positive left-of-path error requires negative steering.
        # Reverse travel inverts both feedback signs.
        direction = 1.0 if speed >= 0.0 else -1.0
        steering_unlimited = (
            steering_ff
            + direction * heading_correction
            - direction * cross_track_correction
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

                if (
                    self.gear_change_pending
                    and not self.gear_change_done
                    and self.gear_change_s is not None
                    and self.current_s >= self.gear_change_s - 0.01
                ):
                    self.phase = "gear_change"
                    self.gear_change_started_at = now
                    self.gear_change_stable_since = None
                    self._send(0.0, 0.0)
                    self._status(
                        "Correction point reached; stopping before reverse manoeuvre"
                    )
                    return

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
                        f"speed={speed:+.3f} m/s, "
                        f"e_y={self.signed_cross_track_error:+.3f} m, "
                        f"e_heading={math.degrees(self.heading_error):+.2f} deg, "
                        f"delta_ff={math.degrees(steering_ff):+.2f} deg, "
                        f"delta_cmd={math.degrees(steering):+.2f} deg, "
                        f"raw_servo={raw_servo:+.3f}"
                    )
                    self.last_tracking_log = now

            except ValueError as exc:
                self._safety_stop(str(exc))

        elif self.phase == "gear_change":
            self._send(0.0, 0.0)
            now = time.monotonic()
            if abs(self.measured_speed) <= 0.015:
                if self.gear_change_stable_since is None:
                    self.gear_change_stable_since = now
                elif now - self.gear_change_stable_since >= 0.25:
                    self.gear_change_done = True
                    # Re-anchor projection at the first segment of the
                    # reverse clothoid. The forward approach and reverse
                    # return meet at a cusp, so searching behind this index
                    # can incorrectly select the completed forward branch.
                    if self.gear_change_s is not None:
                        junction_segment = int(
                            np.searchsorted(
                                self.s,
                                float(self.gear_change_s),
                                side="right",
                            )
                        ) - 1
                        self.segment_index = max(
                            0,
                            min(junction_segment, len(self.s) - 2),
                        )
                        # Discard any forward-approach overshoot from the
                        # progress accumulator. The reverse clothoid begins
                        # exactly at the gear-change station; retaining a
                        # slightly larger forward-leg s can make its first
                        # valid reverse projection look like backward travel.
                        self.current_s = float(self.gear_change_s)
                    self.previous_pose = self.pose
                    self.phase = "running"
                    self.last_progress_at = now
                    self.last_control_update = now
                    self._status(
                        "Vehicle stopped at correction point; reverse projection "
                        "locked to the clothoid branch"
                    )
            else:
                self.gear_change_stable_since = None
            if now - self.gear_change_started_at > float(
                self.params["finish_stop_timeout_s"]
            ):
                self._safety_stop(
                    "Vehicle did not stop at the correction point before timeout"
                )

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
