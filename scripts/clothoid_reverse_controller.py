#!/usr/bin/env python3
"""Execute the two-sequence clothoid path in reverse on MTracker_Car.

This node sends AckermannDriveStamped to /drive_command and tracks progress
using /wheel/odom. Motion is disabled by default and can only be started via
/clothoid_reverse_controller/start after the driver, serial diagnostics and
odometry have been checked.
"""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from clothoid_planner import build_plan, project_pose_to_path, transform_plan_to_pose, wrap_angle


class ClothoidReverseController(Node):
    """Feed-forward clothoid controller with odometry-based progress/safety."""

    def __init__(self):
        super().__init__("clothoid_reverse_controller")

        # ------------------------------------------------------------------
        # Parameters mirrored from the uploaded MATLAB file.
        # d0 is 0.40 m here (not 0.0): Eq. (5) needs enough straight length
        # to ramp from/to rest without a speed step. See the accompanying note.
        # ------------------------------------------------------------------
        defaults = {
            "enable_motion": False,
            "wheelbase": 0.190,
            "delta_max_deg": 14.9,
            "d0": 0.40,
            "Rmin1": 3.0,
            "Lmin1": 1.0,
            "Larc1": 1.0,
            "turnSign1": 1,
            "Rmin2": 3.0,
            "Lmin2": 1.0,
            "Larc2": 1.0,
            "turnSign2": -1,
            "ds": 0.01,
            "x0": 0.0,
            "y0": 0.0,
            "theta0": 0.0,
            "Vmax": 0.25,
            "Vclothoid": 0.08,
            "ac": 0.15,
            "max_steering_rate_deg_s": 20.0,
            "topic_drive_command": "/drive_command",
            "topic_odometry": "/wheel/odom",
            "topic_diagnostics": "/diagnostics",
            "base_frame": "base_link",
            "require_serial_diagnostics": True,
            "command_rate_hz": 50.0,
            "odom_timeout_s": 0.15,
            "diagnostics_timeout_s": 2.5,
            "max_odom_step_m": 0.05,
            "max_cross_track_error_m": 0.15,
            "max_heading_error_deg": 35.0,
            "max_measured_speed_mps": 0.40,
            "endpoint_tolerance_m": 0.002,
            "launch_speed_mps": 0.025,
            "launch_distance_m": 0.003,
            "no_progress_timeout_s": 2.0,
            "max_run_time_s": 120.0,
            "finish_stop_timeout_s": 3.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.params = {name: self.get_parameter(name).value for name in defaults}
        self.enabled = bool(self.params["enable_motion"])
        self.base_frame = str(self.params["base_frame"])
        self.drive_topic = str(self.params["topic_drive_command"])
        self.odom_topic = str(self.params["topic_odometry"])
        self.diag_topic = str(self.params["topic_diagnostics"])

        self.plan = build_plan(self.params)
        self.s = self.plan["s"]
        self.path_length = float(self.plan["length"])
        self.max_heading_error = math.radians(float(self.params["max_heading_error_deg"]))
        self.max_steering_rate = math.radians(float(self.params["max_steering_rate_deg_s"]))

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
        self.last_status = "ready"

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, self.drive_topic, 1)
        self.path_pub = self.create_publisher(Path, "~/reference_path", 1)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._on_odometry, 20)
        self.diag_sub = self.create_subscription(
            DiagnosticArray, self.diag_topic, self._on_diagnostics, 10)
        self.start_srv = self.create_service(Trigger, "~/start", self._start)
        self.cancel_srv = self.create_service(Trigger, "~/cancel", self._cancel)

        timer_period = 1.0 / float(self.params["command_rate_hz"])
        if timer_period <= 0.0:
            raise ValueError("command_rate_hz must be positive")
        self.timer = self.create_timer(timer_period, self._update)

        self._status(
            f"Plan prepared: length={self.path_length:.3f} m, "
            f"max steering={self.plan['max_delta_deg']:.2f} deg, "
            f"v range=[{np.min(self.plan['v']):.3f}, {np.max(self.plan['v']):.3f}] m/s. "
            "Robot starts at s=0 and reverses along the generated path toward s=Ltotal."
        )
        self.get_logger().info(
            f"Waiting for /start. Motion enabled={self.enabled}. "
            f"Commands: {self.drive_topic}; odometry: {self.odom_topic}."
        )

    # ----------------------------- ROS I/O -------------------------------
    def _send(self, speed: float = 0.0, steering: float = 0.0) -> None:
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        # The MTracker driver expects the physical virtual-front-wheel angle
        # in radians. It handles the signed speed for reverse motion itself.
        self.drive_pub.publish(msg)

    def _status(self, message: str) -> None:
        self.get_logger().info(message)
        self.status_pub.publish(String(data=message))

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        now = time.monotonic()

        for item in msg.status:
            if item.name == "mtrackercar/serial":

                # ROS 2 DiagnosticStatus.level uses byte
                raw_level = item.level

                if isinstance(raw_level, (bytes, bytearray)):
                    level = raw_level[0] if len(raw_level) == 1 else 255
                else:
                    level = int(raw_level)

                self.serial_ok = (level == 0)
                self.serial_received_at = now

                if not self.serial_ok and self.phase == "running":
                    self._safety_stop(
                        "MTracker serial diagnostics report an error"
                    )

                return

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(norm) or abs(norm - 1.0) > 0.01:
            raise ValueError("Invalid odometry quaternion")
        return math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z),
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
                    f"Expected odometry child_frame_id='{self.base_frame}' and a nonempty frame_id")
            if self.odom_frame and self.odom_frame != msg.header.frame_id:
                raise ValueError("Odometry frame changed during the run")

            p = msg.pose.pose.position
            yaw = self._yaw_from_quaternion(msg.pose.pose.orientation)
            pose = (float(p.x), float(p.y), yaw)
            speed = float(msg.twist.twist.linear.x)
            if not all(math.isfinite(v) for v in (*pose, speed)):
                raise ValueError("Nonfinite odometry value")

            if self.phase == "running" and self.previous_pose is not None:
                self._update_progress(pose, speed)

            self.previous_pose = pose
            self.pose = pose
            self.measured_speed = speed
            self.odom_received_at = now_mono
            self.odom_frame = msg.header.frame_id
            if self.phase == "running":
                if abs(speed) > float(self.params["max_measured_speed_mps"]):
                    raise ValueError("Measured vehicle speed exceeded safety limit")
                if speed > 0.03:
                    raise ValueError("Robot is moving forward while reverse was requested")
        except ValueError as exc:
            self.odom_received_at = 0.0
            if self.phase == "running":
                self._safety_stop(str(exc))

    def _update_progress(self, pose, speed: float) -> None:
        x, y, yaw = pose
        px, py, previous_yaw = self.previous_pose
        dx, dy = x - px, y - py
        step = math.hypot(dx, dy)
        if step > float(self.params["max_odom_step_m"]):
            raise ValueError("Odometry position jump detected")
        self.total_odom_distance += step
        if self.total_odom_distance > self.path_length + 0.20:
            raise ValueError("Odometry travel exceeded planned path length")

        # While reversing, displacement should point opposite to the robot's
        # forward body x-axis. This catches a sign or drivetrain-direction error.
        signed_longitudinal = dx * math.cos(previous_yaw) + dy * math.sin(previous_yaw)
        if step > 0.004 and signed_longitudinal > 0.012:
            raise ValueError("Unexpected forward displacement during reverse run")

        projected_s, cross_track, segment = project_pose_to_path(
            x, y, self.path_x_world, self.path_y_world, self.s,
            self.segment_index, search_back=4, search_ahead=80,
        )
        if cross_track > float(self.params["max_cross_track_error_m"]):
            raise ValueError(
                f"Cross-track error {cross_track:.3f} m exceeds the configured limit")
        if projected_s < self.current_s - 0.025:
            raise ValueError("Path projection moved opposite to the planned reverse direction")
        if projected_s - self.current_s > 0.20:
            raise ValueError("Path progress jumped unexpectedly")

        if projected_s > self.current_s + 0.002:
            self.current_s = projected_s
            self.last_progress_at = time.monotonic()
        self.segment_index = segment
        theta_ref = float(np.interp(self.current_s, self.s, self.path_theta_world))
        heading_error = abs(wrap_angle(yaw - theta_ref))
        if heading_error > self.max_heading_error:
            raise ValueError(
                f"Heading error {math.degrees(heading_error):.1f} deg exceeds safety limit")

    # --------------------------- Services --------------------------------
    def _check_start_conditions(self) -> None:
        if not self.enabled:
            raise ValueError("Motion is disabled. Launch with enable_motion:=true")
        if self.phase != "ready":
            raise ValueError("This controller is one-shot; restart the node for another run")
        if self.drive_pub.get_subscription_count() != 1:
            raise ValueError("Expected exactly one /drive_command subscriber (the MTracker driver)")
        if self.count_publishers(self.drive_topic) != 1:
            raise ValueError("Another node is publishing drive commands; stop it before starting")
        if self.pose is None or time.monotonic() - self.odom_received_at > float(self.params["odom_timeout_s"]):
            raise ValueError("Fresh /wheel/odom data is required")
        if abs(self.measured_speed) > 0.01:
            raise ValueError("Robot must be stationary before starting")
        if bool(self.params["require_serial_diagnostics"]):
            if not self.serial_ok or time.monotonic() - self.serial_received_at > float(self.params["diagnostics_timeout_s"]):
                raise ValueError("Fresh OK mtrackercar/serial diagnostics are required")

    def _start(self, request, response):
        del request
        try:
            self._check_start_conditions()
            self.path_x_world, self.path_y_world, self.path_theta_world = transform_plan_to_pose(
                self.plan, self.pose)
            self.current_s = 0.0
            self.segment_index = 0
            self.previous_pose = self.pose
            self.total_odom_distance = 0.0
            self.run_started_at = time.monotonic()
            self.last_progress_at = self.run_started_at
            self.phase = "running"
            self._publish_reference_path()
            response.success = True
            response.message = (
                f"Reverse clothoid run started; length={self.path_length:.2f} m, "
                f"target speed <= {float(self.params['Vmax']):.2f} m/s")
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
        # Path is displayed in the actual execution order: current pose -> target.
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
        if self.pose is None or now - self.odom_received_at > float(self.params["odom_timeout_s"]):
            raise ValueError("Odometry timeout")
        if bool(self.params["require_serial_diagnostics"]):
            if not self.serial_ok or now - self.serial_received_at > float(self.params["diagnostics_timeout_s"]):
                raise ValueError("Serial diagnostics missing, stale or not OK")

    def _reference_command(self):
        d = float(self.current_s)
        speed = float(np.interp(d, self.s, self.plan["v"]))
        steering = float(np.interp(d, self.s, self.plan["delta"]))
        delta_ds = float(np.interp(d, self.s, self.plan["delta_ds"]))

        # Article page 4 also gives a maximum steering-wheel rate of 20 deg/s.
        # Slow the vehicle when necessary so the reference angle can be followed
        # without introducing a large steering lag. The physical steering angle
        # itself remains the direct Eq. (4) reference.
        if abs(delta_ds) > 1e-9:
            rate_limited_speed = self.max_steering_rate / abs(delta_ds)
            speed = -min(abs(speed), rate_limited_speed)

        # A distance-domain profile starts at v(0)=0. A tiny launch command is
        # needed to make the first odometry increment observable; after the
        # first few millimetres, Eq. (5) supplies the speed reference itself.
        if d < float(self.params["launch_distance_m"]):
            speed = -max(abs(speed), float(self.params["launch_speed_mps"]))
        return speed, steering

    def _update(self) -> None:
        if self.phase == "running":
            try:
                self._feedback_is_fresh()
                now = time.monotonic()
                if now - self.run_started_at > float(self.params["max_run_time_s"]):
                    raise ValueError("Maximum run time reached")
                if now - self.last_progress_at > float(self.params["no_progress_timeout_s"]):
                    raise ValueError("No measurable odometry progress; stopping the reverse run")
                if self.path_length - self.current_s <= float(self.params["endpoint_tolerance_m"]):
                    self.phase = "finishing"
                    self.finish_started_at = time.monotonic()
                    self.stopped_stable_since = None
                    self._send(0.0, 0.0)
                    self._status("End of reference path reached; waiting for the vehicle to stop")
                    return
                speed, steering = self._reference_command()
                if abs(steering) > math.radians(float(self.params["delta_max_deg"])) + 1e-6:
                    raise ValueError("Steering command exceeds the configured angle limit")
                self._send(speed, steering)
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
                        f"Reverse clothoid completed; odometry distance={self.total_odom_distance:.3f} m")
            else:
                self.stopped_stable_since = None
            if now - self.finish_started_at > float(self.params["finish_stop_timeout_s"]):
                self.phase = "stopped"
                self._status("Stop requested at path end; measured velocity did not settle before timeout")

        elif self.phase in ("completed", "stopped"):
            self._send(0.0, 0.0)

    def _safety_stop(self, reason: str) -> None:
        if self.phase in ("stopped", "completed"):
            self._send(0.0, 0.0)
            return
        self.phase = "stopped"
        self._send(0.0, 0.0)
        self._status(
            f"STOP: {reason}; odometry distance={self.total_odom_distance:.3f} m")

    def shutdown_stop(self) -> None:
        # Publish several fresh zero commands before shutting down the node.
        for _ in range(3):
            self._send(0.0, 0.0)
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
            node.shutdown_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
