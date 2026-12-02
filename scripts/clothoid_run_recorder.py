#!/usr/bin/env python3
"""Record measured odometry and the clothoid reference path for one run.

The controller publishes:
  /wheel/odom                                  nav_msgs/Odometry
  /clothoid_reverse_controller/reference_path nav_msgs/Path
  /clothoid_reverse_controller/status         std_msgs/String
  /clothoid_reverse_controller/run_metadata   std_msgs/String (JSON, latched)

A run folder is created when the reference path is published (i.e. after the
/start service has successfully transformed the plan into the odometry frame).
Raw CSV/JSON files are saved automatically on completion, stop, or Ctrl+C.
If matplotlib is installed, a PNG summary is generated automatically too.
"""

from __future__ import annotations

import csv
import json
import math
import os
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import rclpy
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64, String


class ClothoidRunRecorder(Node):
    def __init__(self) -> None:
        super().__init__("clothoid_run_recorder")

        self.declare_parameter("output_dir", "~/mtracker_runs")
        self.declare_parameter("topic_odometry", "/wheel/odom")
        self.declare_parameter(
            "topic_reference_path",
            "/clothoid_reverse_controller/reference_path",
        )
        self.declare_parameter(
            "topic_status", "/clothoid_reverse_controller/status"
        )
        self.declare_parameter(
            "topic_metadata", "/clothoid_reverse_controller/run_metadata"
        )
        self.declare_parameter(
            "topic_steering", "/clothoid_reverse_controller/steering_angle_command"
        )

        self.output_root = Path(
            os.path.expandvars(
                os.path.expanduser(str(self.get_parameter("output_dir").value))
            )
        )
        self.odom_topic = str(self.get_parameter("topic_odometry").value)
        self.path_topic = str(self.get_parameter("topic_reference_path").value)
        self.status_topic = str(self.get_parameter("topic_status").value)
        self.metadata_topic = str(self.get_parameter("topic_metadata").value)
        self.steering_topic = str(self.get_parameter("topic_steering").value)

        self.pre_roll: deque[dict[str, float | str]] = deque(maxlen=500)
        self.odom_rows: list[dict[str, float | str]] = []
        self.reference_rows: list[dict[str, float]] = []
        self.steering_rows: list[dict[str, float]] = []
        self.metadata: dict[str, Any] | None = None
        self.run_dir: Path | None = None
        self.frame_id = ""
        self.recording = False
        self.finalized = False
        self.first_stamp: float | None = None

        # Match the controller's transient-local publisher so metadata sent
        # during controller startup is still delivered to this recorder.
        metadata_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._on_odometry, 50
        )
        self.path_sub = self.create_subscription(
            PathMsg, self.path_topic, self._on_reference_path, 1
        )
        self.status_sub = self.create_subscription(
            String, self.status_topic, self._on_status, 10
        )
        self.metadata_sub = self.create_subscription(
            String, self.metadata_topic, self._on_metadata, metadata_qos
        )
        self.steering_sub = self.create_subscription(
            Float64, self.steering_topic, self._on_steering, 50
        )

        self.get_logger().info(
            "Recorder ready. Waiting for the controller to publish its reference "
            f"path. Odometry={self.odom_topic}, reference={self.path_topic}, "
            f"output={self.output_root}"
        )

    @staticmethod
    def _stamp_seconds(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _odometry_row(self, msg: Odometry) -> dict[str, float | str] | None:
        stamp = self._stamp_seconds(msg.header.stamp)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        twist = msg.twist.twist
        yaw = self._yaw_from_quaternion(q)
        values = (
            stamp,
            float(p.x),
            float(p.y),
            yaw,
            float(twist.linear.x),
            float(twist.linear.y),
            float(twist.angular.z),
        )
        if stamp <= 0.0 or not all(math.isfinite(v) for v in values):
            return None
        return {
            "stamp_sec": stamp,
            "x_m": values[1],
            "y_m": values[2],
            "yaw_rad": values[3],
            "linear_x_mps": values[4],
            "linear_y_mps": values[5],
            "yaw_rate_rps": values[6],
            "frame_id": str(msg.header.frame_id),
        }

    def _on_odometry(self, msg: Odometry) -> None:
        row = self._odometry_row(msg)
        if row is None:
            return
        if self.recording and not self.finalized:
            self.odom_rows.append(row)
        elif not self.recording:
            self.pre_roll.append(row)

    def _on_reference_path(self, msg: PathMsg) -> None:
        if self.recording or self.finalized or not msg.poses:
            return

        now = datetime.now().astimezone()
        run_name = now.strftime("%Y%m%d_%H%M%S_%f")
        self.run_dir = self.output_root / f"clothoid_run_{run_name}"
        self.run_dir.mkdir(parents=True, exist_ok=False)
        self.frame_id = str(msg.header.frame_id)

        cumulative_s = 0.0
        previous_xy: tuple[float, float] | None = None
        for pose_stamped in msg.poses:
            pose = pose_stamped.pose
            x = float(pose.position.x)
            y = float(pose.position.y)
            yaw = self._yaw_from_quaternion(pose.orientation)
            if previous_xy is not None:
                cumulative_s += math.hypot(x - previous_xy[0], y - previous_xy[1])
            self.reference_rows.append(
                {"s_m": cumulative_s, "x_m": x, "y_m": y, "yaw_rad": yaw}
            )
            previous_xy = (x, y)

        # Keep a short pre-start buffer so the first measured pose is not lost
        # between the /start call and the first path/odometry callbacks.
        path_stamp = self._stamp_seconds(msg.header.stamp)
        self.odom_rows = [
            row
            for row in self.pre_roll
            if float(row["stamp_sec"]) >= path_stamp - 1.0
        ]
        self.recording = True
        self._write_reference_path()
        self._write_metadata()

        self.get_logger().info(
            f"Started recording {self.run_dir}. "
            f"Reference samples={len(self.reference_rows)}, frame={self.frame_id}"
        )

    def _on_steering(self, msg: Float64) -> None:
        angle_rad = float(msg.data)
        if not math.isfinite(angle_rad):
            return
        if self.recording and not self.finalized:
            stamp = self.get_clock().now().nanoseconds * 1e-9
            self.steering_rows.append({"stamp_sec": stamp, "steering_rad": angle_rad})

    def _write_steering(self) -> None:
        if self.run_dir is None:
            return
        path = self.run_dir / "steering.csv"
        fields = ("stamp_sec", "t_rel_s", "steering_rad", "steering_deg")
        first = self.first_stamp
        if first is None and self.odom_rows:
            first = float(self.odom_rows[0]["stamp_sec"])
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for row in self.steering_rows:
                angle = float(row["steering_rad"])
                stamp = float(row["stamp_sec"])
                writer.writerow({
                    "stamp_sec": stamp,
                    "t_rel_s": stamp - first if first is not None else 0.0,
                    "steering_rad": angle,
                    "steering_deg": math.degrees(angle),
                })

    def _on_metadata(self, msg: String) -> None:
        try:
            loaded = json.loads(msg.data)
            if isinstance(loaded, dict):
                self.metadata = loaded
                self._write_metadata()
        except (json.JSONDecodeError, TypeError) as exc:
            self.get_logger().error(f"Invalid controller run metadata: {exc}")

    def _on_status(self, msg: String) -> None:
        text = str(msg.data)
        lower = text.lower()
        is_terminal = (
            lower.startswith("stop:")
            or "reverse clothoid completed" in lower
            or "cancelled by operator" in lower
            or "did not settle" in lower
            or "maximum run time reached" in lower
        )
        if is_terminal and self.recording and not self.finalized:
            self.finalize(text)

    def _write_reference_path(self) -> None:
        if self.run_dir is None:
            return
        path = self.run_dir / "reference_path.csv"
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(
                handle, fieldnames=("s_m", "x_m", "y_m", "yaw_rad")
            )
            writer.writeheader()
            writer.writerows(self.reference_rows)

    def _write_metadata(self) -> None:
        if self.run_dir is None or self.metadata is None:
            return
        payload = dict(self.metadata)
        payload["recording"] = {
            "run_directory": str(self.run_dir),
            "reference_frame": self.frame_id,
            "odometry_topic": self.odom_topic,
            "reference_path_topic": self.path_topic,
            "status_topic": self.status_topic,
            "metadata_topic": self.metadata_topic,
        }
        with (self.run_dir / "parameters.json").open(
            "w", encoding="utf-8"
        ) as handle:
            json.dump(payload, handle, indent=2, ensure_ascii=False, allow_nan=False)
            handle.write("\n")

    def _write_odometry(self) -> None:
        if self.run_dir is None:
            return
        path = self.run_dir / "odometry.csv"
        if not self.odom_rows:
            self.get_logger().warning("No odometry samples were received during the run")
            return
        self.first_stamp = float(self.odom_rows[0]["stamp_sec"])
        fields = (
            "stamp_sec",
            "t_rel_s",
            "x_m",
            "y_m",
            "yaw_rad",
            "linear_x_mps",
            "linear_y_mps",
            "yaw_rate_rps",
            "frame_id",
        )
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            for row in self.odom_rows:
                output = dict(row)
                output["t_rel_s"] = float(row["stamp_sec"]) - self.first_stamp
                writer.writerow(output)

    def finalize(self, reason: str = "recorder shutdown") -> None:
        if self.finalized or self.run_dir is None:
            return
        self.finalized = True
        self.recording = False
        self._write_reference_path()
        self._write_odometry()
        self._write_steering()
        self._write_metadata()

        run_info = {
            "saved_at_utc": datetime.now(timezone.utc).isoformat(),
            "finish_reason": reason,
            "odometry_samples": len(self.odom_rows),
            "reference_samples": len(self.reference_rows),
            "steering_samples": len(self.steering_rows),
            "reference_frame": self.frame_id,
        }
        with (self.run_dir / "run_info.json").open(
            "w", encoding="utf-8"
        ) as handle:
            json.dump(run_info, handle, indent=2, ensure_ascii=False)
            handle.write("\n")

        try:
            from plot_clothoid_run import generate_plot

            plot_path = generate_plot(self.run_dir)
            self.get_logger().info(f"Run data and plot saved: {plot_path}")
        except ImportError as exc:
            self.get_logger().warning(
                "CSV/JSON data saved, but matplotlib is unavailable. "
                "Install it with 'sudo apt install python3-matplotlib' and run "
                f"plot_clothoid_run manually. Details: {exc}"
            )
        except Exception as exc:  # Keep raw data even if plotting fails.
            self.get_logger().error(
                f"CSV/JSON data saved, but plot generation failed: {exc}"
            )
        self.get_logger().info(f"Recorder finished: {self.run_dir} ({reason})")


def main(args=None) -> None:
    rclpy.init(args=args)
    node: ClothoidRunRecorder | None = None
    try:
        node = ClothoidRunRecorder()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.finalize("recorder interrupted or shut down")
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
