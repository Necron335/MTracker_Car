"""Launch MTracker in raw-servo mode with the reverse-clothoid controller.

The controller publishes CarRawCommand on /calibration/raw_command. Physical
speed is limited to 0.10 m/s by the driver's calibration_raw safety gate.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("mtrackercar")
    config_default = PathJoinSubstitution([share, "config", "mtrackercar.yaml"])

    args = [
        DeclareLaunchArgument(
            "config",
            default_value=config_default,
            description="MTracker driver YAML configuration",
        ),
        DeclareLaunchArgument(
            "start_driver",
            default_value="true",
            description="Start the serial hardware driver in this launch",
        ),
        DeclareLaunchArgument(
            "enable_motion",
            default_value="false",
            description="Allow physical motion after calling the start service",
        ),
        DeclareLaunchArgument("wheelbase", default_value="0.190"),
        DeclareLaunchArgument("delta_max_deg", default_value="14.9"),
        DeclareLaunchArgument("max_steering_angle_rad", default_value="0.26"),
        DeclareLaunchArgument("wheel_radius", default_value="0.033"),
        DeclareLaunchArgument("max_raw_speed_mps", default_value="0.10"),
        DeclareLaunchArgument("servo_positive_full_scale_rad", default_value="0.263"),
        DeclareLaunchArgument("servo_negative_full_scale_rad", default_value="0.3289"),
        DeclareLaunchArgument(
            "constant_speed_mps",
            default_value="0.05",
            description="Positive reverse speed magnitude in m/s",
        ),
        DeclareLaunchArgument("d0", default_value="0.40"),
        DeclareLaunchArgument("max_run_time_s", default_value="300.0"),
        DeclareLaunchArgument("cross_track_gain", default_value="0.20"),
        DeclareLaunchArgument("heading_gain", default_value="0.80"),
        DeclareLaunchArgument("steering_speed_softening_mps", default_value="0.08"),
        DeclareLaunchArgument("cross_track_deadband_m", default_value="0.004"),
        DeclareLaunchArgument("heading_deadband_deg", default_value="0.5"),
        DeclareLaunchArgument("max_steering_rate_deg_s", default_value="45.0"),
        DeclareLaunchArgument("require_serial_diagnostics", default_value="true"),
    ]

    driver = Node(
        package="mtrackercar",
        executable="mtrackercar_drv",
        name="mtrackercar",
        condition=IfCondition(LaunchConfiguration("start_driver")),
        parameters=[
            LaunchConfiguration("config"),
            {
                "command_source": "calibration_raw",
                "steering_mode": "raw",
                "wheel_radius": ParameterValue(
                    LaunchConfiguration("wheel_radius"), value_type=float
                ),
                "calibration_max_speed": ParameterValue(
                    LaunchConfiguration("max_raw_speed_mps"), value_type=float
                ),
                "wheel_base": ParameterValue(
                    LaunchConfiguration("wheelbase"), value_type=float
                ),
                "max_steering_angle": ParameterValue(
                    LaunchConfiguration("max_steering_angle_rad"), value_type=float
                ),
                # 20 Hz commands; the driver watchdog is configured to 0.20 s.
                "command_timeout": 0.20,
                "command_rate_hz": 100.0,
                "odometry_topic": "/wheel/odom",
                "odom_frame": "odom",
                "base_frame": "base_link",
            },
        ],
        output="screen",
    )

    controller = Node(
        package="mtrackercar",
        executable="clothoid_reverse_controller",
        name="clothoid_reverse_controller",
        parameters=[
            {
                "enable_motion": ParameterValue(
                    LaunchConfiguration("enable_motion"), value_type=bool
                ),
                "constant_speed_mps": ParameterValue(
                    LaunchConfiguration("constant_speed_mps"), value_type=float
                ),
                "wheel_radius": ParameterValue(
                    LaunchConfiguration("wheel_radius"), value_type=float
                ),
                "max_raw_speed_mps": ParameterValue(
                    LaunchConfiguration("max_raw_speed_mps"), value_type=float
                ),
                "max_steering_angle_rad": ParameterValue(
                    LaunchConfiguration("max_steering_angle_rad"), value_type=float
                ),
                "servo_positive_full_scale_rad": ParameterValue(
                    LaunchConfiguration("servo_positive_full_scale_rad"), value_type=float
                ),
                "servo_negative_full_scale_rad": ParameterValue(
                    LaunchConfiguration("servo_negative_full_scale_rad"), value_type=float
                ),
                "wheelbase": ParameterValue(
                    LaunchConfiguration("wheelbase"), value_type=float
                ),
                "delta_max_deg": ParameterValue(
                    LaunchConfiguration("delta_max_deg"), value_type=float
                ),
                "d0": ParameterValue(LaunchConfiguration("d0"), value_type=float),
                "max_run_time_s": ParameterValue(
                    LaunchConfiguration("max_run_time_s"), value_type=float
                ),
                "cross_track_gain": ParameterValue(
                    LaunchConfiguration("cross_track_gain"), value_type=float
                ),
                "heading_gain": ParameterValue(
                    LaunchConfiguration("heading_gain"), value_type=float
                ),
                "steering_speed_softening_mps": ParameterValue(
                    LaunchConfiguration("steering_speed_softening_mps"), value_type=float
                ),
                "cross_track_deadband_m": ParameterValue(
                    LaunchConfiguration("cross_track_deadband_m"), value_type=float
                ),
                "heading_deadband_deg": ParameterValue(
                    LaunchConfiguration("heading_deadband_deg"), value_type=float
                ),
                "max_steering_rate_deg_s": ParameterValue(
                    LaunchConfiguration("max_steering_rate_deg_s"), value_type=float
                ),
                "require_serial_diagnostics": ParameterValue(
                    LaunchConfiguration("require_serial_diagnostics"), value_type=bool
                ),
            }
        ],
        output="screen",
    )

    return LaunchDescription(args + [driver, controller])
