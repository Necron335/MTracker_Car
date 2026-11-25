"""Launch the MTracker driver and reverse-clothoid controller.

Physical motion is disabled by default. Set enable_motion:=true only after
checking the workspace and completing the no-motion communication test.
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
        DeclareLaunchArgument("config", default_value=config_default,
                              description="MTracker driver YAML configuration"),
        DeclareLaunchArgument("start_driver", default_value="true",
                              description="Start the serial driver in this launch"),
        DeclareLaunchArgument("enable_motion", default_value="false",
                              description="Allow the start service to command physical motion"),
        DeclareLaunchArgument("wheelbase", default_value="0.190",
                              description="Effective bicycle wheelbase in metres"),
        DeclareLaunchArgument("delta_max_deg", default_value="14.9",
                              description="Virtual front wheel steering limit in degrees"),
        DeclareLaunchArgument("max_steering_angle_rad", default_value="0.26",
                              description="Driver steering clamp in radians; keep consistent with delta_max_deg"),
        DeclareLaunchArgument("d0", default_value="0.40",
                              description="Straight lead-in length required by Eq. (5), metres"),
        DeclareLaunchArgument("Vmax", default_value="0.25"),
        DeclareLaunchArgument("Vclothoid", default_value="0.08"),
        DeclareLaunchArgument("ac", default_value="0.15"),
        DeclareLaunchArgument("require_serial_diagnostics", default_value="true",
                              description="Set false only for simulator testing"),
    ]

    driver = Node(
        package="mtrackercar",
        executable="mtrackercar_drv",
        name="mtrackercar",
        condition=IfCondition(LaunchConfiguration("start_driver")),
        parameters=[
            LaunchConfiguration("config"),
            {
                "command_source": "steering_angle",
                "steering_mode": "angle",
                "wheel_base": ParameterValue(LaunchConfiguration("wheelbase"), value_type=float),
                "max_steering_angle": ParameterValue(
                    LaunchConfiguration("max_steering_angle_rad"), value_type=float),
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
        parameters=[{
            "enable_motion": ParameterValue(LaunchConfiguration("enable_motion"), value_type=bool),
            "wheelbase": ParameterValue(LaunchConfiguration("wheelbase"), value_type=float),
            "delta_max_deg": ParameterValue(LaunchConfiguration("delta_max_deg"), value_type=float),
            "d0": ParameterValue(LaunchConfiguration("d0"), value_type=float),
            "Vmax": ParameterValue(LaunchConfiguration("Vmax"), value_type=float),
            "Vclothoid": ParameterValue(LaunchConfiguration("Vclothoid"), value_type=float),
            "ac": ParameterValue(LaunchConfiguration("ac"), value_type=float),
            "require_serial_diagnostics": ParameterValue(
                LaunchConfiguration("require_serial_diagnostics"), value_type=bool),
        }],
        output="screen",
    )

    return LaunchDescription(args + [driver, controller])
