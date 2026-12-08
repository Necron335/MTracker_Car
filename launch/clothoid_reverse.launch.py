"""Launch MTracker raw driver and endpoint-based reverse double-clothoid tracker."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _float_argument(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _bool_argument(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def generate_launch_description():
    share = FindPackageShare("mtrackercar")
    default_config = PathJoinSubstitution([share, "config", "mtrackercar.yaml"])

    arguments = [
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("constant_speed_mps", default_value="0.05"),
        DeclareLaunchArgument("wheelbase", default_value="0.190"),
        DeclareLaunchArgument("wheel_radius", default_value="0.033"),
        DeclareLaunchArgument("delta_max_deg", default_value="14.9"),
        DeclareLaunchArgument("max_steering_angle_rad", default_value="0.26"),
        DeclareLaunchArgument("ds", default_value="0.01"),
        DeclareLaunchArgument("x0", default_value="0.0"),
        DeclareLaunchArgument("y0", default_value="0.0"),
        DeclareLaunchArgument("xf", default_value="2.5"),
        DeclareLaunchArgument("yf", default_value="2.0"),
        DeclareLaunchArgument("theta0", default_value="0.0"),
        DeclareLaunchArgument("arcRatio", default_value="1.0"),
    ]

    driver = Node(
        package="mtrackercar",
        executable="mtrackercar_drv",
        name="mtrackercar",
        output="screen",
        parameters=[
            LaunchConfiguration("config"),
            {
                # The clothoid controller publishes raw commands.  This must
                # remain exclusive to this launch and its one controller node.
                "command_source": "calibration_raw",
                "wheel_base": _float_argument("wheelbase"),
                "wheel_radius": _float_argument("wheel_radius"),
                "max_steering_angle": _float_argument("max_steering_angle_rad"),
            },
        ],
    )
    odometry_reset = Node(
        package="mtrackercar",
        executable="set_odometry_demo",
        name="set_odometry_demo",
        output="screen",
        parameters=[{
            "x": 0.0,
            "y": 0.0,
            "theta": 0.0,
        }],
    )
    recorder = Node(
        package='mtrackercar',
        executable='clothoid_run_recorder',
        name='clothoid_run_recorder',
        output='screen',
        parameters=[{
            'output_dir': '~/mtracker_runs',
            'topic_odometry': '/wheel/odom',
            'topic_reference_path': '/clothoid_reverse_controller/reference_path',
            'topic_status': '/clothoid_reverse_controller/status',
            'topic_metadata': '/clothoid_reverse_controller/run_metadata',
            'topic_steering': '/clothoid_reverse_controller/steering_angle_command',
        }],
    )

    clothoid_controller = Node(
        package="mtrackercar",
        executable="clothoid_reverse_controller",
        name="clothoid_reverse_controller",
        output="screen",
        parameters=[
            {
                "enable_motion": _bool_argument("enable_motion"),
                "constant_speed_mps": _float_argument("constant_speed_mps"),
                "wheelbase": _float_argument("wheelbase"),
                "wheel_radius": _float_argument("wheel_radius"),
                "delta_max_deg": _float_argument("delta_max_deg"),
                "max_steering_angle_rad": _float_argument("max_steering_angle_rad"),
                "ds": _float_argument("ds"),
                "x0": _float_argument("x0"),
                "y0": _float_argument("y0"),
                "xf": _float_argument("xf"),
                "yf": _float_argument("yf"),
                "theta0": _float_argument("theta0"),
                "arcRatio": _float_argument("arcRatio"),
            }
        ],
    )

    return LaunchDescription(
        arguments + [
            driver,
            odometry_reset,
            recorder,
            clothoid_controller,
        ]
    )
