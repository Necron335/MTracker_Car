"""Launch MTracker raw driver and endpoint-based reverse double-clothoid tracker."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _float_argument(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _bool_argument(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _degrees_to_radians_argument(name):
    return ParameterValue(
        PythonExpression(["(", LaunchConfiguration(name), " * 0.017453292519943295)"]),
        value_type=float,
    )


def generate_launch_description():
    share = FindPackageShare("mtrackercar")
    default_config = PathJoinSubstitution([share, "config", "mtrackercar.yaml"])
    default_obstacles = PathJoinSubstitution(
        [share, "obstacles", LaunchConfiguration("obstacle_file")]
    )
    rviz_config = PathJoinSubstitution(
        [share, "rviz", "clothoid_obstacles.rviz"]
    )

    arguments = [
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument(
            "obstacle_file",
            default_value="example_recess.yaml",
            description="YAML obstacle map filename from the package obstacles directory",
        ),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("reset_odom_x", default_value="0.0"),
        DeclareLaunchArgument("reset_odom_y", default_value="0.0"),
        DeclareLaunchArgument(
            "initial_yaw_deg",
            default_value="0.0",
            description=(
                "Measured initial vehicle yaw relative to odom +X, in degrees; "
                "used for odometry reset and must match the physical heading"
            ),
        ),
        DeclareLaunchArgument(
            "parking_yaw_deg",
            default_value="180.0",
            description=(
                "Fixed desired vehicle heading parallel to the parking slot, "
                "relative to odom +X. Goal coordinates are expressed in this "
                "fixed parking frame, not in the measured vehicle frame."
            ),
        ),
        DeclareLaunchArgument("arc_ratio_search_min", default_value="1.00"),
        DeclareLaunchArgument("arc_ratio_search_max", default_value="3.00"),
        DeclareLaunchArgument("arc_ratio_search_step", default_value="0.25"),
        DeclareLaunchArgument("approach_search_max_m", default_value="3.00"),
        DeclareLaunchArgument("approach_search_step_m", default_value="0.10"),
        DeclareLaunchArgument("correction_radius_margin", default_value="1.05"),
        DeclareLaunchArgument(
            "gear_change_projection_backtrack_tolerance_m",
            default_value="0.06",
        ),
        DeclareLaunchArgument("collision_clearance_m", default_value="0.005"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("constant_speed_mps", default_value="0.05"),
        DeclareLaunchArgument("wheelbase", default_value="0.190"),
        DeclareLaunchArgument("wheel_radius", default_value="0.033"),
        DeclareLaunchArgument("delta_max_deg", default_value="14.9"),
        DeclareLaunchArgument("max_steering_rate_deg_s", default_value="45.0"),
        DeclareLaunchArgument("max_steering_angle_rad", default_value="0.26"),
        DeclareLaunchArgument("ds", default_value="0.01"),
        DeclareLaunchArgument(
            "goal_x",
            default_value="1.75",
            description=(
                "End point relative to the start in the fixed parking frame; "
                "+X points along the reverse direction of parking_yaw_deg"
            ),
        ),
        DeclareLaunchArgument(
            "goal_y",
            default_value="0.0",
            description=(
                "End point lateral offset in the fixed parking frame "
                "(+Y is left when looking along its +X axis)"
            ),
        ),
        DeclareLaunchArgument("correction_clothoid_speed_mps", default_value="0.05"),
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
            "x": _float_argument("reset_odom_x"),
            "y": _float_argument("reset_odom_y"),
            "theta": _degrees_to_radians_argument("initial_yaw_deg"),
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
                "max_steering_rate_deg_s": _float_argument("max_steering_rate_deg_s"),
                "max_steering_angle_rad": _float_argument("max_steering_angle_rad"),
                "ds": _float_argument("ds"),
                "goal_x": _float_argument("goal_x"),
                "goal_y": _float_argument("goal_y"),
                "initial_yaw_deg": _float_argument("initial_yaw_deg"),
                "parking_yaw_deg": _float_argument("parking_yaw_deg"),
                "correction_clothoid_speed_mps": _float_argument(
                    "correction_clothoid_speed_mps"
                ),
                "arcRatio": _float_argument("arcRatio"),
                "obstacle_file": default_obstacles,
                "arc_ratio_search_min": _float_argument("arc_ratio_search_min"),
                "arc_ratio_search_max": _float_argument("arc_ratio_search_max"),
                "arc_ratio_search_step": _float_argument("arc_ratio_search_step"),
                "approach_search_max_m": _float_argument("approach_search_max_m"),
                "approach_search_step_m": _float_argument("approach_search_step_m"),
                "correction_radius_margin": _float_argument("correction_radius_margin"),
                "gear_change_projection_backtrack_tolerance_m": _float_argument(
                    "gear_change_projection_backtrack_tolerance_m"
                ),
                "collision_clearance_m": _float_argument("collision_clearance_m"),
                "vehicle_length_m": 0.29,
                "vehicle_width_m": 0.22,
                "vehicle_rear_offset_m": 0.035,
                "collision_sample_step_m": 0.01,
            }
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="clothoid_obstacle_visualization",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription(
        arguments + [
            driver,
            odometry_reset,
            recorder,
            clothoid_controller,
            rviz,
        ]
    )
