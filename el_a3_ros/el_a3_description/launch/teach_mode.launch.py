"""
EL-A3 teach mode launch file.

Starts the real robot hardware stack, publishes joint states/TF, loads the
zero_torque_controller, and activates it for drag teaching.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "can_interface",
            default_value="can0",
            description="CAN interface name (e.g., can0)",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "host_can_id",
            default_value="253",
            description="Host CAN ID (default 0xFD = 253)",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "wrist_motor_type",
            default_value="EL05",
            description="Wrist motor type for joints 4-7 (EL05 or RS05)",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz2",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_rt_sched",
            default_value="false",
            description="Launch ros2_control_node with SCHED_FIFO priority 50 (requires rt permissions)",
        )
    )

    can_interface = LaunchConfiguration("can_interface")
    host_can_id = LaunchConfiguration("host_can_id")
    wrist_motor_type = LaunchConfiguration("wrist_motor_type")
    use_rviz = LaunchConfiguration("use_rviz")
    use_rt_sched = LaunchConfiguration("use_rt_sched")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("el_a3_description"), "urdf", "el_a3.urdf.xacro"]
            ),
            " use_mock_hardware:=false",
            " can_interface:=",
            can_interface,
            " host_can_id:=",
            host_can_id,
            " wrist_motor_type:=",
            wrist_motor_type,
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    robot_controllers = PathJoinSubstitution(
        [FindPackageShare("el_a3_description"), "config", "el_a3_controllers.yaml"]
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("el_a3_description"), "config", "el_a3_view.rviz"]
    )

    rt_prefix = PythonExpression([
        "'chrt -f 50 ' if '", use_rt_sched, "' == 'true' else ''"
    ])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        prefix=rt_prefix,
        parameters=[robot_description, robot_controllers],
        output="both",
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(use_rviz),
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
    )

    zero_torque_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["zero_torque_controller", "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
    )

    delay_zero_torque_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[zero_torque_controller_spawner],
        )
    )

    nodes = [
        control_node,
        robot_state_pub_node,
        rviz_node,
        joint_state_broadcaster_spawner,
        delay_zero_torque_spawner,
    ]

    return LaunchDescription(declared_arguments + nodes)
