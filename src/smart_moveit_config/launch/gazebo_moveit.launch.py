#!/usr/bin/env python3

import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml_file(file_path: str) -> dict:
    """YAML 파일을 Python dictionary로 읽습니다."""
    if not os.path.isfile(file_path):
        raise FileNotFoundError(
            f"YAML 파일을 찾을 수 없습니다: {file_path}"
        )

    with open(file_path, "r", encoding="utf-8") as yaml_file:
        data = yaml.safe_load(yaml_file)

    if data is None:
        return {}

    if not isinstance(data, dict):
        raise RuntimeError(
            f"YAML 최상위 구조가 dictionary가 아닙니다: {file_path}"
        )

    return data


def generate_launch_description():
    # ================================================================
    # 1. 패키지 경로
    # ================================================================
    smart_package = get_package_share_directory("smart")
    moveit_package = get_package_share_directory("smart_moveit_config")
    ros_gz_sim_package = get_package_share_directory("ros_gz_sim")

    gazebo_robot_path = os.path.join(
        smart_package,
        "urdf",
        "smart_gazebo.urdf",
    )

    default_world_path = os.path.join(
        smart_package,
        "world",
        "depot.sdf",
    )

    gazebo_controllers_path = os.path.join(
        smart_package,
        "config",
        "gz_ros2_controllers.yaml",
    )

    rviz_config_path = os.path.join(
        moveit_package,
        "config",
        "moveit.rviz",
    )

    moveit_controllers_path = os.path.join(
        moveit_package,
        "config",
        "moveit_controllers.yaml",
    )

    required_files = {
        "Gazebo용 URDF/Xacro": gazebo_robot_path,
        "Gazebo World": default_world_path,
        "gz_ros2_control 설정": gazebo_controllers_path,
        "RViz 설정": rviz_config_path,
        "MoveIt 컨트롤러 설정": moveit_controllers_path,
    }

    for description, required_file in required_files.items():
        if not os.path.isfile(required_file):
            raise FileNotFoundError(
                f"{description} 파일을 찾을 수 없습니다: {required_file}"
            )

    # ================================================================
    # 2. Gazebo 리소스 경로
    # ================================================================
    smart_share_parent = os.path.dirname(smart_package)

    existing_resource_path = os.environ.get(
        "GZ_SIM_RESOURCE_PATH",
        "",
    )

    resource_paths = [
        smart_share_parent,
        smart_package,
        os.path.join(smart_package, "meshes"),
        os.path.join(smart_package, "world"),
    ]

    if existing_resource_path:
        resource_paths.append(existing_resource_path)

    unique_resource_paths = []

    for resource_path in resource_paths:
        if resource_path and resource_path not in unique_resource_paths:
            unique_resource_paths.append(resource_path)

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.pathsep.join(unique_resource_paths),
    )

    # ================================================================
    # 3. Launch arguments
    # ================================================================
    world = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("use_rviz")

    declare_world = DeclareLaunchArgument(
        "world",
        default_value=default_world_path,
        description="Gazebo에서 사용할 SDF world 파일",
    )

    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="RViz 실행 여부",
    )

    # ================================================================
    # 4. MoveIt 설정
    #
    # smart_gazebo.urdf 내부의 다음 인수에
    # gz_ros2_controllers.yaml 경로를 전달합니다.
    #
    # <xacro:arg name="controller_config" .../>
    # ================================================================
    moveit_config = (
        MoveItConfigsBuilder(
            "smart",
            package_name="smart_moveit_config",
        )
        .robot_description(
            file_path=gazebo_robot_path,
            mappings={
                "controller_config": gazebo_controllers_path,
            },
        )
        .robot_description_semantic(
            file_path="config/smart.srdf",
        )
        .robot_description_kinematics(
            file_path="config/kinematics.yaml",
        )
        .joint_limits(
            file_path="config/joint_limits.yaml",
        )
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
        )
        .planning_pipelines(
            pipelines=[
                "ompl",
                "pilz_industrial_motion_planner",
            ],
            default_planning_pipeline="ompl",
        )
        .to_moveit_configs()
    )

    robot_description = moveit_config.robot_description

    moveit_controllers = load_yaml_file(
        moveit_controllers_path
    )

    # ================================================================
    # 5. Gazebo Sim
    # ================================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_package,
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={
            "gz_args": [
                "-r -v 3 ",
                world,
            ],
            "on_exit_shutdown": "true",
        }.items(),
    )

    # ================================================================
    # 6. Gazebo clock bridge
    # ================================================================
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # Four fingertip contact sensors (Gazebo -> ROS 2).
    # pick_a_b.py requires both contacts of a gripper before it stops closing.
    gripper_contact_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gripper_contact_bridge",
        output="screen",
        arguments=[
            "/smart/left_gripper/contact1"
            "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
            "/smart/left_gripper/contact2"
            "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
            "/smart/right_gripper/contact1"
            "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
            "/smart/right_gripper/contact2"
            "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts",
        ],
        parameters=[{"use_sim_time": True}],
    )

    # ================================================================
    # 7. Robot State Publisher
    # ================================================================
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {
                "use_sim_time": True,
            },
        ],
    )

    # ================================================================
    # 8. Gazebo에 로봇 생성
    # ================================================================
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_smart_robot",
        output="screen",
        arguments=[
            "-topic",
            "/robot_description",
            "-name",
            "smart",
            "-allow_renaming",
            "false",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.0",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # 9. Controller spawners
    #
    # 새 URDF 기준 구동 관절:
    #
    # dual_arm_controller:
    #   spine_joint                         1축
    #   양팔                               14축
    #   양쪽 gripper                       4축
    #   합계                               19축
    #
    # SRDF의 L_end_joint, R_end_joint는 fixed joint이므로
    # ros2_control trajectory controller에는 포함하지 않습니다.
    #
    # 개별 팔/그리퍼 컨트롤러는 dual_arm_controller와
    # command interface가 겹치므로 inactive로 로드합니다.
    # MoveIt에서는 실행하려는 그룹에 맞춰 컨트롤러를 전환해야 합니다.
    # ================================================================
    common_spawner_arguments = [
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "60",
        "--service-call-timeout",
        "60",
    ]

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="joint_state_broadcaster_spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            *common_spawner_arguments,
        ],
        parameters=[{"use_sim_time": True}],
    )

    dual_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="dual_arm_controller_spawner",
        output="screen",
        arguments=[
            "dual_arm_controller",
            *common_spawner_arguments,
        ],
        parameters=[{"use_sim_time": True}],
    )

    left_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="left_arm_controller_spawner",
        output="screen",
        arguments=[
            "left_arm_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    right_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="right_arm_controller_spawner",
        output="screen",
        arguments=[
            "right_arm_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    left_gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="left_gripper_controller_spawner",
        output="screen",
        arguments=[
            "left_gripper_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    right_gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="right_gripper_controller_spawner",
        output="screen",
        arguments=[
            "right_gripper_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    left_gripper_effort_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="left_gripper_effort_controller_spawner",
        output="screen",
        arguments=[
            "left_gripper_effort_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    right_gripper_effort_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="right_gripper_effort_controller_spawner",
        output="screen",
        arguments=[
            "right_gripper_effort_controller",
            *common_spawner_arguments,
            "--inactive",
        ],
        parameters=[{"use_sim_time": True}],
    )

    # ================================================================
    # 10. MoveIt move_group
    # ================================================================
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            moveit_controllers,
            {
                "use_sim_time": True,
                "moveit_manage_controllers": False,
            },
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            "info",
        ],
    )

    # ================================================================
    # 11. RViz
    # ================================================================
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=[
            "-d",
            rviz_config_path,
        ],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {
                "use_sim_time": True,
            },
        ],
    )

    # ================================================================
    # 12. 실행 순서
    #
    # create 프로세스 종료
    #   -> joint_state_broadcaster
    #   -> active/inactive controller 로드
    #
    # 컨트롤러 로드 시간을 확보한 뒤 move_group과 RViz를 실행합니다.
    # ================================================================
    spawn_robot_delayed = TimerAction(
        period=3.0,
        actions=[
            spawn_robot,
        ],
    )

    start_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                joint_state_broadcaster_spawner,
            ],
        )
    )

    start_controllers_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                dual_arm_controller_spawner,
                left_arm_controller_spawner,
                right_arm_controller_spawner,
                left_gripper_controller_spawner,
                right_gripper_controller_spawner,
                left_gripper_effort_controller_spawner,
                right_gripper_effort_controller_spawner,
            ],
        )
    )

    move_group_delayed = TimerAction(
        period=14.0,
        actions=[
            move_group,
        ],
    )

    rviz_delayed = TimerAction(
        period=17.0,
        actions=[
            rviz,
        ],
    )

    shutdown_on_rsp_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=robot_state_publisher,
            on_exit=[
                EmitEvent(
                    event=Shutdown(
                        reason="robot_state_publisher가 종료되었습니다."
                    )
                )
            ],
        )
    )

    # ================================================================
    # 13. LaunchDescription
    # ================================================================
    return LaunchDescription(
        [
            declare_world,
            declare_use_rviz,

            set_gz_resource_path,

            gazebo,
            clock_bridge,
            gripper_contact_bridge,
            robot_state_publisher,

            spawn_robot_delayed,
            start_jsb_after_spawn,
            start_controllers_after_jsb,

            move_group_delayed,
            rviz_delayed,

            shutdown_on_rsp_exit,
        ]
    )
