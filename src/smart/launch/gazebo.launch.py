#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import xacro


def generate_launch_description():
    # ================================================================
    # 패키지 경로
    # ================================================================
    smart_package = get_package_share_directory("smart")
    ros_gz_sim_package = get_package_share_directory("ros_gz_sim")

    # 예:
    # smart_package:
    # /home/dohyeon/ros2_ws/install/smart/share/smart
    #
    # model://smart/... 형식의 메시 경로를 Gazebo가 찾으려면
    # smart 패키지 상위 share 경로도 포함해야 합니다.
    smart_share_parent = os.path.dirname(smart_package)

    # ================================================================
    # 파일 경로
    # ================================================================
    robot_xacro_path = os.path.join(
        smart_package,
        "urdf",
        "smart_gazebo.urdf",
    )

    world_path = os.path.join(
        smart_package,
        "world",
        "depot.sdf",
    )

    controller_yaml_path = os.path.join(
        smart_package,
        "config",
        "gz_ros2_controllers.yaml",
    )

    # ================================================================
    # 필수 파일 검사
    # ================================================================
    required_files = {
        "Gazebo용 로봇 URDF/Xacro": robot_xacro_path,
        "Gazebo World": world_path,
        "Gazebo ros2_control 설정": controller_yaml_path,
    }

    for description, file_path in required_files.items():
        if not os.path.isfile(file_path):
            raise FileNotFoundError(
                f"{description} 파일을 찾을 수 없습니다.\n"
                f"확인 경로: {file_path}"
            )

    # ================================================================
    # URDF/Xacro 처리
    #
    # smart_gazebo.urdf.xacro 내부에서 다음 인수를 사용하는 경우:
    #
    # <xacro:arg
    #     name="controller_config"
    #     default="..."/>
    #
    # gz_ros2_controllers.yaml의 전체 경로가 전달됩니다.
    # ================================================================
    robot_description_xml = xacro.process_file(
        robot_xacro_path,
        mappings={
            "controller_config": controller_yaml_path,
        },
    ).toxml()

    robot_description_param = ParameterValue(
        robot_description_xml,
        value_type=str,
    )

    # ================================================================
    # Gazebo 리소스 검색 경로
    #
    # 다음 경로를 모두 검색하도록 설정합니다.
    #
    # model://smart/meshes/...
    # package://smart/meshes/...
    # ================================================================
    existing_resource_path = os.environ.get(
        "GZ_SIM_RESOURCE_PATH",
        "",
    )

    resource_paths = [
        smart_share_parent,
        smart_package,
        os.path.join(smart_package, "meshes"),
        os.path.join(smart_package, "meshes", "visual"),
        os.path.join(smart_package, "meshes", "collision"),
        os.path.join(smart_package, "world"),
    ]

    if existing_resource_path:
        resource_paths.append(existing_resource_path)

    # 중복 경로 제거
    unique_resource_paths = []

    for resource_path in resource_paths:
        if resource_path and resource_path not in unique_resource_paths:
            unique_resource_paths.append(resource_path)

    gz_sim_resource_path = os.pathsep.join(unique_resource_paths)

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=gz_sim_resource_path,
    )

    # ================================================================
    # Gazebo Sim 실행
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
            "gz_args": f"-r -v 4 {world_path}",
            "on_exit_shutdown": "true",
        }.items(),
    )

    # ================================================================
    # Gazebo Clock Bridge
    #
    # Gazebo /clock을 ROS 2 /clock으로 전달합니다.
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

    # ================================================================
    # Robot State Publisher
    # ================================================================
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_param,
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # Gazebo에 로봇 생성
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
            "0.05",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # Joint State Broadcaster
    # ================================================================
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_state_broadcaster",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # Dual Arm Controller
    #
    # 현재 URDF, SRDF 및 gz_ros2_controllers.yaml 기준:
    #
    # spine_joint                 1축
    # Left arm                   7축
    # Left hand               2축
    # Right arm                  7축
    # Right hand              2축
    #
    # 총 19축
    #
    # SRDF의 L_end_joint와 R_end_joint는 fixed joint이므로
    # ros2_control trajectory controller에는 포함하지 않습니다.
    # ================================================================
    dual_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_dual_arm_controller",
        output="screen",
        arguments=[
            "dual_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # 개별 팔 컨트롤러
    #
    # dual_arm_controller와 관절을 공유하므로 inactive로 로드합니다.
    # 필요할 때 controller_manager를 통해 전환할 수 있습니다.
    # ================================================================
    left_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_left_arm_controller",
        output="screen",
        arguments=[
            "left_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
            "--inactive",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    right_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_right_arm_controller",
        output="screen",
        arguments=[
            "right_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
            "--inactive",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # 개별 손 컨트롤러
    #
    # URDF에 정의된 실제 조인트:
    #
    # L_gripper_joint1
    # L_gripper_joint2
    # R_gripper_joint1
    # R_gripper_joint2
    #
    # dual_arm_controller와 관절을 공유하므로 inactive로 로드합니다.
    # ================================================================
    left_hand_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_left_hand_controller",
        output="screen",
        arguments=[
            "left_hand_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
            "--inactive",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    right_hand_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_right_hand_controller",
        output="screen",
        arguments=[
            "right_hand_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--service-call-timeout",
            "60",
            "--inactive",
        ],
        parameters=[
            {
                "use_sim_time": True,
            }
        ],
    )

    # ================================================================
    # 실행 순서
    #
    # 1. Gazebo 실행
    # 2. Robot State Publisher 실행
    # 3. Gazebo에 로봇 생성
    # 4. Joint State Broadcaster 활성화
    # 5. Dual Arm Controller 활성화
    # 6. 개별 팔/손 Controller inactive 로드
    # ================================================================

    # Gazebo가 초기화될 시간을 준 뒤 로봇 생성
    delayed_spawn_robot = TimerAction(
        period=3.0,
        actions=[
            spawn_robot,
        ],
    )

    # 로봇 생성 프로세스가 끝나면 joint_state_broadcaster 실행
    start_joint_state_broadcaster_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                joint_state_broadcaster_spawner,
            ],
        )
    )

    # joint_state_broadcaster가 활성화된 후 나머지 컨트롤러 로드
    start_controllers_after_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                dual_arm_controller_spawner,
                left_arm_controller_spawner,
                right_arm_controller_spawner,
                left_hand_controller_spawner,
                right_hand_controller_spawner,
            ],
        )
    )

    # robot_state_publisher가 비정상 종료되면 전체 launch 종료
    shutdown_on_robot_state_publisher_exit = RegisterEventHandler(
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
    # Launch Description
    # ================================================================
    return LaunchDescription(
        [
            set_gz_resource_path,

            gazebo,
            clock_bridge,
            robot_state_publisher,

            delayed_spawn_robot,

            start_joint_state_broadcaster_after_spawn,
            start_controllers_after_joint_state_broadcaster,

            shutdown_on_robot_state_publisher_exit,
        ]
    )
