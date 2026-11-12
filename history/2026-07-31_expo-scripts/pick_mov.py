#!/usr/bin/env python3

import math
import subprocess
import tempfile
import time

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
    RobotTrajectory,
)
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


# ============================================================
# 컨트롤러 및 MoveIt 설정
# ============================================================

CTRL_LEFT = "left_arm_controller"
CTRL_RIGHT = "right_arm_controller"
CTRL_DUAL = "dual_arm_controller"
CTRL_LEFT_GRIPPER = "left_gripper_controller"
CTRL_RIGHT_GRIPPER = "right_gripper_controller"
CTRL_LEFT_GRIPPER_EFFORT = "left_gripper_effort_controller"
CTRL_RIGHT_GRIPPER_EFFORT = "right_gripper_effort_controller"

DUAL_GROUP = "dual_arm"
LEFT_GROUP = "left_arm"
RIGHT_GROUP = "right_arm"

BASE_FRAME = "base_link"
LEFT_EE_LINK = "L_end_link"
RIGHT_EE_LINK = "R_end_link"

# Gazebo에서 base_link가 바닥에 안착한 뒤의 world 기준 원점입니다.
# launch의 spawn z=0.05는 초기 생성 높이일 뿐이며 물리 시작 후 모델이
# 바닥으로 내려가므로 TCP 좌표에 다시 더하면 안 됩니다.
SMART_WORLD_X = 0.0
SMART_WORLD_Y = 0.0
SMART_WORLD_Z = 0.0
GAZEBO_WORLD_NAME = "depot"

LEFT_ARM_JOINTS = [
    "L_shoulder_joint1",
    "L_shoulder_joint2",
    "L_elbow_joint",
    "L_arm_joint",
    "L_wrist_joint1",
    "L_wrist_joint2",
    "L_wrist_joint3",
]

RIGHT_ARM_JOINTS = [
    "R_shoulder_joint1",
    "R_shoulder_joint2",
    "R_elbow_joint",
    "R_arm_joint",
    "R_wrist_joint1",
    "R_wrist_joint2",
    "R_wrist_joint3",
]

# dual_arm_controller에 spine_joint가 포함되어 있다면 True로 유지합니다.
# 포함되어 있지 않다면 False로 변경하십시오.
DUAL_CONTROLLER_HAS_SPINE = True
SPINE_JOINT = "spine_joint"


# ============================================================
# 사용자 설정값
# 좌표 기준: base_link, 단위: m
# ============================================================

# 파지 목표: (X, Y, Z, 외부 프로그램의 Z축 회전각[deg])
# X/Y/Z는 base_link 기준 절대좌표입니다.
# 왼쪽은 외부 0도, 오른쪽은 외부 -180도가 강제 Yaw 기준입니다.
# 기준각에서 변한 방향과 반대 방향으로 Yaw를 보정합니다.
left_target = (0.20, -0.08, 0.755, 10.0)
right_target = (-0.15, -0.08, 0.755, -170.0)

# 두 팔 모두 같은 base_link 축을 기준으로 접근합니다.
APPROACH_AXIS = "z"       # "x", "y", "z"
APPROACH_DISTANCE = 0.07  # 최종 좌표에서 +축으로 떨어진 접근 거리 [m]

# 파지 후 조립 목표: b(왼쪽)와 a(오른쪽)의 중심 X 간격 [m]
ASSEMBLY_X_GAP = 0.100
# X축 조립에서 왼팔이 오른팔보다 더 이동할 거리 [m]
ASSEMBLY_LEFT_EXTRA_TRAVEL = 0.050
# 실제 MoveIt IK 탐색으로 확인한 조립 준비 자세입니다.
ASSEMBLY_SPINE_POSITION = 0.200
ASSEMBLY_LEFT_ABSOLUTE_X = 0.200
ASSEMBLY_RIGHT_ABSOLUTE_X = -0.150
ASSEMBLY_COMMON_Y = 0.000
ASSEMBLY_COMMON_Z = 0.800
ASSEMBLY_B_A_X_OFFSET = -0.100
RIGHT_RETREAT_X_DISTANCE = -0.150
LINEAR_MOVE_TIME_SCALE = 1.20
RIGHT_ATTENTION_MOVE_DURATION = 4.0
RIGHT_ATTENTION_SETTLE_TIME = 1.0
BOTH_ATTENTION_MOVE_DURATION = 8.0
LEFT_POST_PLACE_RETREAT_Z = 0.08
LEFT_POST_PLACE_SETTLE_TIME = 0.5
LEFT_ATTENTION_JOINT_POSITIONS = {
    "L_shoulder_joint1": 0.0,
    "L_shoulder_joint2": 1.308997,
    "L_elbow_joint": 0.0,
    "L_arm_joint": 1.745329,
    "L_wrist_joint1": 1.308997,
    "L_wrist_joint2": 0.0,
    "L_wrist_joint3": 1.570796,
}
RIGHT_ATTENTION_JOINT_POSITIONS = {
    "R_shoulder_joint1": 0.0,
    "R_shoulder_joint2": -1.308997,
    "R_elbow_joint": 0.0,
    "R_arm_joint": -1.745329,
    "R_wrist_joint1": -1.308997,
    "R_wrist_joint2": 0.0,
    "R_wrist_joint3": 1.570796,
}
LEFT_POST_ASSEMBLY_WORLD_YAW_ROTATION = math.pi / 2.0
LEFT_PLACE_TIME_SCALE = 2.0
# 회전 완료 후 왼손 TCP가 조립체를 내려놓을 위치입니다.
LEFT_PLACE_TARGET = (0.0, 0.0, 0.77)
ASSEMBLY_B_A_FIXED_TOPICS = {
    "attach": "/assembly/b_a_fixed_joint/attach",
    "detach": "/assembly/b_a_fixed_joint/detach",
}

WAIT_BEFORE_LINEAR = 1.0
WAIT_BEFORE_GRIP = 2.0
WAIT_AFTER_GRIP = 1.0

GRIPPER_CLOSE_POSITION = -0.015
# 닫는 중에는 feed-forward 힘을 사용하지 않고 PID로만 저속 접근합니다.
# 목표 도달 후 별도 hold goal에서만 아래 힘을 적용합니다.
GRIPPER_HOLD_EFFORT = -3.0
GRIPPER_HOLD_RAMP_DURATION = 0.3
GRIPPER_FORCE_RAMP_DURATION = 4.0
GRIPPER_FORCE_RAMP_WALL_TIMEOUT = 30.0
# 두 finger에 같은 목표를 보내 물체를 중앙으로 밀어 넣습니다.
# 접촉 충격은 줄이면서도 물체까지 너무 오래 걸리지 않도록 설정합니다.
GRIPPER_MOVE_DURATION = 2.0
GRIPPER_OPEN_DURATION = 2.0
GRIPPER_OPEN_WALL_TIMEOUT = 12.0
GRIPPER_DETACH_SETTLE_TIME = 0.5
GRIPPER_OPEN_POSITION = 0.000
GRIPPER_CONTACT_CONFIRM_TIME = 0.10
GRIPPER_CONTACT_FRESHNESS = 0.25
# trajectory 완료와 Gazebo contact 발행이 같은 시점에 발생할 때 action
# 결과가 먼저 처리되는 경합을 막기 위한 wall-clock 확인 시간입니다.
GRIPPER_FINAL_CONTACT_GRACE_TIME = 2.0
# 네 contact 센서가 각각 100 Hz로 발행하므로 spin_once를 한 번만
# 호출하면 joint_states/action 콜백 뒤에서 contact 콜백이 밀릴 수 있습니다.
GRIPPER_CALLBACK_DRAIN_COUNT = 32
# Gazebo의 real-time factor가 1보다 낮아도 wall-clock timeout이 먼저
# 발생하지 않도록 trajectory 시간과 별도로 충분한 접촉 대기 시간을 둡니다.
GRIPPER_CONTACT_TIMEOUT = 30.0

GRIPPER_CONTACT_TOPICS = {
    "left_1": (
        "/world/depot/model/smart/link/L_gripper_link1/"
        "sensor/L_gripper_contact1/contact"
    ),
    "left_2": (
        "/world/depot/model/smart/link/L_gripper_link2/"
        "sensor/L_gripper_contact2/contact"
    ),
    "right_1": (
        "/world/depot/model/smart/link/R_gripper_link1/"
        "sensor/R_gripper_contact1/contact"
    ),
    "right_2": (
        "/world/depot/model/smart/link/R_gripper_link2/"
        "sensor/R_gripper_contact2/contact"
    ),
}

GRIPPER_GZ_CONTACT_TOPICS = {
    "left_1": (
        "/world/depot/model/smart/link/L_gripper_link1/"
        "sensor/L_gripper_contact1/contact"
    ),
    "left_2": (
        "/world/depot/model/smart/link/L_gripper_link2/"
        "sensor/L_gripper_contact2/contact"
    ),
    "right_1": (
        "/world/depot/model/smart/link/R_gripper_link1/"
        "sensor/R_gripper_contact1/contact"
    ),
    "right_2": (
        "/world/depot/model/smart/link/R_gripper_link2/"
        "sensor/R_gripper_contact2/contact"
    ),
}

GRIPPER_CONTACT_TARGET_MODELS = {
    "left_1": "b_cylinder",
    "left_2": "b_cylinder",
    "right_1": "a_cylinder",
    "right_2": "a_cylinder",
}

GRIPPER_FIXED_JOINT_TOPICS = {
    CTRL_LEFT_GRIPPER: {
        "attach": "/smart/left_gripper/fixed_joint/attach",
        "detach": "/smart/left_gripper/fixed_joint/detach",
        "ee_link": LEFT_EE_LINK,
        "model": "b_cylinder",
    },
    CTRL_RIGHT_GRIPPER: {
        "attach": "/smart/right_gripper/fixed_joint/attach",
        "detach": "/smart/right_gripper/fixed_joint/detach",
        "ee_link": RIGHT_EE_LINK,
        "model": "a_cylinder",
    },
}
GZ_TOPIC_COMMAND_TIMEOUT = 3.0

CARTESIAN_STEPS = 15
CARTESIAN_MAX_STEP = 0.005
CARTESIAN_VELOCITY_SCALE = 0.2
CARTESIAN_ACCELERATION_SCALE = 0.2
PILZ_PIPELINE_ID = "pilz_industrial_motion_planner"
PILZ_LINEAR_PLANNER_ID = "LIN"
PILZ_PLANNING_TIME = 5.0
PILZ_LINEAR_VELOCITY_SCALE = 0.1
PILZ_LINEAR_ACCELERATION_SCALE = 0.02
SPINE_LOCK_TOLERANCE = 0.0001
LINEAR_TARGET_POSITION_TOLERANCE = 0.001  # 1 mm
LEFT_ELBOW_LOWER_LIMIT = -1.047
LEFT_ELBOW_UPPER_LIMIT = 1.047
START_STATE_CLAMP_EPSILON = 1.0e-6

# dual_arm_controller 직접 실행 설정
TRAJECTORY_GOAL_TIMEOUT = 5.0
TRAJECTORY_RESULT_MARGIN = 15.0
TRAJECTORY_START_DELAY = 0.10

# 양쪽 Cartesian 경로가 모두 이 비율 이상일 때만 실행합니다.
# 안전을 위해 기본값은 완전 경로에 가까운 0.95입니다.
MIN_CARTESIAN_FRACTION = 0.95

# MoveGroup 목표 허용오차
POSITION_BOX_SIZE = 0.01
ORIENTATION_TOLERANCE = 0.005

# 왼팔 End-Effector 강제 RPY [rad]
LEFT_ROLL = math.pi / 2
LEFT_PITCH = 0.0
LEFT_YAW = -math.pi / 2

# 오른팔 End-Effector 강제 RPY [rad]
RIGHT_ROLL = -math.pi / 2
RIGHT_PITCH = 0.0
RIGHT_YAW = -math.pi / 2


def rpy_to_quaternion(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quaternion_multiply(lhs, rhs):
    """Hamilton product: lhs 회전을 월드 기준으로 rhs에 적용합니다."""
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def quaternion_conjugate(quaternion):
    """단위 quaternion의 역회전을 반환합니다."""
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def quaternion_normalize(quaternion):
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm <= 1.0e-12:
        raise ValueError("길이가 0인 quaternion은 정규화할 수 없습니다.")
    return tuple(value / norm for value in quaternion)


def duration_to_seconds(duration):
    return float(duration.sec) + float(duration.nanosec) * 1.0e-9


def seconds_to_duration(seconds):
    seconds = max(0.0, float(seconds))
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1.0e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return DurationMsg(sec=sec, nanosec=nanosec)


class DualArmSynchronizedPlanner(Node):
    def __init__(self):
        super().__init__("dual_arm_synchronized_planner")

        self.base_frame = BASE_FRAME
        self.contact_bridge_process = None
        self.latest_joint_positions = {}
        self.gripper_contacts = {
            name: False for name in GRIPPER_CONTACT_TOPICS
        }
        self.gripper_contact_update_times = {
            name: None for name in GRIPPER_CONTACT_TOPICS
        }

        self.joint_state_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_callback,
            20,
        )

        self.gripper_contact_subscriptions = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
        )
        self.dual_trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{CTRL_DUAL}/follow_joint_trajectory",
        )

        self.cartesian_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
        )
        self.cm_ns = "/controller_manager"
        self.list_controller_client = self.create_client(
            ListControllers,
            f"{self.cm_ns}/list_controllers",
        )
        self.switch_controller_client = self.create_client(
            SwitchController,
            f"{self.cm_ns}/switch_controller",
        )

        self.gripper_clients = {
            CTRL_LEFT_GRIPPER: ActionClient(
                self,
                FollowJointTrajectory,
                f"/{CTRL_LEFT_GRIPPER}/follow_joint_trajectory",
            ),
            CTRL_RIGHT_GRIPPER: ActionClient(
                self,
                FollowJointTrajectory,
                f"/{CTRL_RIGHT_GRIPPER}/follow_joint_trajectory",
            ),
        }

        self.gripper_effort_publishers = {
            CTRL_LEFT_GRIPPER_EFFORT: self.create_publisher(
                Float64MultiArray,
                f"/{CTRL_LEFT_GRIPPER_EFFORT}/commands",
                10,
            ),
            CTRL_RIGHT_GRIPPER_EFFORT: self.create_publisher(
                Float64MultiArray,
                f"/{CTRL_RIGHT_GRIPPER_EFFORT}/commands",
                10,
            ),
        }

        self._wait_for_interfaces()
        if not self._set_all_fixed_joints("detach"):
            self.get_logger().warn(
                "fixed joint 초기화에 실패했습니다. Gazebo 플러그인과 "
                "모델 이름을 확인하십시오."
            )
        if not self._publish_b_a_fixed_joint_command("detach"):
            self.get_logger().warn(
                "B-A 조립 fixed joint 초기 detach에 실패했습니다."
            )

    def _start_contact_bridge(self):
        """이 프로세스 전용 Gazebo→ROS contact 브리지를 시작합니다."""
        command = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
        ]
        for contact_name, gz_topic in GRIPPER_GZ_CONTACT_TOPICS.items():
            command.append(
                gz_topic
                + "@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"
            )

        # Gazebo의 scoped topic을 ROS에서도 같은 이름으로 사용합니다.
        # 긴 topic을 /smart/...로 remap하면 parameter_bridge와 rclpy가
        # 서로 다른 endpoint를 잡는 환경이 있어 실제 contact가 유실될
        # 수 있으므로, 센서가 발행하는 원본 이름을 직접 구독합니다.
        command.extend(["--ros-args", "-r", "__node:=pick_contact_bridge"])

        try:
            self.contact_bridge_process = subprocess.Popen(command)
        except OSError as error:
            raise RuntimeError(
                f"contact parameter_bridge 시작 실패: {error}"
            ) from error

        time.sleep(1.0)
        return_code = self.contact_bridge_process.poll()
        if return_code is not None:
            raise RuntimeError(
                "contact parameter_bridge가 시작 직후 종료되었습니다: "
                f"returncode={return_code}"
            )
        self.get_logger().info(
            "전용 gripper contact 브리지 시작 완료: scoped Gazebo → ROS"
        )

    def shutdown_contact_bridge(self):
        process = self.contact_bridge_process
        if process is None or process.poll() is not None:
            return
        process.terminate()
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=1.0)

    def _verify_grasp_models_exist(self):
        """파지 전에 두 실린더가 Gazebo 물리 월드에 있는지 확인합니다."""
        try:
            result = subprocess.run(
                ["gz", "model", "--list"],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=6.0,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(
                f"Gazebo 모델 목록 확인 실패: {error}"
            )
            return False

        output = result.stdout + result.stderr
        if result.returncode != 0:
            self.get_logger().error(
                "Gazebo 모델 목록 요청 실패: " + output.strip()
            )
            return False

        missing = [
            model_name
            for model_name in ("a_cylinder", "b_cylinder")
            if f"- {model_name}" not in output
        ]
        if missing:
            self.get_logger().error(
                "파지할 Gazebo 물리 모델이 없습니다: "
                + ", ".join(missing)
                + ". cy_spwan.py로 실린더를 다시 생성한 뒤 실행하십시오."
            )
            return False

        self.get_logger().info(
            "Gazebo 파지 모델 확인 완료: a_cylinder, b_cylinder"
        )
        return True

    def _publish_fixed_joint_command(self, controller_name, command):
        """Gazebo DetachableJoint에 attach 또는 detach 명령을 보냅니다."""
        topic = GRIPPER_FIXED_JOINT_TOPICS[controller_name][command]
        try:
            result = subprocess.run(
                [
                    "gz",
                    "topic",
                    "-t",
                    topic,
                    "-m",
                    "gz.msgs.Empty",
                    "-p",
                    "",
                ],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=GZ_TOPIC_COMMAND_TIMEOUT,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(
                f"fixed joint {command} 명령 실행 실패 ({topic}): {error}"
            )
            return False

        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            self.get_logger().error(
                f"fixed joint {command} 발행 실패 ({topic}): {detail}"
            )
            return False

        self.get_logger().info(
            f"fixed joint {command} 명령 발행: {topic}"
        )
        return True

    def _set_all_fixed_joints(self, command):
        results = [
            self._publish_fixed_joint_command(controller_name, command)
            for controller_name in GRIPPER_FIXED_JOINT_TOPICS
        ]
        return all(results)

    def _publish_b_a_fixed_joint_command(self, command):
        topic = ASSEMBLY_B_A_FIXED_TOPICS[command]
        try:
            result = subprocess.run(
                [
                    "gz", "topic", "-t", topic,
                    "-m", "gz.msgs.Empty", "-p", "",
                ],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=GZ_TOPIC_COMMAND_TIMEOUT,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(
                f"B-A fixed joint {command} 실패: {error}"
            )
            return False
        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            self.get_logger().error(
                f"B-A fixed joint {command} 발행 실패: {detail}"
            )
            return False
        self.get_logger().info(
            f"B-A fixed joint {command} 명령 발행: {topic}"
        )
        return True

    def _snap_a_relative_to_b(self):
        """A 원점을 B 원점 기준 월드 X -0.100 m에 맞춥니다."""
        b_pose = self.lookup_current_pose(LEFT_EE_LINK)
        if b_pose is None:
            return False
        world_x = SMART_WORLD_X + b_pose.position.x + ASSEMBLY_B_A_X_OFFSET
        world_y = SMART_WORLD_Y + b_pose.position.y
        world_z = SMART_WORLD_Z + b_pose.position.z
        quaternion = rpy_to_quaternion(0.0, 0.0, -math.pi / 2.0)
        request = (
            f'name: "a_cylinder" '
            f'position {{ x: {world_x:.12g} y: {world_y:.12g} '
            f'z: {world_z:.12g} }} '
            f'orientation {{ x: {quaternion[0]:.12g} '
            f'y: {quaternion[1]:.12g} z: {quaternion[2]:.12g} '
            f'w: {quaternion[3]:.12g} }}'
        )
        service = f"/world/{GAZEBO_WORLD_NAME}/set_pose"
        try:
            result = subprocess.run(
                [
                    "gz", "service", "-s", service,
                    "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", str(int(GZ_TOPIC_COMMAND_TIMEOUT * 1000.0)),
                    "--req", request,
                ],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=GZ_TOPIC_COMMAND_TIMEOUT + 1.0,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(f"A 조립 pose 설정 실패: {error}")
            return False
        output = (result.stdout + result.stderr).strip()
        if result.returncode != 0 or "data: true" not in output.lower():
            self.get_logger().error(f"A 조립 pose 설정 실패: {output}")
            return False
        self.get_logger().info(
            "A 스냅 완료: B 기준 (x=-0.100, y=0, z=0), "
            "world yaw=-pi/2"
        )
        return True

    def _set_model_pose_at_end_link(self, controller_name):
        """물체를 end-link 위치와 현재 그리퍼 회전에 맞춰 스냅합니다."""
        definition = GRIPPER_FIXED_JOINT_TOPICS[controller_name]
        ee_pose = self.lookup_current_pose(definition["ee_link"])
        if ee_pose is None:
            return False

        world_x = SMART_WORLD_X + ee_pose.position.x
        world_y = SMART_WORLD_Y + ee_pose.position.y
        world_z = SMART_WORLD_Z + ee_pose.position.z
        # 기준 파지 자세에서의 end-link -> cylinder 상대 회전을 유지합니다.
        # 따라서 target의 회전각으로 TCP가 회전해도 cylinder 자세가 world
        # 절대 RPY로 되돌아가지 않고 그리퍼와 함께 회전합니다.
        nominal_ee_rpy = (
            (LEFT_ROLL, LEFT_PITCH, LEFT_YAW)
            if controller_name == CTRL_LEFT_GRIPPER
            else (RIGHT_ROLL, RIGHT_PITCH, RIGHT_YAW)
        )
        nominal_ee_quaternion = rpy_to_quaternion(*nominal_ee_rpy)
        nominal_model_quaternion = rpy_to_quaternion(
            0.0, 0.0, -math.pi / 2.0
        )
        ee_to_model_quaternion = quaternion_multiply(
            quaternion_conjugate(nominal_ee_quaternion),
            nominal_model_quaternion,
        )
        current_ee_quaternion = quaternion_normalize((
            ee_pose.orientation.x,
            ee_pose.orientation.y,
            ee_pose.orientation.z,
            ee_pose.orientation.w,
        ))
        quaternion = quaternion_normalize(quaternion_multiply(
            current_ee_quaternion,
            ee_to_model_quaternion,
        ))
        request = (
            f'name: "{definition["model"]}" '
            f'position {{ x: {world_x:.12g} y: {world_y:.12g} '
            f'z: {world_z:.12g} }} '
            f'orientation {{ x: {quaternion[0]:.12g} '
            f'y: {quaternion[1]:.12g} z: {quaternion[2]:.12g} '
            f'w: {quaternion[3]:.12g} }}'
        )
        service = f"/world/{GAZEBO_WORLD_NAME}/set_pose"

        try:
            result = subprocess.run(
                [
                    "gz",
                    "service",
                    "-s",
                    service,
                    "--reqtype",
                    "gz.msgs.Pose",
                    "--reptype",
                    "gz.msgs.Boolean",
                    "--timeout",
                    str(int(GZ_TOPIC_COMMAND_TIMEOUT * 1000.0)),
                    "--req",
                    request,
                ],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=GZ_TOPIC_COMMAND_TIMEOUT + 1.0,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(
                f"{definition['model']} pose 설정 실패: {error}"
            )
            return False

        output = (result.stdout + result.stderr).strip()
        if result.returncode != 0 or "data: true" not in output.lower():
            self.get_logger().error(
                f"{definition['model']} pose 설정 서비스 실패: {output}"
            )
            return False

        self.get_logger().info(
            f"{definition['model']} 스냅 완료: "
            f"{definition['ee_link']} 위치와 현재 회전에 대한 상대 자세 유지"
        )
        return True

    def _snap_and_attach_fixed_joint(self, controller_name):
        if not self._publish_fixed_joint_command(controller_name, "detach"):
            return False
        if not self._set_model_pose_at_end_link(controller_name):
            return False
        return self._publish_fixed_joint_command(controller_name, "attach")

    def _joint_state_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.latest_joint_positions[name] = float(position)

    def _contact_callback(self, contact_name, msg):
        target_model = GRIPPER_CONTACT_TARGET_MODELS[contact_name]
        self.gripper_contacts[contact_name] = any(
            target_model in contact.collision1.name
            or target_model in contact.collision2.name
            for contact in msg.contacts
        )
        self.gripper_contact_update_times[contact_name] = time.monotonic()

    def _spin_gripper_callbacks(self):
        """파지 중 밀려 있는 contact/action 콜백을 한 주기마다 처리합니다."""
        rclpy.spin_once(self, timeout_sec=0.01)
        for _ in range(GRIPPER_CALLBACK_DRAIN_COUNT - 1):
            rclpy.spin_once(self, timeout_sec=0.0)

    def _probe_gazebo_contacts(self, contact_names):
        """ROS 브리지가 놓친 경우 Gazebo 원본 contact를 직접 확인합니다."""
        detected = set()
        for contact_name in contact_names:
            topic = GRIPPER_GZ_CONTACT_TOPICS[contact_name]
            target_model = GRIPPER_CONTACT_TARGET_MODELS[contact_name]
            try:
                result = subprocess.run(
                    ["gz", "topic", "-e", "-t", topic, "-n", "1"],
                    text=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    check=False,
                    timeout=2.0,
                )
            except (OSError, subprocess.TimeoutExpired):
                continue

            if (
                result.returncode == 0
                and "contact {" in result.stdout
                and target_model in result.stdout
            ):
                detected.add(contact_name)
                self.gripper_contacts[contact_name] = True
                self.gripper_contact_update_times[
                    contact_name
                ] = time.monotonic()

        return detected

    def _start_gazebo_contact_watchers(self):
        """닫는 동안 최초 Gazebo contact를 놓치지 않도록 대기합니다."""
        watchers = {}
        for contact_name, topic in GRIPPER_GZ_CONTACT_TOPICS.items():
            output_file = tempfile.TemporaryFile(mode="w+")
            try:
                process = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", topic, "-n", "1"],
                    stdout=output_file,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
            except OSError:
                output_file.close()
                continue
            watchers[contact_name] = (process, output_file)
        return watchers

    def _poll_gazebo_contact_watchers(self, watchers):
        detected = set()
        for contact_name, watcher in list(watchers.items()):
            process, output_file = watcher
            if process.poll() is None:
                continue
            output_file.seek(0)
            output = output_file.read()
            output_file.close()
            del watchers[contact_name]
            target_model = GRIPPER_CONTACT_TARGET_MODELS[contact_name]
            if (
                process.returncode == 0
                and "contact {" in output
                and target_model in output
            ):
                detected.add(contact_name)
        return detected

    def _stop_gazebo_contact_watchers(self, watchers):
        for process, output_file in watchers.values():
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.0)
            output_file.close()
        watchers.clear()

    def _both_contacts_are_fresh(self, contact_names, now):
        for name in contact_names:
            update_time = self.gripper_contact_update_times[name]
            if update_time is None:
                return False
            if now - update_time > GRIPPER_CONTACT_FRESHNESS:
                return False
            if not self.gripper_contacts[name]:
                return False
        return True

    def _wait_for_interfaces(self):
        self.get_logger().info("MoveGroup 액션 서버 연결 대기 중...")
        while not self.move_group_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /move_action 준비 대기")

        self.get_logger().info("ExecuteTrajectory 액션 서버 연결 대기 중...")
        while not self.execute_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info("... /execute_trajectory 준비 대기")

        self.get_logger().info(
            f"{CTRL_DUAL} FollowJointTrajectory 액션 서버 연결 대기 중..."
        )
        while not self.dual_trajectory_client.wait_for_server(
            timeout_sec=1.0
        ):
            self.get_logger().info(
                f"... /{CTRL_DUAL}/follow_joint_trajectory 준비 대기"
            )

        while not self.cartesian_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("... /compute_cartesian_path 준비 대기")
        for client, service_name in (
            (self.list_controller_client, "list_controllers"),
            (self.switch_controller_client, "switch_controller"),
        ):
            while not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    f"... {self.cm_ns}/{service_name} 준비 대기"
                )

        self.get_logger().info("필요한 MoveIt 및 controller_manager 연결 완료")

    def _list_controllers(self):
        future = self.list_controller_client.call_async(
            ListControllers.Request()
        )
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _controller_states(self):
        response = self._list_controllers()
        if response is None:
            return {}
        return {
            controller.name: controller.state.lower()
            for controller in response.controller
        }

    def _switch_controllers(self, activate, deactivate, timeout=10.0):
        request = SwitchController.Request()
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = getattr(SwitchController.Request, "STRICT", 2)
        request.activate_asap = False
        request.timeout = seconds_to_duration(timeout)

        self.get_logger().info(
            f"컨트롤러 전환: activate={activate}, deactivate={deactivate}"
        )

        future = self.switch_controller_client.call_async(request)
        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=timeout + 2.0,
        )

        if not future.done() or future.result() is None:
            self.get_logger().error("컨트롤러 전환 응답 없음")
            return False

        response = future.result()
        if hasattr(response, "ok"):
            return bool(response.ok)
        if hasattr(response, "success"):
            return bool(response.success)
        return True

    def activate_dual_arm_and_grippers(self):
        required = [
            CTRL_DUAL,
            CTRL_LEFT_GRIPPER,
            CTRL_RIGHT_GRIPPER,
        ]
        states = self._controller_states()

        missing = [name for name in required if name not in states]
        if missing:
            self.get_logger().error(
                f"controller_manager에 로드되지 않은 컨트롤러: {missing}"
            )
            return False

        deactivate = [
            name
            for name in (
                CTRL_LEFT,
                CTRL_RIGHT,
                CTRL_LEFT_GRIPPER_EFFORT,
                CTRL_RIGHT_GRIPPER_EFFORT,
            )
            if states.get(name) == "active"
        ]
        activate = [
            name
            for name in required
            if states.get(name) != "active"
        ]

        if activate or deactivate:
            if not self._switch_controllers(activate, deactivate):
                # 공유 command interface 원자적 전환이 실패하면 2단계로 재시도
                if deactivate and not self._switch_controllers([], deactivate):
                    return False
                states = self._controller_states()
                activate = [
                    name for name in required
                    if states.get(name) != "active"
                ]
                if activate and not self._switch_controllers(activate, []):
                    return False

        deadline = time.monotonic() + 8.0
        while rclpy.ok() and time.monotonic() < deadline:
            states = self._controller_states()
            if (
                all(states.get(name) == "active" for name in required)
                and states.get(CTRL_LEFT) != "active"
                and states.get(CTRL_RIGHT) != "active"
                and states.get(CTRL_LEFT_GRIPPER_EFFORT) != "active"
                and states.get(CTRL_RIGHT_GRIPPER_EFFORT) != "active"
            ):
                self.get_logger().info(
                    "dual_arm_controller와 양쪽 그리퍼 컨트롤러 활성화 완료"
                )
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.1)

        self.get_logger().error(f"컨트롤러 상태 확인 실패: {states}")
        return False

    def _axis_vector(self, axis):
        vectors = {
            "x": (1.0, 0.0, 0.0),
            "y": (0.0, 1.0, 0.0),
            "z": (0.0, 0.0, 1.0),
        }
        vector = vectors.get(str(axis).strip().lower())
        if vector is None:
            self.get_logger().error("APPROACH_AXIS는 x, y, z 중 하나여야 합니다.")
        return vector

    def lookup_current_pose(self, ee_link, timeout_sec=5.0):
        deadline = time.monotonic() + timeout_sec

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    ee_link,
                    rclpy.time.Time(),
                )
                pose = Pose()
                pose.position.x = transform.transform.translation.x
                pose.position.y = transform.transform.translation.y
                pose.position.z = transform.transform.translation.z
                pose.orientation = transform.transform.rotation
                return pose
            except Exception:
                pass

        self.get_logger().error(
            f"현재 Pose 조회 실패: {self.base_frame} -> {ee_link}"
        )
        return None

    def _make_pose(self, xyz, quaternion):
        pose = Pose()
        pose.position.x = float(xyz[0])
        pose.position.y = float(xyz[1])
        pose.position.z = float(xyz[2])
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose

    def _append_pose_constraints(
        self,
        constraints,
        ee_link,
        pose,
        box_size=POSITION_BOX_SIZE,
        orientation_tolerance=ORIENTATION_TOLERANCE,
    ):
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = self.base_frame
        position_constraint.link_name = ee_link

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [box_size, box_size, box_size]
        position_constraint.constraint_region.primitives = [box]
        position_constraint.constraint_region.primitive_poses = [pose]
        position_constraint.weight = 1.0

        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = self.base_frame
        orientation_constraint.link_name = ee_link
        orientation_constraint.orientation = pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = orientation_tolerance
        orientation_constraint.absolute_y_axis_tolerance = orientation_tolerance
        orientation_constraint.absolute_z_axis_tolerance = orientation_tolerance
        orientation_constraint.weight = 1.0

        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)

    def move_both_to_approach_poses(
        self,
        left_pose,
        right_pose,
        spine_target=None,
    ):
        """
        하나의 dual_arm MoveGroup 요청에 양쪽 Pose 제약을 함께 넣습니다.
        따라서 왼팔과 오른팔 접근 IK/계획/실행이 한 번에 수행됩니다.
        """
        goal = MoveGroup.Goal()
        request: MotionPlanRequest = goal.request
        request.group_name = DUAL_GROUP
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnectkConfigDefault"
        request.num_planning_attempts = 20
        request.allowed_planning_time = 15.0
        request.max_velocity_scaling_factor = 1.0
        request.max_acceleration_scaling_factor = 1.0
        request.start_state.is_diff = True

        constraints = Constraints()
        constraints.name = "left_and_right_pose_targets"
        self._append_pose_constraints(
            constraints,
            LEFT_EE_LINK,
            left_pose,
        )
        self._append_pose_constraints(
            constraints,
            RIGHT_EE_LINK,
            right_pose,
        )
        if spine_target is not None:
            spine_constraint = JointConstraint()
            spine_constraint.joint_name = SPINE_JOINT
            spine_constraint.position = float(spine_target)
            spine_constraint.tolerance_above = 0.001
            spine_constraint.tolerance_below = 0.001
            spine_constraint.weight = 1.0
            constraints.joint_constraints.append(spine_constraint)
        request.goal_constraints = [constraints]

        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(
            "양팔 동시 접근 IK 요청: "
            f"left=({left_pose.position.x:.4f}, "
            f"{left_pose.position.y:.4f}, {left_pose.position.z:.4f}), "
            f"right=({right_pose.position.x:.4f}, "
            f"{right_pose.position.y:.4f}, {right_pose.position.z:.4f})"
        )

        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("양팔 동시 접근 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()

        if wrapped_result is None:
            self.get_logger().error("양팔 접근 실행 결과가 없습니다.")
            return False

        error_code = wrapped_result.result.error_code.val
        if error_code != 1:
            self.get_logger().error(
                f"양팔 동시 접근 IK/실행 실패: error_code={error_code}"
            )
            return False

        self.get_logger().info("양팔 동시 접근 IK 및 실행 성공")
        return True

    def move_left_to_pose_holding_right(self, left_pose):
        """왼팔만 계획하고 spine과 오른팔은 현재 관절각으로 유지합니다."""
        required_joints = [SPINE_JOINT, "L_elbow_joint"] + RIGHT_ARM_JOINTS
        missing_joints = [
            name for name in required_joints
            if name not in self.latest_joint_positions
        ]
        if missing_joints:
            self.get_logger().error(
                "왼팔 단독 계획에 필요한 현재 관절값이 없습니다: "
                f"{missing_joints}"
            )
            return False

        goal = MoveGroup.Goal()
        request: MotionPlanRequest = goal.request
        request.group_name = LEFT_GROUP
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnectkConfigDefault"
        request.num_planning_attempts = 20
        request.allowed_planning_time = 15.0
        request.max_velocity_scaling_factor = 1.0
        request.max_acceleration_scaling_factor = 1.0
        request.start_state.is_diff = True

        current_left_elbow = float(
            self.latest_joint_positions["L_elbow_joint"]
        )
        clamped_left_elbow = min(
            max(
                current_left_elbow,
                LEFT_ELBOW_LOWER_LIMIT + START_STATE_CLAMP_EPSILON,
            ),
            LEFT_ELBOW_UPPER_LIMIT - START_STATE_CLAMP_EPSILON,
        )
        request.start_state.joint_state.name = ["L_elbow_joint"]
        request.start_state.joint_state.position = [clamped_left_elbow]
        if clamped_left_elbow != current_left_elbow:
            self.get_logger().warn(
                "왼팔 단독 계획 시작 상태 elbow clamp: "
                f"{current_left_elbow:.12f} → "
                f"{clamped_left_elbow:.12f} rad"
            )

        constraints = Constraints()
        constraints.name = "left_pose_target_only"
        self._append_pose_constraints(
            constraints,
            LEFT_EE_LINK,
            left_pose,
        )
        request.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(
            "왼팔 단독 IK 계획 요청: "
            f"left=({left_pose.position.x:.4f}, "
            f"{left_pose.position.y:.4f}, {left_pose.position.z:.4f})"
        )
        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("왼팔 단독 계획 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        if wrapped_result is None:
            self.get_logger().error("왼팔 단독 계획 결과가 없습니다.")
            return False

        move_result = wrapped_result.result
        if move_result.error_code.val != 1:
            self.get_logger().error(
                "왼팔 단독 IK 계획 실패: "
                f"error_code={move_result.error_code.val}"
            )
            return False

        left_trajectory = move_result.planned_trajectory.joint_trajectory
        if not left_trajectory.points:
            self.get_logger().error("왼팔 단독 계획 궤적이 비어 있습니다.")
            return False

        left_indices = {
            name: index
            for index, name in enumerate(left_trajectory.joint_names)
        }
        if any(name not in left_indices for name in LEFT_ARM_JOINTS):
            self.get_logger().error(
                "왼팔 단독 계획의 관절 구성이 올바르지 않습니다: "
                f"{left_trajectory.joint_names}"
            )
            return False

        full_trajectory = RobotTrajectory()
        full_joint_names = [SPINE_JOINT] + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        full_trajectory.joint_trajectory.joint_names = full_joint_names
        locked_spine = float(self.latest_joint_positions[SPINE_JOINT])
        locked_right = [
            float(self.latest_joint_positions[name])
            for name in RIGHT_ARM_JOINTS
        ]

        for left_point in left_trajectory.points:
            point = JointTrajectoryPoint()
            point.positions = (
                [locked_spine]
                + [
                    float(left_point.positions[left_indices[name]])
                    for name in LEFT_ARM_JOINTS
                ]
                + locked_right
            )
            if len(left_point.velocities) == len(left_trajectory.joint_names):
                point.velocities = (
                    [0.0]
                    + [
                        float(left_point.velocities[left_indices[name]])
                        for name in LEFT_ARM_JOINTS
                    ]
                    + [0.0] * len(RIGHT_ARM_JOINTS)
                )
            else:
                point.velocities = [0.0] * len(full_joint_names)
            if len(left_point.accelerations) == len(left_trajectory.joint_names):
                point.accelerations = (
                    [0.0]
                    + [
                        float(left_point.accelerations[left_indices[name]])
                        for name in LEFT_ARM_JOINTS
                    ]
                    + [0.0] * len(RIGHT_ARM_JOINTS)
                )
            else:
                point.accelerations = [0.0] * len(full_joint_names)
            point.time_from_start = left_point.time_from_start
            full_trajectory.joint_trajectory.points.append(point)

        for point in full_trajectory.joint_trajectory.points:
            original_time = duration_to_seconds(point.time_from_start)
            point.time_from_start = seconds_to_duration(
                original_time * LEFT_PLACE_TIME_SCALE
            )
            point.velocities = [
                float(value) / LEFT_PLACE_TIME_SCALE
                for value in point.velocities
            ]
            point.accelerations = [
                float(value) / (LEFT_PLACE_TIME_SCALE * LEFT_PLACE_TIME_SCALE)
                for value in point.accelerations
            ]
        self.get_logger().info(
            "왼팔 회전 및 배치 IK: "
            f"궤적 시간 {LEFT_PLACE_TIME_SCALE:.1f}배, 속도 1/2로 감속"
        )

        return self.execute_trajectory(
            full_trajectory,
            "왼팔 단독 배치 이동",
        )

    def move_left_linear_z_holding_right(self, distance):
        """오른팔과 spine을 고정하고 왼팔 TCP만 Z축 직선 이동합니다."""
        locked_spine = self.get_current_joint_position(SPINE_JOINT)
        if locked_spine is None:
            return False
        left_start = self.lookup_current_pose(LEFT_EE_LINK)
        if left_start is None:
            return False

        waypoints = self.make_linear_waypoints(
            left_start,
            "z",
            float(distance),
        )
        left_robot_trajectory = self.compute_cartesian_path(
            LEFT_GROUP,
            LEFT_EE_LINK,
            waypoints,
            locked_spine,
        )
        if left_robot_trajectory is None:
            return False

        required_joints = RIGHT_ARM_JOINTS
        missing_joints = [
            name for name in required_joints
            if name not in self.latest_joint_positions
        ]
        if missing_joints:
            self.get_logger().error(
                "왼팔 리니어 복귀 중 고정할 오른팔 관절값이 없습니다: "
                f"{missing_joints}"
            )
            return False

        left_trajectory = left_robot_trajectory.joint_trajectory
        left_indices = {
            name: index
            for index, name in enumerate(left_trajectory.joint_names)
        }
        if any(name not in left_indices for name in LEFT_ARM_JOINTS):
            self.get_logger().error(
                "왼팔 Cartesian 궤적의 관절 구성이 올바르지 않습니다: "
                f"{left_trajectory.joint_names}"
            )
            return False

        full_trajectory = RobotTrajectory()
        full_joint_names = [SPINE_JOINT] + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        full_trajectory.joint_trajectory.joint_names = full_joint_names
        locked_right = [
            float(self.latest_joint_positions[name])
            for name in RIGHT_ARM_JOINTS
        ]
        for left_point in left_trajectory.points:
            point = JointTrajectoryPoint()
            point.positions = (
                [float(locked_spine)]
                + [
                    float(left_point.positions[left_indices[name]])
                    for name in LEFT_ARM_JOINTS
                ]
                + locked_right
            )
            if len(left_point.velocities) == len(left_trajectory.joint_names):
                point.velocities = (
                    [0.0]
                    + [
                        float(left_point.velocities[left_indices[name]])
                        for name in LEFT_ARM_JOINTS
                    ]
                    + [0.0] * len(RIGHT_ARM_JOINTS)
                )
            else:
                point.velocities = [0.0] * len(full_joint_names)
            if len(left_point.accelerations) == len(left_trajectory.joint_names):
                point.accelerations = (
                    [0.0]
                    + [
                        float(left_point.accelerations[left_indices[name]])
                        for name in LEFT_ARM_JOINTS
                    ]
                    + [0.0] * len(RIGHT_ARM_JOINTS)
                )
            else:
                point.accelerations = [0.0] * len(full_joint_names)
            point.time_from_start = left_point.time_from_start
            full_trajectory.joint_trajectory.points.append(point)

        for point in full_trajectory.joint_trajectory.points:
            original_time = duration_to_seconds(point.time_from_start)
            point.time_from_start = seconds_to_duration(
                original_time * LINEAR_MOVE_TIME_SCALE
            )
            point.velocities = [
                float(value) / LINEAR_MOVE_TIME_SCALE
                for value in point.velocities
            ]
            point.accelerations = [
                float(value)
                / (LINEAR_MOVE_TIME_SCALE * LINEAR_MOVE_TIME_SCALE)
                for value in point.accelerations
            ]
        self.get_logger().info(
            "왼팔 Z축 리니어 복귀: "
            f"궤적 시간 {LINEAR_MOVE_TIME_SCALE:.2f}배로 감속"
        )

        return self.execute_trajectory(
            full_trajectory,
            f"왼팔 Z축 +{float(distance):.3f} 리니어 복귀",
        )

    def move_both_to_attention_pose(self):
        """spine과 양팔을 attention.py의 초기 관절 자세로 복귀합니다."""
        joint_names = [SPINE_JOINT] + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        missing_joints = [
            name for name in joint_names
            if name not in self.latest_joint_positions
        ]
        if missing_joints:
            self.get_logger().error(
                "양팔 attention 복귀 시작 관절값이 없습니다: "
                f"{missing_joints}"
            )
            return False

        current_positions = [
            float(self.latest_joint_positions[name])
            for name in joint_names
        ]
        target_positions = [ASSEMBLY_SPINE_POSITION]
        target_positions.extend(
            float(LEFT_ATTENTION_JOINT_POSITIONS[name])
            for name in LEFT_ARM_JOINTS
        )
        target_positions.extend(
            float(RIGHT_ATTENTION_JOINT_POSITIONS[name])
            for name in RIGHT_ARM_JOINTS
        )

        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = joint_names
        start_point = JointTrajectoryPoint()
        start_point.positions = current_positions
        start_point.velocities = [0.0] * len(joint_names)
        start_point.accelerations = [0.0] * len(joint_names)
        start_point.time_from_start = seconds_to_duration(
            TRAJECTORY_START_DELAY
        )

        target_point = JointTrajectoryPoint()
        target_point.positions = target_positions
        target_point.velocities = [0.0] * len(joint_names)
        target_point.accelerations = [0.0] * len(joint_names)
        target_point.time_from_start = seconds_to_duration(
            TRAJECTORY_START_DELAY + BOTH_ATTENTION_MOVE_DURATION
        )
        trajectory.joint_trajectory.points = [start_point, target_point]

        self.get_logger().info(
            "spine과 양팔 attention 초기 자세 복귀: "
            f"duration={BOTH_ATTENTION_MOVE_DURATION:.1f}s, "
            "현재 관절 상태를 시작점으로 사용"
        )
        return self.execute_trajectory(
            trajectory,
            "양팔 attention 초기 자세 복귀",
        )

    def make_linear_waypoints(self, start_pose, axis, signed_distance):
        vector = self._axis_vector(axis)
        if vector is None:
            return []

        target = Pose()
        target.position.x = start_pose.position.x + vector[0] * signed_distance
        target.position.y = start_pose.position.y + vector[1] * signed_distance
        target.position.z = start_pose.position.z + vector[2] * signed_distance
        target.orientation = start_pose.orientation
        return [target]

    def make_linear_waypoints_to_pose(self, start_pose, target_pose):
        """Pilz LIN에 전달할 하나의 절대 target pose를 반환합니다."""
        return [target_pose]

    def get_current_joint_position(self, joint_name, timeout_sec=2.0):
        deadline = time.monotonic() + timeout_sec
        while (
            rclpy.ok()
            and joint_name not in self.latest_joint_positions
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self, timeout_sec=0.1)

        if joint_name not in self.latest_joint_positions:
            self.get_logger().error(
                f"/joint_states에서 {joint_name} 값을 받지 못했습니다."
            )
            return None
        return float(self.latest_joint_positions[joint_name])

    def compute_cartesian_path(
        self,
        group_name,
        ee_link,
        waypoints,
        locked_spine_position,
        velocity_scale=None,
        acceleration_scale=None,
        retry_count=0,
    ):
        if not waypoints:
            self.get_logger().error(f"{group_name} Pilz LIN 목표가 없습니다.")
            return None

        target_pose = waypoints[-1]
        goal = MoveGroup.Goal()
        request: MotionPlanRequest = goal.request
        request.group_name = group_name
        request.pipeline_id = PILZ_PIPELINE_ID
        request.planner_id = PILZ_LINEAR_PLANNER_ID
        request.num_planning_attempts = 1
        request.allowed_planning_time = float(PILZ_PLANNING_TIME)
        if velocity_scale is None:
            velocity_scale = PILZ_LINEAR_VELOCITY_SCALE
        if acceleration_scale is None:
            acceleration_scale = PILZ_LINEAR_ACCELERATION_SCALE
        request.max_velocity_scaling_factor = float(velocity_scale)
        request.max_acceleration_scaling_factor = float(acceleration_scale)
        # Pilz LIN은 정지 상태에서 출발해야 하므로 MoveIt의 최신
        # current state를 시작 상태로 사용하는 plan-only 요청을 보냅니다.
        request.start_state.is_diff = True

        constraints = Constraints()
        constraints.name = f"{group_name}_pilz_lin_target"
        self._append_pose_constraints(
            constraints,
            ee_link,
            target_pose,
            box_size=LINEAR_TARGET_POSITION_TOLERANCE,
            orientation_tolerance=ORIENTATION_TOLERANCE,
        )
        request.goal_constraints = [constraints]

        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(
            f"Pilz LIN 계획 요청: group={group_name}, link={ee_link}, "
            f"target=({target_pose.position.x:.4f}, "
            f"{target_pose.position.y:.4f}, {target_pose.position.z:.4f}), "
            f"spine_hold={float(locked_spine_position):.6f}, "
            f"vel_scale={float(velocity_scale):.4f}, "
            f"acc_scale={float(acceleration_scale):.4f}"
        )
        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(
                f"{group_name} Pilz LIN 계획 목표가 거부되었습니다."
            )
            return None

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        if wrapped_result is None:
            self.get_logger().error(
                f"{group_name} Pilz LIN 계획 결과가 없습니다."
            )
            return None

        result = wrapped_result.result
        point_count = len(result.planned_trajectory.joint_trajectory.points)
        if result.error_code.val != 1 or point_count == 0:
            if retry_count < 2:
                next_velocity_scale = float(velocity_scale) * 0.5
                next_acceleration_scale = float(acceleration_scale) * 0.25
                self.get_logger().warn(
                    f"{group_name} Pilz LIN 관절 제한 재계획: "
                    f"vel_scale={next_velocity_scale:.4f}, "
                    f"acc_scale={next_acceleration_scale:.4f}"
                )
                return self.compute_cartesian_path(
                    group_name,
                    ee_link,
                    waypoints,
                    locked_spine_position,
                    velocity_scale=next_velocity_scale,
                    acceleration_scale=next_acceleration_scale,
                    retry_count=retry_count + 1,
                )
            self.get_logger().error(
                f"{group_name} Pilz LIN 계획 실패: "
                f"error_code={result.error_code.val}, points={point_count}"
            )
            self.get_logger().warn(
                f"{group_name}: Pilz가 연속 IK 해를 만들지 못해 "
                "MoveIt Cartesian fallback을 사용합니다."
            )
            return self.compute_cartesian_fallback(
                group_name,
                ee_link,
                target_pose,
                locked_spine_position,
            )

        self.get_logger().info(
            f"Pilz LIN 계획 성공: group={group_name}, points={point_count}"
        )
        return result.planned_trajectory

    def compute_cartesian_fallback(
        self,
        group_name,
        ee_link,
        target_pose,
        locked_spine_position,
    ):
        """Pilz가 특이점에서 IK branch를 바꿀 때만 사용하는 fallback."""
        request = GetCartesianPath.Request()
        request.header.frame_id = self.base_frame
        request.header.stamp = self.get_clock().now().to_msg()
        request.group_name = group_name
        request.link_name = ee_link
        request.waypoints = [target_pose]
        request.max_step = float(CARTESIAN_MAX_STEP)
        request.jump_threshold = 0.0
        request.prismatic_jump_threshold = 0.0
        request.revolute_jump_threshold = 0.0
        request.avoid_collisions = False
        request.start_state.is_diff = True
        request.start_state.joint_state.name = [SPINE_JOINT]
        request.start_state.joint_state.position = [
            float(locked_spine_position)
        ]
        request.max_velocity_scaling_factor = float(
            CARTESIAN_VELOCITY_SCALE
        )
        request.max_acceleration_scaling_factor = float(
            CARTESIAN_ACCELERATION_SCALE
        )

        future = self.cartesian_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None:
            self.get_logger().error(
                f"{group_name} Cartesian fallback 응답 없음"
            )
            return None

        point_count = len(response.solution.joint_trajectory.points)
        if response.fraction < MIN_CARTESIAN_FRACTION or point_count == 0:
            self.get_logger().error(
                f"{group_name} Cartesian fallback 실패: "
                f"fraction={response.fraction:.3f}, points={point_count}"
            )
            return None

        self.get_logger().info(
            f"{group_name} Cartesian fallback 성공: "
            f"fraction={response.fraction:.3f}, points={point_count}"
        )
        return response.solution

    def _interpolate_trajectory(self, trajectory, query_time):
        points = trajectory.joint_trajectory.points
        times = [duration_to_seconds(p.time_from_start) for p in points]

        if query_time <= times[0]:
            return list(points[0].positions)
        if query_time >= times[-1]:
            return list(points[-1].positions)

        for index in range(1, len(points)):
            if query_time <= times[index]:
                t0 = times[index - 1]
                t1 = times[index]
                ratio = 0.0 if t1 <= t0 else (query_time - t0) / (t1 - t0)
                p0 = points[index - 1].positions
                p1 = points[index].positions
                return [
                    float(a) + (float(b) - float(a)) * ratio
                    for a, b in zip(p0, p1)
                ]

        return list(points[-1].positions)

    def _interpolate_trajectory_derivative(
        self,
        trajectory,
        query_time,
        field_name,
    ):
        """Cartesian 궤적의 velocity/acceleration을 같은 시간축에 보간합니다."""
        joint_count = len(trajectory.joint_trajectory.joint_names)
        points = trajectory.joint_trajectory.points
        if not points or any(
            len(getattr(point, field_name)) != joint_count
            for point in points
        ):
            return [0.0] * joint_count

        times = [duration_to_seconds(point.time_from_start) for point in points]
        if query_time <= times[0]:
            return [float(value) for value in getattr(points[0], field_name)]
        if query_time >= times[-1]:
            return [float(value) for value in getattr(points[-1], field_name)]

        for index in range(1, len(points)):
            if query_time <= times[index]:
                t0 = times[index - 1]
                t1 = times[index]
                ratio = 0.0 if t1 <= t0 else (query_time - t0) / (t1 - t0)
                values0 = getattr(points[index - 1], field_name)
                values1 = getattr(points[index], field_name)
                return [
                    float(a) + (float(b) - float(a)) * ratio
                    for a, b in zip(values0, values1)
                ]

        return [float(value) for value in getattr(points[-1], field_name)]

    def merge_arm_trajectories(
        self,
        left_trajectory,
        right_trajectory,
        locked_spine_position,
    ):
        """
        좌우 Cartesian 궤적을 공통 시간축으로 보간한 뒤 하나의
        RobotTrajectory로 결합합니다.
        """
        left_joint_names = list(
            left_trajectory.joint_trajectory.joint_names
        )
        right_joint_names = list(
            right_trajectory.joint_trajectory.joint_names
        )

        if not set(left_joint_names).issubset(set(LEFT_ARM_JOINTS)):
            self.get_logger().error(
                f"왼팔 궤적에 예상하지 못한 관절이 있습니다: {left_joint_names}"
            )
            return None
        if not set(right_joint_names).issubset(set(RIGHT_ARM_JOINTS)):
            self.get_logger().error(
                f"오른팔 궤적에 예상하지 못한 관절이 있습니다: {right_joint_names}"
            )
            return None

        left_points = left_trajectory.joint_trajectory.points
        right_points = right_trajectory.joint_trajectory.points
        if not left_points or not right_points:
            return None

        left_duration = duration_to_seconds(
            left_points[-1].time_from_start
        )
        right_duration = duration_to_seconds(
            right_points[-1].time_from_start
        )
        common_duration = max(left_duration, right_duration)

        if common_duration <= 0.0:
            self.get_logger().error("Cartesian 궤적 시간이 0초입니다.")
            return None

        sample_count = max(len(left_points), len(right_points), 2)

        merged = RobotTrajectory()
        merged_joint_names = list(left_joint_names) + list(right_joint_names)

        if DUAL_CONTROLLER_HAS_SPINE:
            merged_joint_names = [SPINE_JOINT] + merged_joint_names

        merged.joint_trajectory.joint_names = merged_joint_names
        # 0 timestamp는 컨트롤러에 즉시 실행하라는 의미입니다.
        merged.joint_trajectory.header.stamp.sec = 0
        merged.joint_trajectory.header.stamp.nanosec = 0

        for index in range(sample_count):
            common_time = common_duration * index / (sample_count - 1)

            left_query_time = (
                0.0
                if common_duration <= 0.0
                else common_time * left_duration / common_duration
            )
            right_query_time = (
                0.0
                if common_duration <= 0.0
                else common_time * right_duration / common_duration
            )

            positions = (
                self._interpolate_trajectory(
                    left_trajectory,
                    left_query_time,
                )
                + self._interpolate_trajectory(
                    right_trajectory,
                    right_query_time,
                )
            )

            left_time_scale = left_duration / common_duration
            right_time_scale = right_duration / common_duration
            velocities = (
                [
                    value * left_time_scale
                    for value in self._interpolate_trajectory_derivative(
                        left_trajectory,
                        left_query_time,
                        "velocities",
                    )
                ]
                + [
                    value * right_time_scale
                    for value in self._interpolate_trajectory_derivative(
                        right_trajectory,
                        right_query_time,
                        "velocities",
                    )
                ]
            )
            accelerations = (
                [
                    value * left_time_scale * left_time_scale
                    for value in self._interpolate_trajectory_derivative(
                        left_trajectory,
                        left_query_time,
                        "accelerations",
                    )
                ]
                + [
                    value * right_time_scale * right_time_scale
                    for value in self._interpolate_trajectory_derivative(
                        right_trajectory,
                        right_query_time,
                        "accelerations",
                    )
                ]
            )

            if DUAL_CONTROLLER_HAS_SPINE:
                positions = [float(locked_spine_position)] + positions
                velocities = [0.0] + velocities
                accelerations = [0.0] + accelerations

            point = JointTrajectoryPoint()
            point.positions = positions
            point.velocities = velocities
            point.accelerations = accelerations
            point.time_from_start = seconds_to_duration(
                common_time + TRAJECTORY_START_DELAY
            )
            merged.joint_trajectory.points.append(point)

        self.get_logger().info(
            "양팔 Cartesian 궤적 병합 완료: "
            f"duration={common_duration:.3f}s, "
            f"points={sample_count}, joints={merged_joint_names}"
        )
        return merged

    def execute_trajectory(self, trajectory, label):
        joint_trajectory = trajectory.joint_trajectory
        if not joint_trajectory.points:
            self.get_logger().error(f"{label}: 실행할 궤적점이 없습니다.")
            return False

        joint_count = len(joint_trajectory.joint_names)
        previous_time = -1.0
        for index, point in enumerate(joint_trajectory.points):
            point_time = duration_to_seconds(point.time_from_start)
            if len(point.positions) != joint_count:
                self.get_logger().error(
                    f"{label}: point[{index}] positions 길이 오류 "
                    f"({len(point.positions)} != {joint_count})"
                )
                return False
            if point_time <= previous_time:
                self.get_logger().error(
                    f"{label}: time_from_start가 증가하지 않습니다: "
                    f"point[{index}]={point_time:.6f}"
                )
                return False
            previous_time = point_time

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_trajectory
        goal.goal_time_tolerance = seconds_to_duration(5.0)

        self.get_logger().info(
            f"{label} 동시 실행 요청: {CTRL_DUAL} 직접 전송, "
            f"duration={previous_time:.3f}s"
        )
        send_future = self.dual_trajectory_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=TRAJECTORY_GOAL_TIMEOUT,
        )
        if not send_future.done():
            self.get_logger().error(
                f"{label}: 목표 수락 대기시간을 초과했습니다."
            )
            return False
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"{label} 실행 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        result_timeout = previous_time + TRAJECTORY_RESULT_MARGIN
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=result_timeout,
        )
        if not result_future.done():
            self.get_logger().error(
                f"{label}: 실행 완료 대기시간을 초과했습니다 "
                f"({result_timeout:.1f}s). 목표 취소를 요청합니다."
            )
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(
                self,
                cancel_future,
                timeout_sec=3.0,
            )
            return False
        wrapped_result = result_future.result()

        if wrapped_result is None:
            self.get_logger().error(f"{label} 실행 결과가 없습니다.")
            return False

        result = wrapped_result.result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f"{label} 실행 실패: error_code={result.error_code}, "
                f"error_string='{result.error_string}'"
            )
            return False

        self.get_logger().info(f"{label} 동시 실행 성공")
        return True

    def move_right_arm_to_attention_pose(self):
        """왼팔과 spine은 고정하고 오른팔만 attention 초기 자세로 이동합니다."""
        joint_names = [SPINE_JOINT] + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        missing_joints = [
            name for name in joint_names
            if name not in self.latest_joint_positions
        ]
        if missing_joints:
            self.get_logger().error(
                "오른팔 attention 자세 이동에 필요한 joint state가 없습니다: "
                f"{missing_joints}"
            )
            return False

        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = joint_names
        point = JointTrajectoryPoint()
        point.positions = []
        for joint_name in joint_names:
            if joint_name in RIGHT_ATTENTION_JOINT_POSITIONS:
                point.positions.append(
                    float(RIGHT_ATTENTION_JOINT_POSITIONS[joint_name])
                )
            else:
                point.positions.append(
                    float(self.latest_joint_positions[joint_name])
                )
        point.velocities = [0.0] * len(joint_names)
        point.accelerations = [0.0] * len(joint_names)
        point.time_from_start = seconds_to_duration(
            RIGHT_ATTENTION_MOVE_DURATION
        )
        trajectory.joint_trajectory.points = [point]

        self.get_logger().info(
            "오른팔만 attention.py 초기 관절 자세로 이동 "
            f"(duration={RIGHT_ATTENTION_MOVE_DURATION:.1f}s)"
        )
        return self.execute_trajectory(
            trajectory,
            "오른팔 attention 초기 자세 복귀",
        )

    def synchronized_linear_move(
        self,
        signed_distance,
        label,
        left_target_pose=None,
        right_target_pose=None,
        time_scale=LINEAR_MOVE_TIME_SCALE,
    ):
        locked_spine_position = self.get_current_joint_position(SPINE_JOINT)
        if locked_spine_position is None:
            return False
        self.get_logger().info(
            f"{label}: {SPINE_JOINT} 고정값="
            f"{locked_spine_position:.6f} rad"
        )

        left_start = self.lookup_current_pose(LEFT_EE_LINK)
        right_start = self.lookup_current_pose(RIGHT_EE_LINK)
        if left_start is None or right_start is None:
            return False

        if left_target_pose is not None and right_target_pose is not None:
            left_waypoints = self.make_linear_waypoints_to_pose(
                left_start,
                left_target_pose,
            )
            right_waypoints = self.make_linear_waypoints_to_pose(
                right_start,
                right_target_pose,
            )
        else:
            left_waypoints = self.make_linear_waypoints(
                left_start,
                APPROACH_AXIS,
                signed_distance,
            )
            right_waypoints = self.make_linear_waypoints(
                right_start,
                APPROACH_AXIS,
                signed_distance,
            )

        # Pilz LIN은 Cartesian 목표를 한 링크만 받을 수 있으므로 좌우를
        # 각각 계획하고, 아래에서 시간축을 합쳐 양팔을 동시에 실행합니다.
        left_trajectory = self.compute_cartesian_path(
            LEFT_GROUP,
            LEFT_EE_LINK,
            left_waypoints,
            locked_spine_position,
        )
        if left_trajectory is None:
            return False

        right_trajectory = self.compute_cartesian_path(
            RIGHT_GROUP,
            RIGHT_EE_LINK,
            right_waypoints,
            locked_spine_position,
        )
        if right_trajectory is None:
            return False

        merged = self.merge_arm_trajectories(
            left_trajectory,
            right_trajectory,
            locked_spine_position,
        )
        if merged is None:
            return False

        time_scale = float(time_scale)
        if time_scale <= 0.0:
            self.get_logger().error(
                f"{label}: time_scale은 0보다 커야 합니다."
            )
            return False
        if abs(time_scale - 1.0) > 1.0e-9:
            for point in merged.joint_trajectory.points:
                original_time = duration_to_seconds(point.time_from_start)
                motion_time = max(
                    0.0,
                    original_time - TRAJECTORY_START_DELAY,
                )
                point.time_from_start = seconds_to_duration(
                    TRAJECTORY_START_DELAY + motion_time * time_scale
                )
                point.velocities = [
                    float(value) / time_scale
                    for value in point.velocities
                ]
                point.accelerations = [
                    float(value) / (time_scale * time_scale)
                    for value in point.accelerations
                ]
            self.get_logger().info(
                f"{label}: 궤적 시간 {time_scale:.2f}배로 감속"
            )

        if not self.execute_trajectory(merged, label):
            return False

        if left_target_pose is None or right_target_pose is None:
            return True
        return self._verify_linear_targets(
            left_target_pose,
            right_target_pose,
            label,
        )

    def _verify_linear_targets(self, left_pose, right_pose, label):
        """리니어 실행 후 실제 TCP가 절대 target의 1 mm 이내인지 검사합니다."""
        actual_poses = {
            "left": self.lookup_current_pose(LEFT_EE_LINK),
            "right": self.lookup_current_pose(RIGHT_EE_LINK),
        }
        targets = {"left": left_pose, "right": right_pose}
        if any(pose is None for pose in actual_poses.values()):
            return False

        success = True
        for side in ("left", "right"):
            actual = actual_poses[side]
            target = targets[side]
            dx = actual.position.x - target.position.x
            dy = actual.position.y - target.position.y
            dz = actual.position.z - target.position.z
            error = math.sqrt(dx * dx + dy * dy + dz * dz)
            self.get_logger().info(
                f"{label} {side} TCP 오차: "
                f"dx={dx:+.6f}, dy={dy:+.6f}, dz={dz:+.6f}, "
                f"norm={error:.6f} m"
            )
            if error > LINEAR_TARGET_POSITION_TOLERANCE:
                success = False

        if not success:
            self.get_logger().error(
                f"{label}: TCP가 목표 위치의 "
                f"{LINEAR_TARGET_POSITION_TOLERANCE * 1000.0:.1f} mm "
                "허용오차를 벗어났습니다."
            )
        return success

    def _close_both_grippers_position_mode(self):
        """
        각 그리퍼의 두 finger에 항상 같은 위치 trajectory를 보냅니다.

        한 finger만 먼저 닿은 경우에도 두 finger가 같은 속도로 계속
        닫히므로 물체가 gripper 중앙으로 이동합니다. 같은 gripper의
        양쪽 contact가 일정 시간 유지될 때만 trajectory를 취소하며,
        JointTrajectoryController는 취소 시점의 위치를 유지합니다.
        """
        definitions = {
            CTRL_LEFT_GRIPPER: {
                "joints": ["L_gripper_joint1", "L_gripper_joint2"],
                "contacts": ("left_1", "left_2"),
                "label": "왼쪽 그리퍼",
            },
            CTRL_RIGHT_GRIPPER: {
                "joints": ["R_gripper_joint1", "R_gripper_joint2"],
                "contacts": ("right_1", "right_2"),
                "label": "오른쪽 그리퍼",
            },
        }

        for controller_name in definitions:
            client = self.gripper_clients[controller_name]
            if not client.wait_for_server(timeout_sec=10.0):
                self.get_logger().error(
                    f"{controller_name} 액션 서버를 찾지 못했습니다."
                )
                return False

        send_futures = {}
        for controller_name, definition in definitions.items():
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = definition["joints"]

            point = JointTrajectoryPoint()
            point.positions = [
                float(GRIPPER_CLOSE_POSITION),
                float(GRIPPER_CLOSE_POSITION),
            ]
            point.velocities = [0.0, 0.0]
            point.effort = [0.0, 0.0]
            point.time_from_start = seconds_to_duration(
                GRIPPER_MOVE_DURATION
            )
            goal.trajectory.points = [point]

            send_futures[controller_name] = self.gripper_clients[
                controller_name
            ].send_goal_async(goal)

        goal_handles = {}
        for controller_name, send_future in send_futures.items():
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(
                    f"{controller_name} 그리퍼 목표가 거부되었습니다."
                )
                return False
            goal_handles[controller_name] = goal_handle

        self.get_logger().info(
            "양쪽 그리퍼 대칭 저속 닫기 시작: "
            f"target={GRIPPER_CLOSE_POSITION:.6f}, "
            f"duration={GRIPPER_MOVE_DURATION:.1f}s"
        )

        result_futures = {
            name: handle.get_result_async()
            for name, handle in goal_handles.items()
        }

        completed = set()
        confirmed = set()
        deadline = time.monotonic() + GRIPPER_CONTACT_TIMEOUT

        while len(completed) < len(definitions):
            self._spin_gripper_callbacks()
            now = time.monotonic()

            for controller_name, definition in definitions.items():
                if controller_name in completed:
                    continue

                result_future = result_futures[controller_name]
                if result_future.done():
                    wrapped_result = result_future.result()
                    error_detail = "결과 없음"
                    trajectory_succeeded = False
                    if wrapped_result is not None:
                        result = wrapped_result.result
                        trajectory_succeeded = (
                            result.error_code
                            == FollowJointTrajectory.Result.SUCCESSFUL
                        )
                        error_detail = (
                            f"error_code={result.error_code}, "
                            f"error_string='{result.error_string}'"
                        )

                    if trajectory_succeeded:
                        if self._snap_and_attach_fixed_joint(controller_name):
                            confirmed.add(controller_name)
                            self.get_logger().info(
                                f"{definition['label']} -0.015 m 닫기 완료: "
                                "접촉 확인 없이 fixed joint 고정"
                            )
                        else:
                            self.get_logger().error(
                                f"{definition['label']} 닫기 완료 후 "
                                "fixed joint 고정 실패"
                            )
                    else:
                        self.get_logger().error(
                            f"{definition['label']} trajectory 실패: "
                            f"{error_detail}"
                        )
                    completed.add(controller_name)

            if now >= deadline:
                self.get_logger().error(
                    "양쪽 그리퍼 닫기 완료 대기시간을 초과했습니다."
                )
                for controller_name, goal_handle in goal_handles.items():
                    if controller_name not in completed:
                        goal_handle.cancel_goal_async()
                        completed.add(controller_name)
                break

        all_success = len(confirmed) == len(definitions)
        if all_success:
            self.get_logger().info(
                "양쪽 그리퍼 -0.015 m 닫기 및 fixed joint 고정 성공"
            )
            return self._hold_grippers_at_final_position()
        return False

    def _apply_gripper_hold_effort(self, definitions):
        """파지 위치에 도달한 뒤 닫는 방향의 일정한 힘을 유지합니다."""
        result_futures = {}

        for controller_name, definition in definitions.items():
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = definition["joints"]

            point = JointTrajectoryPoint()
            point.positions = [
                float(GRIPPER_CLOSE_POSITION),
                float(GRIPPER_CLOSE_POSITION),
            ]
            point.velocities = [0.0, 0.0]
            point.effort = [
                float(GRIPPER_HOLD_EFFORT),
                float(GRIPPER_HOLD_EFFORT),
            ]
            point.time_from_start = seconds_to_duration(
                GRIPPER_HOLD_RAMP_DURATION
            )
            goal.trajectory.points = [point]

            send_future = self.gripper_clients[
                controller_name
            ].send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(
                    f"{definition['label']} 유지 effort 목표가 거부되었습니다."
                )
                return False

            result_futures[controller_name] = (
                goal_handle.get_result_async()
            )

        for controller_name, result_future in result_futures.items():
            rclpy.spin_until_future_complete(self, result_future)
            wrapped_result = result_future.result()
            if wrapped_result is None or (
                wrapped_result.result.error_code
                != FollowJointTrajectory.Result.SUCCESSFUL
            ):
                self.get_logger().error(
                    f"{definitions[controller_name]['label']} "
                    "유지 effort 적용 실패"
                )
                return False

        self.get_logger().info(
            "파지 후 유지 effort 적용 완료: "
            f"각 finger={GRIPPER_HOLD_EFFORT:.1f} N"
        )
        return True

    def _close_both_grippers_effort_mode(self):
        """순수 effort로 닫고 양면 접촉 시 물체를 fixed joint로 고정합니다."""
        grasp_definitions = {
            CTRL_LEFT_GRIPPER: {
                "contacts": ("left_1", "left_2"),
                "label": "왼쪽 그리퍼",
            },
            CTRL_RIGHT_GRIPPER: {
                "contacts": ("right_1", "right_2"),
                "label": "오른쪽 그리퍼",
            },
        }
        effort_controllers = [
            CTRL_LEFT_GRIPPER_EFFORT,
            CTRL_RIGHT_GRIPPER_EFFORT,
        ]
        position_controllers = [
            CTRL_LEFT_GRIPPER,
            CTRL_RIGHT_GRIPPER,
        ]

        states = self._controller_states()
        missing = [
            name for name in effort_controllers if name not in states
        ]
        if missing:
            self.get_logger().error(
                "순수 effort 컨트롤러가 로드되지 않았습니다: "
                f"{missing}"
            )
            return False

        activate = [
            name
            for name in effort_controllers
            if states.get(name) != "active"
        ]
        deactivate = [
            name
            for name in position_controllers
            if states.get(name) == "active"
        ]

        if activate or deactivate:
            if not self._switch_controllers(activate, deactivate):
                self.get_logger().error(
                    "그리퍼 위치 PID → 순수 effort 전환 실패"
                )
                return False

        states = self._controller_states()
        if not all(
            states.get(name) == "active" for name in effort_controllers
        ):
            self.get_logger().error(
                f"순수 effort 컨트롤러 상태 확인 실패: {states}"
            )
            return False

        self.get_logger().info(
            "그리퍼 위치 PID 해제 완료: 동일 힘 대칭 파지 시작"
        )

        start_sim_time = self.get_clock().now().nanoseconds * 1.0e-9
        wall_deadline = (
            time.monotonic() + GRIPPER_FORCE_RAMP_WALL_TIMEOUT
        )
        fixed_grippers = set()
        contact_started_at = {
            controller_name: None
            for controller_name in grasp_definitions
        }
        previous_contact_state = {
            controller_name: (False, False)
            for controller_name in grasp_definitions
        }

        while rclpy.ok() and time.monotonic() < wall_deadline:
            now_sim_time = self.get_clock().now().nanoseconds * 1.0e-9
            elapsed = max(0.0, now_sim_time - start_sim_time)
            progress = min(1.0, elapsed / GRIPPER_FORCE_RAMP_DURATION)
            # Smoothstep ramp: 시작과 종료에서 힘 변화율을 0으로 만듭니다.
            smooth_progress = progress * progress * (3.0 - 2.0 * progress)
            effort = float(GRIPPER_HOLD_EFFORT) * smooth_progress
            command = Float64MultiArray(data=[effort, effort])

            for publisher in self.gripper_effort_publishers.values():
                publisher.publish(command)

            rclpy.spin_once(self, timeout_sec=0.02)

            now = time.monotonic()
            for controller_name, definition in grasp_definitions.items():
                if controller_name in fixed_grippers:
                    continue

                contact_names = definition["contacts"]
                contact_state = tuple(
                    self.gripper_contacts[name] for name in contact_names
                )
                if contact_state != previous_contact_state[controller_name]:
                    self.get_logger().info(
                        f"{definition['label']} 접촉 상태: "
                        f"finger1={contact_state[0]}, "
                        f"finger2={contact_state[1]}"
                    )
                    previous_contact_state[controller_name] = contact_state

                if not self._both_contacts_are_fresh(contact_names, now):
                    contact_started_at[controller_name] = None
                    continue

                if contact_started_at[controller_name] is None:
                    contact_started_at[controller_name] = now
                    continue

                if (
                    now - contact_started_at[controller_name]
                    < GRIPPER_CONTACT_CONFIRM_TIME
                ):
                    continue

                if not self._snap_and_attach_fixed_joint(controller_name):
                    self.get_logger().error(
                        f"{definition['label']} 양면 접촉 후 fixed joint 실패"
                    )
                    return False

                fixed_grippers.add(controller_name)
                self.get_logger().info(
                    f"{definition['label']} 양면 접촉 확인 및 "
                    "물체 fixed joint 고정 완료"
                )

            if len(fixed_grippers) == len(grasp_definitions):
                # 물체는 이미 fixed joint로 고정됐으므로 더 이상 닫는
                # effort를 가하지 않습니다. 계속 힘을 주면 손가락이
                # 관절 하한까지 진행하며 물체를 관통할 수 있습니다.
                final_command = Float64MultiArray(data=[0.0, 0.0])
                for publisher in self.gripper_effort_publishers.values():
                    publisher.publish(final_command)

                self.get_logger().info(
                    "순수 effort 파지 및 양쪽 fixed joint 완료: "
                    "닫는 effort 해제"
                )
                return self._hold_grippers_at_final_position()

        self.get_logger().error(
            "양면 접촉 및 fixed joint 대기시간을 초과했습니다. "
            f"고정 완료={sorted(fixed_grippers)}"
        )
        never_received = [
            GRIPPER_CONTACT_TOPICS[name]
            for name, update_time in self.gripper_contact_update_times.items()
            if update_time is None
        ]
        if never_received:
            self.get_logger().error(
                "ROS contact 메시지를 받지 못한 토픽: "
                + ", ".join(never_received)
            )
        return False

    def close_both_grippers(self):
        """위치 제어로 -0.015 m까지 닫은 뒤 무조건 fixed joint를 적용합니다."""
        self.get_logger().info(
            "그리퍼 순수 effort 제어 없이 위치 제어 파지 시작: "
            f"target={GRIPPER_CLOSE_POSITION:.3f} m"
        )
        return self._close_both_grippers_position_mode()

    def _hold_grippers_at_final_position(self):
        """fixed joint 생성 후 네 finger를 정확히 -0.015 m로 유지합니다."""
        position_controllers = [
            CTRL_LEFT_GRIPPER,
            CTRL_RIGHT_GRIPPER,
        ]
        effort_controllers = [
            CTRL_LEFT_GRIPPER_EFFORT,
            CTRL_RIGHT_GRIPPER_EFFORT,
        ]

        states = self._controller_states()
        activate = [
            name
            for name in position_controllers
            if states.get(name) != "active"
        ]
        deactivate = [
            name
            for name in effort_controllers
            if states.get(name) == "active"
        ]
        if activate or deactivate:
            if not self._switch_controllers(activate, deactivate):
                self.get_logger().error(
                    "fixed joint 후 그리퍼 위치 컨트롤러 전환 실패"
                )
                return False

        definitions = {
            CTRL_LEFT_GRIPPER: [
                "L_gripper_joint1",
                "L_gripper_joint2",
            ],
            CTRL_RIGHT_GRIPPER: [
                "R_gripper_joint1",
                "R_gripper_joint2",
            ],
        }
        result_futures = {}

        for controller_name, joint_names in definitions.items():
            client = self.gripper_clients[controller_name]
            if not client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error(
                    f"{controller_name} 액션 서버를 찾지 못했습니다."
                )
                return False

            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = joint_names
            point = JointTrajectoryPoint()
            point.positions = [
                float(GRIPPER_CLOSE_POSITION),
                float(GRIPPER_CLOSE_POSITION),
            ]
            point.velocities = [0.0, 0.0]
            point.time_from_start = seconds_to_duration(1.0)
            goal.trajectory.points = [point]

            send_future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(
                    f"{controller_name} 최종 위치 목표가 거부되었습니다."
                )
                return False
            result_futures[controller_name] = goal_handle.get_result_async()

        for controller_name, result_future in result_futures.items():
            rclpy.spin_until_future_complete(
                self,
                result_future,
                timeout_sec=8.0,
            )
            if not result_future.done():
                self.get_logger().error(
                    f"{controller_name} 최종 위치 이동 시간 초과"
                )
                return False
            wrapped_result = result_future.result()
            if wrapped_result is None or (
                wrapped_result.result.error_code
                != FollowJointTrajectory.Result.SUCCESSFUL
            ):
                self.get_logger().error(
                    f"{controller_name} 최종 위치 이동 실패"
                )
                return False

        self.get_logger().info(
            "양쪽 그리퍼 최종 위치 유지 완료: "
            f"모든 finger={GRIPPER_CLOSE_POSITION:.3f} m"
        )
        return True

    def _open_right_gripper(self):
        """B-A 결합 후 오른쪽 그리퍼를 0.000 m까지 완전히 엽니다."""
        client = self.gripper_clients[CTRL_RIGHT_GRIPPER]
        if not client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f"{CTRL_RIGHT_GRIPPER} 액션 서버를 찾지 못했습니다."
            )
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [
            "R_gripper_joint1",
            "R_gripper_joint2",
        ]
        point = JointTrajectoryPoint()
        point.positions = [
            float(GRIPPER_OPEN_POSITION),
            float(GRIPPER_OPEN_POSITION),
        ]
        point.velocities = [0.0, 0.0]
        point.time_from_start = seconds_to_duration(GRIPPER_OPEN_DURATION)
        goal.trajectory.points = [point]

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("오른쪽 그리퍼 열기 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=GRIPPER_OPEN_WALL_TIMEOUT,
        )
        if not result_future.done():
            self.get_logger().error("오른쪽 그리퍼 열기 완료 대기시간 초과")
            goal_handle.cancel_goal_async()
            return False

        wrapped_result = result_future.result()
        if wrapped_result is None or (
            wrapped_result.result.error_code
            != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            self.get_logger().error("오른쪽 그리퍼 열기 trajectory 실패")
            return False

        self.get_logger().info(
            "오른쪽 그리퍼 열기 완료: "
            f"모든 finger={GRIPPER_OPEN_POSITION:.3f} m, "
            f"duration={GRIPPER_OPEN_DURATION:.1f}s"
        )
        return True

    def _open_left_gripper(self):
        """배치 위치에서 왼쪽 그리퍼를 0.000 m까지 완전히 엽니다."""
        client = self.gripper_clients[CTRL_LEFT_GRIPPER]
        if not client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f"{CTRL_LEFT_GRIPPER} 액션 서버를 찾지 못했습니다."
            )
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [
            "L_gripper_joint1",
            "L_gripper_joint2",
        ]
        point = JointTrajectoryPoint()
        point.positions = [
            float(GRIPPER_OPEN_POSITION),
            float(GRIPPER_OPEN_POSITION),
        ]
        point.velocities = [0.0, 0.0]
        point.time_from_start = seconds_to_duration(GRIPPER_OPEN_DURATION)
        goal.trajectory.points = [point]

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("왼쪽 그리퍼 열기 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self,
            result_future,
            timeout_sec=GRIPPER_OPEN_WALL_TIMEOUT,
        )
        if not result_future.done():
            self.get_logger().error("왼쪽 그리퍼 열기 완료 대기시간 초과")
            goal_handle.cancel_goal_async()
            return False

        wrapped_result = result_future.result()
        if wrapped_result is None or (
            wrapped_result.result.error_code
            != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            self.get_logger().error("왼쪽 그리퍼 열기 trajectory 실패")
            return False

        self.get_logger().info(
            "왼쪽 그리퍼 열기 완료: "
            f"모든 finger={GRIPPER_OPEN_POSITION:.3f} m, "
            f"duration={GRIPPER_OPEN_DURATION:.1f}s"
        )
        return True

    def execute_synchronized_motion(self):
        axis_vector = self._axis_vector(APPROACH_AXIS)
        if axis_vector is None:
            return False
        if APPROACH_DISTANCE <= 0.0:
            self.get_logger().error("APPROACH_DISTANCE는 0보다 커야 합니다.")
            return False

        if not self._verify_grasp_models_exist():
            return False

        if not self.activate_dual_arm_and_grippers():
            return False

        if len(left_target) != 4 or len(right_target) != 4:
            self.get_logger().error(
                "left_target과 right_target은 "
                "(X, Y, Z, 회전각[deg]) 형식이어야 합니다."
            )
            return False

        left_target_xyz = tuple(float(value) for value in left_target[:3])
        right_target_xyz = tuple(float(value) for value in right_target[:3])
        left_external_rotation_deg = float(left_target[3])
        left_target_rotation_deg = -left_external_rotation_deg
        right_external_rotation_deg = float(right_target[3])
        right_target_rotation_deg = -(right_external_rotation_deg + 180.0)

        # 최초 접근 및 파지 IK에만 사용되는 자세입니다.
        # 왼쪽: 0 -> 0, -10 -> +10, +10 -> -10
        # 오른쪽: -180 -> 0, -190 -> +10, -170 -> -10
        left_grasp_quaternion = rpy_to_quaternion(
            LEFT_ROLL,
            LEFT_PITCH,
            LEFT_YAW + math.radians(left_target_rotation_deg),
        )
        right_grasp_quaternion = rpy_to_quaternion(
            RIGHT_ROLL,
            RIGHT_PITCH,
            RIGHT_YAW + math.radians(right_target_rotation_deg),
        )

        # 조립 준비 자세부터는 타겟 회전각을 제거하고 기존 강제 RPY를
        # 그대로 사용합니다.
        left_assembly_quaternion = rpy_to_quaternion(
            LEFT_ROLL,
            LEFT_PITCH,
            LEFT_YAW,
        )
        right_assembly_quaternion = rpy_to_quaternion(
            RIGHT_ROLL,
            RIGHT_PITCH,
            RIGHT_YAW,
        )

        left_approach = tuple(
            left_target_xyz[index]
            + axis_vector[index] * APPROACH_DISTANCE
            for index in range(3)
        )
        right_approach = tuple(
            right_target_xyz[index]
            + axis_vector[index] * APPROACH_DISTANCE
            for index in range(3)
        )

        left_approach_pose = self._make_pose(
            left_approach,
            left_grasp_quaternion,
        )
        right_approach_pose = self._make_pose(
            right_approach,
            right_grasp_quaternion,
        )
        left_final_pose = self._make_pose(
            left_target_xyz,
            left_grasp_quaternion,
        )
        right_final_pose = self._make_pose(
            right_target_xyz,
            right_grasp_quaternion,
        )

        self.get_logger().info(
            "최초 파지 목표(base_link 절대좌표): "
            f"left=({left_target_xyz[0]:.3f}, "
            f"{left_target_xyz[1]:.3f}, {left_target_xyz[2]:.3f}), "
            f"외부 yaw={left_external_rotation_deg:.1f} deg, "
            f"내부 회전={left_target_rotation_deg:.1f} deg / "
            f"right=({right_target_xyz[0]:.3f}, "
            f"{right_target_xyz[1]:.3f}, {right_target_xyz[2]:.3f}), "
            f"외부 yaw={right_external_rotation_deg:.1f} deg, "
            f"내부 회전={right_target_rotation_deg:.1f} deg"
        )

        if not self.move_both_to_approach_poses(
            left_approach_pose,
            right_approach_pose,
        ):
            return False

        if WAIT_BEFORE_LINEAR > 0.0:
            time.sleep(WAIT_BEFORE_LINEAR)

        # 접근 위치에서 최종 작업 위치까지 -축 동시 직선 이동
        if not self.synchronized_linear_move(
            signed_distance=-float(APPROACH_DISTANCE),
            label="양팔 리니어 전진",
            left_target_pose=left_final_pose,
            right_target_pose=right_final_pose,
        ):
            return False

        if WAIT_BEFORE_GRIP > 0.0:
            time.sleep(WAIT_BEFORE_GRIP)

        if not self.close_both_grippers():
            return False

        if WAIT_AFTER_GRIP > 0.0:
            time.sleep(WAIT_AFTER_GRIP)

        # 파지 및 fixed joint 생성 후 먼저 원래 접근 높이까지 Z축으로
        # 직선 상승합니다. 물체는 gripper fixed joint를 따라 올라옵니다.
        if not self.synchronized_linear_move(
            signed_distance=float(APPROACH_DISTANCE),
            label="양팔 리니어 상승 복귀",
            left_target_pose=left_approach_pose,
            right_target_pose=right_approach_pose,
        ):
            return False

        # 상승 후 손목 관절 한계를 피할 수 있는 조립 준비 자세로
        # 재배치합니다. 이 구간은 직선이 아니라 dual-arm MoveGroup이
        # 관절 여유가 있는 경로를 찾고, 실제 조립 구간만 X축 직선입니다.
        left_pre_assembly_pose = self._make_pose(
            (
                ASSEMBLY_LEFT_ABSOLUTE_X,
                ASSEMBLY_COMMON_Y,
                ASSEMBLY_COMMON_Z,
            ),
            left_assembly_quaternion,
        )
        right_pre_assembly_pose = self._make_pose(
            (
                ASSEMBLY_RIGHT_ABSOLUTE_X,
                ASSEMBLY_COMMON_Y,
                ASSEMBLY_COMMON_Z,
            ),
            right_assembly_quaternion,
        )
        self.get_logger().info(
            "IK 검증 조립 준비 자세 이동: "
            f"spine={ASSEMBLY_SPINE_POSITION:.3f}, "
            f"left X={ASSEMBLY_LEFT_ABSOLUTE_X:.3f}, "
            f"right X={ASSEMBLY_RIGHT_ABSOLUTE_X:.3f}, "
            f"Y={ASSEMBLY_COMMON_Y:.3f}, Z={ASSEMBLY_COMMON_Z:.3f}, "
            "RPY=기존 강제값"
        )
        if not self.move_both_to_approach_poses(
            left_pre_assembly_pose,
            right_pre_assembly_pose,
            spine_target=ASSEMBLY_SPINE_POSITION,
        ):
            return False

        # 최종 X 간격을 0.100 m로 맞추되 왼팔이 오른팔보다 정확히
        # 0.050 m 더 움직이도록 이동량을 고정합니다.
        assembly_y = ASSEMBLY_COMMON_Y
        assembly_z = ASSEMBLY_COMMON_Z
        initial_x_gap = (
            float(left_pre_assembly_pose.position.x)
            - float(right_pre_assembly_pose.position.x)
        )
        total_x_travel = initial_x_gap - ASSEMBLY_X_GAP
        right_x_travel = 0.5 * (
            total_x_travel - ASSEMBLY_LEFT_EXTRA_TRAVEL
        )
        left_x_travel = (
            right_x_travel + ASSEMBLY_LEFT_EXTRA_TRAVEL
        )
        if right_x_travel <= 0.0:
            self.get_logger().error(
                "조립 간격과 왼팔 추가 이동량 설정이 유효하지 않습니다."
            )
            return False

        left_assembly_pose = self._make_pose(
            (
                float(left_pre_assembly_pose.position.x) - left_x_travel,
                assembly_y,
                assembly_z,
            ),
            left_assembly_quaternion,
        )
        right_assembly_pose = self._make_pose(
            (
                float(right_pre_assembly_pose.position.x) + right_x_travel,
                assembly_y,
                assembly_z,
            ),
            right_assembly_quaternion,
        )
        self.get_logger().info(
            "조립 X축 고정 이동량: "
            f"left=-{left_x_travel:.3f} m, "
            f"right=+{right_x_travel:.3f} m, "
            f"최종 간격={ASSEMBLY_X_GAP:.3f} m"
        )

        if not self.synchronized_linear_move(
            signed_distance=0.0,
            label="양팔 X축 조립 이동",
            left_target_pose=left_assembly_pose,
            right_target_pose=right_assembly_pose,
        ):
            return False

        # 기존 조립 경로가 모두 끝난 다음에만 B-A 결합을 수행합니다.
        # 조립 이동으로 이미 맞춰진 A/B의 현재 상대 pose를 그대로
        # 고정해야 하므로 TCP 위치를 이용한 강제 스냅은 수행하지 않습니다.
        # (TCP Z와 실린더 원점 Z의 차이 때문에 A가 순간 상승하는 현상 방지)
        if not self._publish_fixed_joint_command(
            CTRL_RIGHT_GRIPPER,
            "detach",
        ):
            return False
        if not self._publish_b_a_fixed_joint_command("attach"):
            return False
        if not self._open_right_gripper():
            return False
        time.sleep(0.5)

        left_hold_pose = self.lookup_current_pose(LEFT_EE_LINK)
        right_retreat_start = self.lookup_current_pose(RIGHT_EE_LINK)
        if left_hold_pose is None or right_retreat_start is None:
            return False
        right_retreat_pose = Pose()
        right_retreat_pose.position.x = (
            right_retreat_start.position.x + RIGHT_RETREAT_X_DISTANCE
        )
        right_retreat_pose.position.y = right_retreat_start.position.y
        right_retreat_pose.position.z = right_retreat_start.position.z
        right_retreat_pose.orientation = right_retreat_start.orientation

        self.get_logger().info(
            "B-A fixed 완료 후 오른팔 리니어 복귀: "
            f"X {right_retreat_start.position.x:.3f} → "
            f"{right_retreat_pose.position.x:.3f} m"
        )
        if not self.synchronized_linear_move(
            signed_distance=RIGHT_RETREAT_X_DISTANCE,
            label="오른팔 X축 -0.150 리니어 복귀",
            left_target_pose=left_hold_pose,
            right_target_pose=right_retreat_pose,
        ):
            return False

        # 리니어 후퇴가 끝난 뒤 왼팔과 spine의 현재 관절값은 유지하고,
        # 오른팔만 attention.py에 정의된 초기 관절 자세로 복귀시킵니다.
        if not self.move_right_arm_to_attention_pose():
            return False

        # attention 목표 직후 남아 있는 관절 속도와 추종 오차가 가라앉는
        # 동안 joint_state 콜백을 계속 처리한 뒤 왼팔 계획을 시작합니다.
        self.get_logger().info(
            "오른팔 attention 복귀 후 정착 및 joint state 갱신 대기: "
            f"{RIGHT_ATTENTION_SETTLE_TIME:.1f}s"
        )
        settle_deadline = (
            time.monotonic() + RIGHT_ATTENTION_SETTLE_TIME
        )
        while time.monotonic() < settle_deadline:
            remaining = settle_deadline - time.monotonic()
            rclpy.spin_once(
                self,
                timeout_sec=min(0.02, max(0.0, remaining)),
            )

        # 오른팔이 attention 자세로 복귀한 뒤 왼손을 배치 위치로
        # 이동시키면서 월드 +Z축 기준 반시계 90도 회전을 동시에
        # 수행합니다. 최종 위치에서는 계산된 회전 자세를 고정합니다.
        left_post_retreat_pose = self.lookup_current_pose(LEFT_EE_LINK)
        if left_post_retreat_pose is None:
            return False

        world_yaw_delta = rpy_to_quaternion(
            0.0,
            0.0,
            LEFT_POST_ASSEMBLY_WORLD_YAW_ROTATION,
        )
        current_left_quaternion = (
            left_post_retreat_pose.orientation.x,
            left_post_retreat_pose.orientation.y,
            left_post_retreat_pose.orientation.z,
            left_post_retreat_pose.orientation.w,
        )
        left_rotated_quaternion = quaternion_multiply(
            world_yaw_delta,
            current_left_quaternion,
        )
        left_place_pose = self._make_pose(
            LEFT_PLACE_TARGET,
            left_rotated_quaternion,
        )
        self.get_logger().info(
            "왼손 90도 회전 및 조립체 배치 위치 동시 이동: "
            f"X={LEFT_PLACE_TARGET[0]:.3f}, "
            f"Y={LEFT_PLACE_TARGET[1]:.3f}, "
            f"Z={LEFT_PLACE_TARGET[2]:.3f} m"
        )
        if not self.move_left_to_pose_holding_right(left_place_pose):
            return False

        # 조립체를 놓기 위해 왼쪽 gripper fixed joint를 먼저 해제한 뒤
        # 두 finger를 완전히 엽니다. B-A 조립 fixed joint는 유지됩니다.
        if not self._publish_fixed_joint_command(
            CTRL_LEFT_GRIPPER,
            "detach",
        ):
            return False
        # 조립체가 gripper fixed joint에서 분리된 상태를 Gazebo 물리에
        # 반영한 뒤 손가락을 열어, 아직 붙어 있는 물체와의 저항을 줄입니다.
        self.get_logger().info(
            "왼쪽 fixed joint 해제 반영 대기: "
            f"{GRIPPER_DETACH_SETTLE_TIME:.1f}s"
        )
        time.sleep(GRIPPER_DETACH_SETTLE_TIME)
        if not self._open_left_gripper():
            return False

        # 조립체를 놓은 뒤 오른팔과 spine은 그대로 유지하고 왼팔만
        # 월드 Z축으로 0.09 m 직선 상승하여 물체에서 안전하게 이격합니다.
        if not self.move_left_linear_z_holding_right(
            LEFT_POST_PLACE_RETREAT_Z,
        ):
            return False

        self.get_logger().info(
            "왼팔 Z축 상승 후 정착 및 joint state 갱신 대기: "
            f"{LEFT_POST_PLACE_SETTLE_TIME:.1f}s"
        )
        settle_deadline = (
            time.monotonic() + LEFT_POST_PLACE_SETTLE_TIME
        )
        while time.monotonic() < settle_deadline:
            remaining = settle_deadline - time.monotonic()
            rclpy.spin_once(
                self,
                timeout_sec=min(0.02, max(0.0, remaining)),
            )

        # 이격이 끝나면 spine과 양팔을 attention.py의 초기 관절
        # 자세로 함께 복귀시킵니다.
        if not self.move_both_to_attention_pose():
            return False

        self.get_logger().info(
            "전체 동기화 동작 완료: "
            "양팔 접근 IK → 양팔 리니어 전진 → "
            "양쪽 그리퍼 닫기/fixed → Z축 상승 복귀 → "
            "IK 검증 조립 준비 자세 → 양팔 X축 조립 → "
            "B-A fixed → 오른쪽 그리퍼 열기 → 오른팔 X축 복귀 → "
            "오른팔 attention 초기 자세 복귀 → "
            "오른팔 관절 고정 + 왼손 단독 world 반시계 90도 회전과 배치 위치 "
            "(0, 0, 0.77) 동시 이동 → 왼쪽 그리퍼 열기 → "
            "왼팔 Z축 +0.09 m 리니어 이격 → 0.5초 정착 → "
            "양팔 attention 초기 자세 복귀"
        )
        return True


class MoveItFullPickPlanner(DualArmSynchronizedPlanner):
    """전체 모션에서 Gazebo 물체 결합 처리만 제거한 독립 planner."""

    # 부모 생성자와 전체 시퀀스의 fixed-joint 호출을 실제 명령이 없는
    # no-op으로 바꿉니다. gz CLI나 a/b 모델이 없어도 실행됩니다.
    def _set_all_fixed_joints(self, command):
        return True

    def _publish_fixed_joint_command(self, controller_name, command):
        return True

    def _publish_b_a_fixed_joint_command(self, command):
        return True

    def _snap_and_attach_fixed_joint(self, controller_name):
        return True

    def _verify_grasp_models_exist(self):
        self.get_logger().info(
            "MoveIt 모드: Gazebo a/b 모델 및 fixed joint 확인 생략"
        )
        return True

    def _move_grippers(self, definitions, target, duration, label):
        """모든 gripper goal을 먼저 보내 좌우를 동시에 움직입니다."""
        send_futures = {}
        for controller_name, joint_names in definitions.items():
            client = self.gripper_clients[controller_name]
            if not client.wait_for_server(timeout_sec=5.0):
                self.get_logger().error(
                    f"{controller_name} 액션 서버를 찾지 못했습니다."
                )
                return False

            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(joint_names)
            point = JointTrajectoryPoint()
            point.positions = [float(target)] * len(joint_names)
            point.velocities = [0.0] * len(joint_names)
            point.time_from_start = seconds_to_duration(duration)
            goal.trajectory.points = [point]
            send_futures[controller_name] = client.send_goal_async(goal)

        goal_handles = {}
        for controller_name, future in send_futures.items():
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            handle = future.result() if future.done() else None
            if handle is None or not handle.accepted:
                self.get_logger().error(
                    f"{label}: {controller_name} 목표가 거부되었습니다."
                )
                return False
            goal_handles[controller_name] = handle

        result_futures = {
            name: handle.get_result_async()
            for name, handle in goal_handles.items()
        }
        for controller_name, future in result_futures.items():
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=float(duration) + 10.0
            )
            wrapped = future.result() if future.done() else None
            if wrapped is None or (
                wrapped.result.error_code
                != FollowJointTrajectory.Result.SUCCESSFUL
            ):
                self.get_logger().error(
                    f"{label}: {controller_name} 실행 실패"
                )
                return False

        self.get_logger().info(
            f"{label} 동시 완료: target={float(target):.3f} m"
        )
        return True

    def close_both_grippers(self):
        return self._move_grippers(
            {
                CTRL_LEFT_GRIPPER: (
                    "L_gripper_joint1", "L_gripper_joint2"
                ),
                CTRL_RIGHT_GRIPPER: (
                    "R_gripper_joint1", "R_gripper_joint2"
                ),
            },
            GRIPPER_CLOSE_POSITION,
            GRIPPER_MOVE_DURATION,
            "양쪽 그리퍼 닫기",
        )

    def _open_right_gripper(self):
        return self._move_grippers(
            {
                CTRL_RIGHT_GRIPPER: (
                    "R_gripper_joint1", "R_gripper_joint2"
                )
            },
            GRIPPER_OPEN_POSITION,
            GRIPPER_OPEN_DURATION,
            "오른쪽 그리퍼 열기",
        )

    def _open_left_gripper(self):
        return self._move_grippers(
            {
                CTRL_LEFT_GRIPPER: (
                    "L_gripper_joint1", "L_gripper_joint2"
                )
            },
            GRIPPER_OPEN_POSITION,
            GRIPPER_OPEN_DURATION,
            "왼쪽 그리퍼 열기",
        )


def main():
    rclpy.init()
    node = MoveItFullPickPlanner()

    try:
        success = node.execute_synchronized_motion()
        if not success:
            node.get_logger().error("전체 MoveIt pick 동작 실패")
    except KeyboardInterrupt:
        node.get_logger().warn("사용자에 의해 종료되었습니다.")
    finally:
        node.shutdown_contact_bridge()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
