#!/usr/bin/env python3

import math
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
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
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

# 외부 카메라 입력: 픽셀 X/Y, 월드 Z[m], Z축 회전각[deg]
# 왼쪽 타겟은 camera2, 오른쪽 타겟은 camera1에서 받습니다.
camera2_X = 685
camera2_Y = 419
camera2_Z = 0.758
camera2_degree = 1.0
camera1_X = 655
camera1_Y = 423
camera1_Z = 0.758
camera1_degree = -170.0

# 카메라 픽셀 좌표를 base_link 월드 좌표[m]로 변환합니다.
# 식의 50 mm는 월드 좌표 단위에 맞춰 0.05 m로 변환합니다.
# left:  x = X / 307,       -y = (Y / 226) - 0.05
# right: -x = (1280-X)/308, -y = (Y / 232) - 0.05
left_target = (
    ((307.0/ 1280.0)*0.001)*camera2_X,
    -(((226.0/ 960)*0.001)*camera2_Y) + 0.02,
    # -(((226.0/ 960)*0.001)*camera2_Y) - 0.025,
    camera2_Z,
    camera2_degree,
)
right_target = (
    -((308.0/ 1280.0)*0.001)*(1280.0 - camera1_X),
    -(((232.0/ 960)*0.001)*camera1_Y) + 0.02,
    # -(((232.0/ 960)*0.001)*camera1_Y) - 0.025,
    camera1_Z,
    camera1_degree,
)

# 변환 후 파지 목표: (X, Y, Z, 외부 프로그램의 Z축 회전각[deg])
# 왼쪽은 외부 0도, 오른쪽은 외부 -180도가 강제 Yaw 기준입니다.
# 기준각에서 변한 방향과 반대 방향으로 Yaw를 보정합니다.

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
LEFT_POST_PLACE_RETREAT_Y = 0.00
LEFT_POST_PLACE_RETREAT_Z = 0.06
LEFT_POST_PLACE_ROLL_CANDIDATES_DEG = (4.0, 5.0, 6.0, 7.0)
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
# 고정자세세
ASSEMBLY_PREP_JOINT_POSITIONS = {
    "spine_joint": 0.200345183,
    "L_shoulder_joint1": -0.591210695,
    "L_shoulder_joint2": 0.758755611,
    "L_elbow_joint": 0.791604333,
    "L_arm_joint": 1.660350025,
    "L_wrist_joint1": 0.949984152,
    "L_wrist_joint2": 0.759887270,
    "L_wrist_joint3": 1.570799947,
    "R_shoulder_joint1": -0.718497471,
    "R_shoulder_joint2": -0.556151048,
    "R_elbow_joint": 0.948862423,
    "R_arm_joint": -1.568974112,
    "R_wrist_joint1": -0.901155772,
    "R_wrist_joint2": -0.934113326,
    "R_wrist_joint3": 1.570799947,
}
LEFT_POST_ASSEMBLY_WORLD_YAW_ROTATION = math.pi / 2.0
LEFT_PLACE_TIME_SCALE = 2.0
# 회전 완료 후 왼손 TCP가 조립체를 내려놓을 위치입니다.
LEFT_PLACE_TARGET = (0.0, -0.015, 0.77)
WAIT_BEFORE_LINEAR = 1.0
WAIT_BEFORE_GRIP = 2.0
WAIT_AFTER_GRIP = 1.0

GRIPPER_CLOSE_POSITION = -0.015
GRIPPER_MOVE_DURATION = 2.0
GRIPPER_OPEN_DURATION = 2.0
GRIPPER_OPEN_POSITION = 0.000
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
RIGHT_WRIST3_ASSEMBLY_START_MAX = 1.5707

# dual_arm_controller 직접 실행 설정
TRAJECTORY_GOAL_TIMEOUT = 5.0
TRAJECTORY_RESULT_MARGIN = 15.0
TRAJECTORY_START_DELAY = 0.10

# 양쪽 Cartesian 경로가 모두 이 비율 이상일 때만 실행합니다.
# 안전을 위해 기본값은 완전 경로에 가까운 0.95입니다.
MIN_CARTESIAN_FRACTION = 0.95
# 파지 후 상승은 곧바로 고정 조립 준비 자세로 재계획하므로 완전한
# 70 mm 도달이 필수는 아닙니다. 충돌 없이 90% 이상 이격되면 실행합니다.
MIN_LIFT_CARTESIAN_FRACTION = 0.90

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
        self.latest_joint_positions = {}

        self.gripper_signal_publisher = self.create_publisher(
            String,
            "/gripper_signal",
            10,
        )

        self.joint_state_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_callback,
            20,
        )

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

        self._wait_for_interfaces()

    def _publish_gripper_signal(self, controller_name, is_open):
        side = (
            "left"
            if controller_name == CTRL_LEFT_GRIPPER
            else "right"
        )
        state = "open" if is_open else "closed"
        message = String()
        message.data = f"{side}_{state}"
        self.gripper_signal_publisher.publish(message)
        self.get_logger().info(
            f"그리퍼 step 신호 발행: {message.data}"
        )

    def _joint_state_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.latest_joint_positions[name] = float(position)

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

        # goal_constraints의 관절 제약은 도착점에만 적용됩니다. OMPL이
        # 중간 경로에서 spine을 움직이지 못하도록 현재(또는 지정된)
        # spine 위치를 별도의 path constraint로도 고정합니다.
        locked_spine = (
            float(spine_target)
            if spine_target is not None
            else self.get_current_joint_position(SPINE_JOINT)
        )
        if locked_spine is None:
            return False
        spine_path_constraints = Constraints()
        spine_path_constraints.name = "spine_locked_for_entire_path"
        spine_path_constraint = JointConstraint()
        spine_path_constraint.joint_name = SPINE_JOINT
        spine_path_constraint.position = locked_spine
        spine_path_constraint.tolerance_above = SPINE_LOCK_TOLERANCE
        spine_path_constraint.tolerance_below = SPINE_LOCK_TOLERANCE
        spine_path_constraint.weight = 1.0
        spine_path_constraints.joint_constraints.append(spine_path_constraint)
        request.path_constraints = spine_path_constraints

        # 조립 준비 IK에서는 직전 상승 동작으로 오른쪽 wrist3가 URDF
        # 상한(1.7 rad)을 미세하게 넘는 경우가 있습니다. MoveIt이
        # START_STATE_INVALID로 거부하지 않도록 시작 상태만 상한 안쪽으로
        # 보정합니다. 최초 접근 IK에는 적용하지 않습니다.
        if (
            spine_target is not None
            and "R_wrist_joint3" in self.latest_joint_positions
        ):
            current_right_wrist3 = float(
                self.latest_joint_positions["R_wrist_joint3"]
            )
            if current_right_wrist3 > RIGHT_WRIST3_ASSEMBLY_START_MAX:
                request.start_state.joint_state.name = ["R_wrist_joint3"]
                request.start_state.joint_state.position = [
                    RIGHT_WRIST3_ASSEMBLY_START_MAX
                ]
                self.get_logger().warn(
                    "조립 IK 시작 상태 R_wrist_joint3 보정: "
                    f"{current_right_wrist3:.12f} → "
                    f"{RIGHT_WRIST3_ASSEMBLY_START_MAX:.12f} rad"
                )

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
            spine_constraint.position = locked_spine
            spine_constraint.tolerance_above = SPINE_LOCK_TOLERANCE
            spine_constraint.tolerance_below = SPINE_LOCK_TOLERANCE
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

    def move_both_to_fixed_assembly_pose(self):
        locked_spine = self.get_current_joint_position(SPINE_JOINT)
        if locked_spine is None:
            return False

        goal = MoveGroup.Goal()
        request: MotionPlanRequest = goal.request
        request.group_name = DUAL_GROUP
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnectkConfigDefault"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 1.0
        request.max_acceleration_scaling_factor = 1.0
        request.start_state.is_diff = True

        # 조립 준비 자세의 spine 목표가 경로 중간에도 유지되도록 합니다.
        # goal constraint만 사용하면 OMPL은 시작/끝 사이에서 spine을
        # 임의로 움직였다가 되돌릴 수 있습니다.
        spine_path_constraints = Constraints()
        spine_path_constraints.name = "spine_locked_for_entire_path"
        spine_path_constraint = JointConstraint()
        spine_path_constraint.joint_name = SPINE_JOINT
        spine_path_constraint.position = float(locked_spine)
        spine_path_constraint.tolerance_above = SPINE_LOCK_TOLERANCE
        spine_path_constraint.tolerance_below = SPINE_LOCK_TOLERANCE
        spine_path_constraint.weight = 1.0
        spine_path_constraints.joint_constraints.append(spine_path_constraint)
        request.path_constraints = spine_path_constraints

        constraints = Constraints()
        constraints.name = "fixed_assembly_prep_joint_pose"
        for joint_name, position in ASSEMBLY_PREP_JOINT_POSITIONS.items():
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint_name
            # 조립 준비 자세에서도 spine은 현재 위치에서 전혀 움직이지
            # 않아야 하므로 저장된 기준값 대신 실행 직전 실측값을 목표로
            # 사용합니다. 팔 관절 목표만 설정된 준비 자세로 이동합니다.
            joint_constraint.position = (
                float(locked_spine)
                if joint_name == SPINE_JOINT
                else float(position)
            )
            joint_constraint.tolerance_above = 0.0001
            joint_constraint.tolerance_below = 0.0001
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)
        request.goal_constraints = [constraints]

        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("고정 조립 준비 자세 목표가 거부되었습니다.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        if wrapped_result is None or wrapped_result.result.error_code.val != 1:
            error_code = (
                wrapped_result.result.error_code.val
                if wrapped_result is not None else "none"
            )
            self.get_logger().error(
                f"고정 조립 준비 자세 이동 실패: error_code={error_code}"
            )
            return False

        self.get_logger().info(
            "고정 조립 준비 관절 자세 이동 성공: "
            f"{SPINE_JOINT}={locked_spine:.6f} rad 전체 경로 고정"
        )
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

    def move_left_linear_retreat_holding_right(self, y_distance, z_distance):
        """후퇴 가능한 roll을 찾아 왼팔 TCP를 Y-Z 대각선 이동합니다."""
        locked_spine = self.get_current_joint_position(SPINE_JOINT)
        if locked_spine is None:
            return False
        left_start = self.lookup_current_pose(LEFT_EE_LINK)
        if left_start is None:
            return False

        start_quaternion = (
            left_start.orientation.x,
            left_start.orientation.y,
            left_start.orientation.z,
            left_start.orientation.w,
        )
        left_robot_trajectory = None
        selected_roll_deg = None
        for roll_deg in LEFT_POST_PLACE_ROLL_CANDIDATES_DEG:
            world_roll_delta = rpy_to_quaternion(
                math.radians(float(roll_deg)),
                0.0,
                0.0,
            )
            target_quaternion = quaternion_normalize(
                quaternion_multiply(world_roll_delta, start_quaternion)
            )
            left_target = self._make_pose(
                (
                    left_start.position.x,
                    left_start.position.y + float(y_distance),
                    left_start.position.z + float(z_distance),
                ),
                target_quaternion,
            )
            self.get_logger().info(
                "왼팔 대각선 후퇴 roll 후보 계획: "
                f"delta={float(roll_deg):+.1f} deg"
            )
            waypoints = self.make_linear_waypoints_to_pose(
                left_start,
                left_target,
            )
            left_robot_trajectory = self.compute_cartesian_path(
                LEFT_GROUP,
                LEFT_EE_LINK,
                waypoints,
                locked_spine,
            )
            if left_robot_trajectory is not None:
                selected_roll_deg = float(roll_deg)
                break

        if left_robot_trajectory is None:
            self.get_logger().error(
                "왼팔 대각선 후퇴에 가능한 roll 후보가 없습니다: "
                f"{LEFT_POST_PLACE_ROLL_CANDIDATES_DEG} deg"
            )
            return False

        self.get_logger().info(
            "왼팔 대각선 후퇴 roll 선택 완료: "
            f"delta={selected_roll_deg:+.1f} deg"
        )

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
            "왼팔 +Y/+Z 대각선 리니어 복귀: "
            f"궤적 시간 {LINEAR_MOVE_TIME_SCALE:.2f}배로 감속"
        )

        return self.execute_trajectory(
            full_trajectory,
            "왼팔 대각선 리니어 복귀 "
            f"(Y +{float(y_distance):.3f}, Z +{float(z_distance):.3f}, "
            f"roll {selected_roll_deg:+.1f} deg)",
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
        min_fraction=MIN_CARTESIAN_FRACTION,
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
                    min_fraction=min_fraction,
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
                min_fraction=min_fraction,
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
        min_fraction=MIN_CARTESIAN_FRACTION,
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
        request.avoid_collisions = True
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
        if response.fraction < float(min_fraction) or point_count == 0:
            self.get_logger().error(
                f"{group_name} Cartesian fallback 실패: "
                f"fraction={response.fraction:.3f}, "
                f"required={float(min_fraction):.3f}, points={point_count}"
            )
            return None

        self.get_logger().info(
            f"{group_name} Cartesian fallback 성공: "
            f"fraction={response.fraction:.3f}, "
            f"required={float(min_fraction):.3f}, points={point_count}"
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
        min_fraction=MIN_CARTESIAN_FRACTION,
        allow_partial_target=False,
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
            min_fraction=min_fraction,
        )
        if left_trajectory is None:
            return False

        right_trajectory = self.compute_cartesian_path(
            RIGHT_GROUP,
            RIGHT_EE_LINK,
            right_waypoints,
            locked_spine_position,
            min_fraction=min_fraction,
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
        if allow_partial_target:
            self.get_logger().info(
                f"{label}: 부분 Cartesian 경로 실행을 허용했으므로 "
                "최종 TCP 1 mm 검사를 생략합니다."
            )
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

    def execute_synchronized_motion(self):
        axis_vector = self._axis_vector(APPROACH_AXIS)
        if axis_vector is None:
            return False
        if APPROACH_DISTANCE <= 0.0:
            self.get_logger().error("APPROACH_DISTANCE는 0보다 커야 합니다.")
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

        # 파지 후 먼저 원래 접근 높이까지 Z축으로 직선 상승합니다.
        if not self.synchronized_linear_move(
            signed_distance=float(APPROACH_DISTANCE),
            label="양팔 리니어 상승 복귀",
            left_target_pose=left_approach_pose,
            right_target_pose=right_approach_pose,
            min_fraction=MIN_LIFT_CARTESIAN_FRACTION,
            allow_partial_target=True,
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
            "검증된 고정 조립 준비 자세 이동: "
            f"spine={ASSEMBLY_PREP_JOINT_POSITIONS[SPINE_JOINT]:.6f}"
        )
        if not self.move_both_to_fixed_assembly_pose():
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

        if not self._open_left_gripper():
            return False

        # 조립체를 놓은 뒤 오른팔과 spine은 그대로 유지하고 왼팔만
        # 검증된 월드 +Y/+Z 대각선 경로로 이동해 물체에서 이격합니다.
        if not self.move_left_linear_retreat_holding_right(
            LEFT_POST_PLACE_RETREAT_Y,
            LEFT_POST_PLACE_RETREAT_Z,
        ):
            return False

        self.get_logger().info(
            "왼팔 +Y/+Z 대각선 후퇴 후 정착 및 joint state 갱신 대기: "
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
            "왼팔 Y 고정 / Z +0.06 m, roll +4~+7도 탐색 리니어 이격 → "
            "0.5초 정착 → "
            "양팔 attention 초기 자세 복귀"
        )
        return True


class MoveItFullPickPlanner(DualArmSynchronizedPlanner):
    """MoveIt과 ros2_control만 사용하는 전체 pick planner."""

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
            self._publish_gripper_signal(
                controller_name,
                math.isclose(float(target), GRIPPER_OPEN_POSITION),
            )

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
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
