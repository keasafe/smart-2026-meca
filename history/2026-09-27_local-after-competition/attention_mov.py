#!/usr/bin/env python3
"""MoveIt을 이용해 로봇을 attention 자세로 이동한다.

Gazebo 모델과 fixed joint는 사용하지 않는다. 시작할 때 dual-arm
controller를 활성화하고, 실제 동작의 계획과 실행은 MoveIt이 담당한다.
"""

from typing import Dict

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState


DUAL_ARM_GROUP = "dual_arm"
LEFT_GRIPPER_GROUP = "left_gripper"
RIGHT_GRIPPER_GROUP = "right_gripper"
DUAL_ARM_CONTROLLER = "dual_arm_controller"
INDIVIDUAL_ARM_CONTROLLERS = (
    "left_arm_controller",
    "right_arm_controller",
)
CONTROLLER_MANAGER = "/controller_manager"
CONTROLLER_SWITCH_TIMEOUT = 10.0

# attention.py의 기존 목표 관절각 [rad]
DUAL_ARM_TARGETS: Dict[str, float] = {
    "spine_joint": 0.200,
    "L_shoulder_joint1": 0.0,
    "L_shoulder_joint2": 1.745329,
    "L_elbow_joint": -0.523599,
    "L_arm_joint": 1.745329,
    "L_wrist_joint1": 1.745329,
    "L_wrist_joint2": 0.0,
    "L_wrist_joint3": 1.570796,
    "R_shoulder_joint1": 0.0,
    "R_shoulder_joint2": -1.745329,
    "R_elbow_joint": -0.523599,
    "R_arm_joint": -1.745329,
    "R_wrist_joint1": -1.745329,
    "R_wrist_joint2": 0.0,
    "R_wrist_joint3": 1.570796,
}

LEFT_GRIPPER_TARGETS = {
    "L_gripper_joint1": 0.0,
    "L_gripper_joint2": 0.0,
}

RIGHT_GRIPPER_TARGETS = {
    "R_gripper_joint1": 0.0,
    "R_gripper_joint2": 0.0,
}

JOINT_TOLERANCE = 0.001
# 센서와 메시지 변환에서 생기는 미세한 부동소수점 차이는 같은 값으로
# 취급합니다. 실제 관절 오차나 관절 제한 초과는 계속 검출합니다.
FLOAT_EPSILON = 1.0e-4
FLOAT_DECIMAL_PLACES = 6
PLANNING_ATTEMPTS = 20
PLANNING_TIME = 15.0
VELOCITY_SCALE = 1.0
ACCELERATION_SCALE = 1.0
RIGHT_WRIST3_START_MAX = 1.5707


class MoveItAttention(Node):
    def __init__(self):
        super().__init__("attention_moveit")
        self.latest_joint_positions = {}
        self.joint_state_subscription = self.create_subscription(
            JointState,
            "/joint_states",
            self._joint_state_callback,
            20,
        )
        self.move_group = ActionClient(self, MoveGroup, "/move_action")
        self.list_controllers = self.create_client(
            ListControllers,
            f"{CONTROLLER_MANAGER}/list_controllers",
        )
        self.switch_controllers = self.create_client(
            SwitchController,
            f"{CONTROLLER_MANAGER}/switch_controller",
        )

    def _joint_state_callback(self, message):
        for name, position in zip(message.name, message.position):
            self.latest_joint_positions[name] = float(position)

    def activate_dual_arm_controller(self):
        """공유 관절의 개별 controller를 끄고 dual-arm을 활성화한다."""
        for client, service_name in (
            (self.list_controllers, "list_controllers"),
            (self.switch_controllers, "switch_controller"),
        ):
            if not client.wait_for_service(CONTROLLER_SWITCH_TIMEOUT):
                self.get_logger().error(
                    f"{CONTROLLER_MANAGER}/{service_name} 서비스를 "
                    "찾지 못했습니다."
                )
                return False

        list_future = self.list_controllers.call_async(
            ListControllers.Request()
        )
        rclpy.spin_until_future_complete(
            self, list_future, timeout_sec=CONTROLLER_SWITCH_TIMEOUT
        )
        response = list_future.result() if list_future.done() else None
        if response is None:
            self.get_logger().error("컨트롤러 목록 응답이 없습니다.")
            return False

        states = {
            controller.name: controller.state.lower()
            for controller in response.controller
        }
        if DUAL_ARM_CONTROLLER not in states:
            self.get_logger().error(
                f"{DUAL_ARM_CONTROLLER}가 로드되어 있지 않습니다."
            )
            return False

        deactivate = [
            name for name in INDIVIDUAL_ARM_CONTROLLERS
            if states.get(name) == "active"
        ]
        activate = (
            [] if states[DUAL_ARM_CONTROLLER] == "active"
            else [DUAL_ARM_CONTROLLER]
        )
        if not activate and not deactivate:
            self.get_logger().info("dual_arm_controller가 이미 active입니다.")
            return True

        request = SwitchController.Request()
        request.activate_controllers = activate
        request.deactivate_controllers = deactivate
        request.strictness = getattr(SwitchController.Request, "STRICT", 2)
        request.activate_asap = True
        request.timeout = Duration(
            sec=int(CONTROLLER_SWITCH_TIMEOUT), nanosec=0
        )
        self.get_logger().info(
            "컨트롤러 전환: "
            f"activate={activate}, deactivate={deactivate}"
        )

        switch_future = self.switch_controllers.call_async(request)
        rclpy.spin_until_future_complete(
            self,
            switch_future,
            timeout_sec=CONTROLLER_SWITCH_TIMEOUT + 2.0,
        )
        result = switch_future.result() if switch_future.done() else None
        if result is None or not result.ok:
            self.get_logger().error("dual_arm_controller 활성화 실패")
            return False

        self.get_logger().info("dual_arm_controller 활성화 완료")
        return True

    def wait_for_moveit(self):
        self.get_logger().info("MoveIt /move_action 서버를 기다립니다...")
        while rclpy.ok() and not self.move_group.wait_for_server(1.0):
            self.get_logger().info("  /move_action 대기 중")
        return rclpy.ok()

    @staticmethod
    def make_joint_constraints(name, targets):
        constraints = Constraints()
        constraints.name = name
        for joint_name, position in targets.items():
            joint = JointConstraint()
            joint.joint_name = joint_name
            joint.position = round(float(position), FLOAT_DECIMAL_PLACES)
            joint.tolerance_above = JOINT_TOLERANCE
            joint.tolerance_below = JOINT_TOLERANCE
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        return constraints

    def move_to_joint_targets(self, group_name, targets, label):
        goal = MoveGroup.Goal()
        request: MotionPlanRequest = goal.request
        request.group_name = group_name
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnectkConfigDefault"
        request.num_planning_attempts = PLANNING_ATTEMPTS
        request.allowed_planning_time = PLANNING_TIME
        request.max_velocity_scaling_factor = VELOCITY_SCALE
        request.max_acceleration_scaling_factor = ACCELERATION_SCALE
        request.start_state.is_diff = True
        if (
            group_name == DUAL_ARM_GROUP
            and "R_wrist_joint3" in self.latest_joint_positions
        ):
            current_right_wrist3 = self.latest_joint_positions[
                "R_wrist_joint3"
            ]
            if (
                current_right_wrist3
                > RIGHT_WRIST3_START_MAX + FLOAT_EPSILON
            ):
                request.start_state.joint_state.name = ["R_wrist_joint3"]
                request.start_state.joint_state.position = [
                    RIGHT_WRIST3_START_MAX
                ]
                self.get_logger().warn(
                    "attention IK 시작 상태 R_wrist_joint3 보정: "
                    f"{current_right_wrist3:.12f} → "
                    f"{RIGHT_WRIST3_START_MAX:.12f} rad"
                )
        request.goal_constraints = [
            self.make_joint_constraints(f"{group_name}_attention", targets)
        ]

        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True

        target_text = ", ".join(
            f"{name}={position:.6f}" for name, position in targets.items()
        )
        self.get_logger().info(f"{label} MoveIt 목표: {target_text}")

        send_future = self.move_group.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f"{label} 목표가 거부되었습니다.")
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error(f"{label} 실행 결과가 없습니다.")
            return False

        error_code = wrapped.result.error_code.val
        if error_code != 1:
            self.get_logger().error(
                f"{label} 계획/실행 실패: error_code={error_code}"
            )
            return False

        self.get_logger().info(f"{label} 완료")
        return True

    def run(self):
        if not self.activate_dual_arm_controller():
            return False
        if not self.wait_for_moveit():
            return False

        # 팔과 spine을 하나의 dual_arm 계획으로 동시에 이동한다.
        if not self.move_to_joint_targets(
            DUAL_ARM_GROUP,
            DUAL_ARM_TARGETS,
            "attention 양팔 자세 이동",
        ):
            return False

        # 원본 attention.py와 동일하게 양쪽 그리퍼도 0.0으로 복귀시키되,
        # 컨트롤러에 직접 보내지 않고 각각 MoveIt group으로 실행한다.
        if not self.move_to_joint_targets(
            LEFT_GRIPPER_GROUP,
            LEFT_GRIPPER_TARGETS,
            "왼쪽 그리퍼 열기",
        ):
            return False

        if not self.move_to_joint_targets(
            RIGHT_GRIPPER_GROUP,
            RIGHT_GRIPPER_TARGETS,
            "오른쪽 그리퍼 열기",
        ):
            return False

        self.get_logger().info("MoveIt attention 자세 복귀 완료")
        return True


def main(args=None):
    rclpy.init(args=args)
    node = MoveItAttention()
    try:
        if not node.run():
            node.get_logger().error("attention 동작을 완료하지 못했습니다.")
    except KeyboardInterrupt:
        node.get_logger().warn("사용자가 중단했습니다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
