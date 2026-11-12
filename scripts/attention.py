#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
dual_arm_align_with_controller_switch.py

실행 순서:
1. /controller_manager/list_controllers로 현재 컨트롤러 상태 확인
2. 다음 개별 컨트롤러 비활성화
   - left_arm_controller
   - right_arm_controller
3. dual_arm_controller 활성화
4. /dual_arm_controller/follow_joint_trajectory 액션으로 목표 자세 전송
5. 지정된 자세로 spine과 양팔 정렬

실행:
    python3 dual_arm_align_with_controller_switch.py
"""

import subprocess
import sys
import time
from typing import Dict, List

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from controller_manager_msgs.srv import ListControllers, SwitchController
from trajectory_msgs.msg import JointTrajectoryPoint


# ============================================================
# 사용자 설정
# ============================================================

CONTROLLER_MANAGER_NAME = "/controller_manager"
DUAL_ARM_CONTROLLER = "dual_arm_controller"
LEFT_GRIPPER_CONTROLLER = "left_gripper_controller"
RIGHT_GRIPPER_CONTROLLER = "right_gripper_controller"
LEFT_GRIPPER_EFFORT_CONTROLLER = "left_gripper_effort_controller"
RIGHT_GRIPPER_EFFORT_CONTROLLER = "right_gripper_effort_controller"

GRIPPER_JOINTS = {
    LEFT_GRIPPER_CONTROLLER: [
        "L_gripper_joint1",
        "L_gripper_joint2",
    ],
    RIGHT_GRIPPER_CONTROLLER: [
        "R_gripper_joint1",
        "R_gripper_joint2",
    ],
}

# dual_arm_controller를 켜기 전에 끌 컨트롤러
CONTROLLERS_TO_DEACTIVATE = [
    "left_arm_controller",
    "right_arm_controller",
    LEFT_GRIPPER_EFFORT_CONTROLLER,
    RIGHT_GRIPPER_EFFORT_CONTROLLER,
]

# 목표 자세까지 이동하는 시간 [초]
MOVE_DURATION_SEC = 0.2
GRIPPER_MOVE_DURATION_SEC = 0.2

# 서비스 및 액션 서버 대기 시간 [초]
SERVICE_WAIT_SEC = 10.0
ACTION_SERVER_WAIT_SEC = 10.0

# 컨트롤러 전환 자체의 제한 시간 [초]
SWITCH_TIMEOUT_SEC = 10.0

# pick_a_b.py가 생성한 Gazebo DetachableJoint를 attention 동작 전에
# 해제하고, 실린더를 삭제한 다음 attention 자세로 복귀합니다.
FIXED_JOINT_DETACH_TOPICS = [
    "/assembly/b_a_fixed_joint/detach",
    "/smart/left_gripper/fixed_joint/detach",
    "/smart/right_gripper/fixed_joint/detach",
]
GZ_COMMAND_TIMEOUT_SEC = 3.0
FIXED_JOINT_DETACH_SETTLE_SEC = 0.5
EXECUTION_WALL_TIMEOUT_SEC = 30.0
GAZEBO_WORLD_NAME = "depot"
CYLINDER_MODEL_NAMES = ["a_cylinder", "b_cylinder"]
MODEL_REMOVE_SETTLE_SEC = 0.5


# ============================================================
# dual_arm_controller 관절 순서
#
# 반드시 ros2_controllers.yaml의
# dual_arm_controller.ros__parameters.joints 순서와 같아야 합니다.
# ============================================================

JOINT_NAMES: List[str] = [
    "spine_joint",

    "L_shoulder_joint1",
    "L_shoulder_joint2",
    "L_elbow_joint",
    "L_arm_joint",
    "L_wrist_joint1",
    "L_wrist_joint2",
    "L_wrist_joint3",

    "R_shoulder_joint1",
    "R_shoulder_joint2",
    "R_elbow_joint",
    "R_arm_joint",
    "R_wrist_joint1",
    "R_wrist_joint2",
    "R_wrist_joint3",
]


# ============================================================
# 목표 관절각 [rad]
# ============================================================

TARGET_POSITIONS: List[float] = [
    0.200,           # spine_joint

    0.0,            # L_shoulder_joint1
    1.308997,       # L_shoulder_joint2  =  75도
    0.0,            # L_elbow_joint
    1.745329,       # L_arm_joint        = 100도
    1.308997,       # L_wrist_joint1     =  75도
    0.0,            # L_wrist_joint2
    1.570796,       # L_wrist_joint3     =  90도

    0.0,            # R_shoulder_joint1
    -1.308997,      # R_shoulder_joint2  = -75도
    0.0,            # R_elbow_joint
    -1.745329,      # R_arm_joint        = -100도
    -1.308997,      # R_wrist_joint1     = -75도
    0.0,            # R_wrist_joint2
    1.570796,       # R_wrist_joint3     =  90도
]


class DualArmAlignNode(Node):
    """컨트롤러를 전환한 뒤 dual arm 정렬 목표를 전송하는 노드."""

    def __init__(self) -> None:
        super().__init__("dual_arm_align_with_controller_switch")

        self._validate_settings()

        list_service_name = (
            f"{CONTROLLER_MANAGER_NAME}/list_controllers"
        )
        switch_service_name = (
            f"{CONTROLLER_MANAGER_NAME}/switch_controller"
        )
        action_name = (
            f"/{DUAL_ARM_CONTROLLER}/follow_joint_trajectory"
        )

        self._list_controllers_client = self.create_client(
            ListControllers,
            list_service_name,
        )

        self._switch_controller_client = self.create_client(
            SwitchController,
            switch_service_name,
        )

        self._action_client = ActionClient(
            self,
            FollowJointTrajectory,
            action_name,
        )

        self._gripper_action_clients = {
            controller_name: ActionClient(
                self,
                FollowJointTrajectory,
                f"/{controller_name}/follow_joint_trajectory",
            )
            for controller_name in GRIPPER_JOINTS
        }

        self._goal_handle = None
        self._finished = False
        self._success = False
        self._pending_gripper_results = set()
        self._gripper_failed = False

        self.get_logger().info(
            f"컨트롤러 목록 서비스: {list_service_name}"
        )
        self.get_logger().info(
            f"컨트롤러 전환 서비스: {switch_service_name}"
        )
        self.get_logger().info(
            f"궤적 액션: {action_name}"
        )

    def _validate_settings(self) -> None:
        """설정값의 기본 오류를 확인합니다."""
        if len(JOINT_NAMES) != len(TARGET_POSITIONS):
            raise ValueError(
                "JOINT_NAMES와 TARGET_POSITIONS의 개수가 다릅니다. "
                f"JOINT_NAMES={len(JOINT_NAMES)}, "
                f"TARGET_POSITIONS={len(TARGET_POSITIONS)}"
            )

        if MOVE_DURATION_SEC <= 0.0:
            raise ValueError(
                "MOVE_DURATION_SEC는 0보다 커야 합니다."
            )

        if SWITCH_TIMEOUT_SEC <= 0.0:
            raise ValueError(
                "SWITCH_TIMEOUT_SEC는 0보다 커야 합니다."
            )

    def prepare_and_execute(self) -> bool:
        """
        컨트롤러 상태 확인을 시작합니다.

        실제 흐름은 비동기 콜백에서 이어집니다.
        """
        if not self._detach_grasped_objects():
            self._set_finished(False)
            return False

        if not self._delete_cylinder_models():
            self._set_finished(False)
            return False

        self.get_logger().info(
            "컨트롤러 상태를 확인합니다."
        )

        if not self._list_controllers_client.wait_for_service(
            timeout_sec=SERVICE_WAIT_SEC
        ):
            self.get_logger().error(
                f"{CONTROLLER_MANAGER_NAME}/list_controllers "
                "서비스를 찾지 못했습니다."
            )
            self._set_finished(False)
            return False

        if not self._switch_controller_client.wait_for_service(
            timeout_sec=SERVICE_WAIT_SEC
        ):
            self.get_logger().error(
                f"{CONTROLLER_MANAGER_NAME}/switch_controller "
                "서비스를 찾지 못했습니다."
            )
            self._set_finished(False)
            return False

        request = ListControllers.Request()
        future = self._list_controllers_client.call_async(request)
        future.add_done_callback(
            self._list_controllers_callback
        )

        return True

    def _detach_grasped_objects(self) -> bool:
        """양쪽 실린더 fixed joint를 해제한 뒤 정렬을 시작합니다."""
        try:
            list_result = subprocess.run(
                ["gz", "topic", "-l"],
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                timeout=GZ_COMMAND_TIMEOUT_SEC,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(
                f"Gazebo fixed joint 토픽 확인 실패: {exc}"
            )
            return False

        if list_result.returncode != 0:
            detail = list_result.stderr.strip() or list_result.stdout.strip()
            self.get_logger().error(
                f"Gazebo 토픽 목록 조회 실패: {detail}"
            )
            return False

        available_topics = set(list_result.stdout.splitlines())
        missing_topics = [
            topic
            for topic in FIXED_JOINT_DETACH_TOPICS
            if topic not in available_topics
        ]
        if missing_topics:
            self.get_logger().error(
                "fixed joint detach 토픽을 찾지 못했습니다: "
                + ", ".join(missing_topics)
            )
            return False

        self.get_logger().info(
            "attention 동작 전 양쪽 실린더 fixed joint 해제 시작"
        )
        for topic in FIXED_JOINT_DETACH_TOPICS:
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
                    timeout=GZ_COMMAND_TIMEOUT_SEC,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.get_logger().error(
                    f"fixed joint detach 실행 실패 ({topic}): {exc}"
                )
                return False

            if result.returncode != 0:
                detail = result.stderr.strip() or result.stdout.strip()
                self.get_logger().error(
                    f"fixed joint detach 발행 실패 ({topic}): {detail}"
                )
                return False

            self.get_logger().info(f"fixed joint detach 완료: {topic}")

        time.sleep(FIXED_JOINT_DETACH_SETTLE_SEC)
        self.get_logger().info("양쪽 실린더 fixed joint 해제 반영 완료")
        return True

    def _list_controllers_callback(self, future) -> None:
        """현재 컨트롤러 상태를 확인하고 필요한 전환 목록을 만듭니다."""
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"컨트롤러 목록 조회 실패: {exc}"
            )
            self._set_finished(False)
            return

        controller_states: Dict[str, str] = {
            controller.name: controller.state
            for controller in response.controller
        }

        self.get_logger().info("현재 컨트롤러 상태:")

        relevant_controllers = (
            [DUAL_ARM_CONTROLLER]
            + list(GRIPPER_JOINTS)
            + CONTROLLERS_TO_DEACTIVATE
        )

        for controller_name in relevant_controllers:
            state = controller_states.get(
                controller_name,
                "not_loaded",
            )
            self.get_logger().info(
                f"  {controller_name}: {state}"
            )

        # 현재 active인 개별 컨트롤러만 끕니다.
        deactivate_controllers = [
            controller_name
            for controller_name in CONTROLLERS_TO_DEACTIVATE
            if controller_states.get(controller_name) == "active"
        ]

        dual_arm_state = controller_states.get(
            DUAL_ARM_CONTROLLER
        )

        if dual_arm_state is None:
            self.get_logger().error(
                f"{DUAL_ARM_CONTROLLER}가 controller_manager에 "
                "로드되어 있지 않습니다."
            )
            self.get_logger().error(
                "ros2 control list_controllers 명령으로 "
                "컨트롤러 로드 상태를 확인하세요."
            )
            self._set_finished(False)
            return

        missing_gripper_controllers = [
            controller_name
            for controller_name in GRIPPER_JOINTS
            if controller_states.get(controller_name) is None
        ]
        if missing_gripper_controllers:
            self.get_logger().error(
                "다음 그리퍼 컨트롤러가 로드되어 있지 않습니다: "
                f"{missing_gripper_controllers}"
            )
            self._set_finished(False)
            return

        # dual_arm_controller가 이미 active이면 다시 활성화 요청하지 않습니다.
        activate_controllers = []

        if dual_arm_state != "active":
            activate_controllers.append(
                DUAL_ARM_CONTROLLER
            )

        activate_controllers.extend(
            controller_name
            for controller_name in GRIPPER_JOINTS
            if controller_states.get(controller_name) != "active"
        )

        if not deactivate_controllers and not activate_controllers:
            self.get_logger().info(
                "이미 개별 컨트롤러는 비활성 상태이고 "
                "dual_arm_controller는 active 상태입니다."
            )
            self._send_alignment_goal()
            return

        self._switch_controllers(
            activate_controllers=activate_controllers,
            deactivate_controllers=deactivate_controllers,
        )

    def _switch_controllers(
        self,
        activate_controllers: List[str],
        deactivate_controllers: List[str],
    ) -> None:
        """controller_manager의 SwitchController 서비스를 호출합니다."""
        self.get_logger().info(
            "컨트롤러 전환을 요청합니다."
        )
        self.get_logger().info(
            f"  활성화: {activate_controllers}"
        )
        self.get_logger().info(
            f"  비활성화: {deactivate_controllers}"
        )

        request = SwitchController.Request()

        request.activate_controllers = activate_controllers
        request.deactivate_controllers = deactivate_controllers

        # 요청한 전환 중 하나라도 실패하면 전체 전환을 실패로 처리
        request.strictness = SwitchController.Request.STRICT

        # Jazzy에서 지원하는 가능한 빠른 활성화 옵션
        request.activate_asap = True

        timeout_sec = int(SWITCH_TIMEOUT_SEC)
        timeout_nanosec = int(
            (SWITCH_TIMEOUT_SEC - timeout_sec)
            * 1_000_000_000
        )

        request.timeout = Duration(
            sec=timeout_sec,
            nanosec=timeout_nanosec,
        )

        future = self._switch_controller_client.call_async(
            request
        )
        future.add_done_callback(
            self._switch_controller_callback
        )

    def _switch_controller_callback(self, future) -> None:
        """컨트롤러 전환 결과를 확인합니다."""
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"컨트롤러 전환 서비스 호출 실패: {exc}"
            )
            self._set_finished(False)
            return

        if not response.ok:
            self.get_logger().error(
                "컨트롤러 전환에 실패했습니다."
            )
            self.get_logger().error(
                "관절을 공유하는 컨트롤러가 남아 있는지, "
                "dual_arm_controller가 로드되어 있는지 확인하세요."
            )
            self._set_finished(False)
            return

        self.get_logger().info(
            "컨트롤러 전환 성공:"
        )
        self.get_logger().info(
            "  left_arm_controller 비활성화"
        )
        self.get_logger().info(
            "  right_arm_controller 비활성화"
        )
        self.get_logger().info(
            "  dual_arm_controller 활성화"
        )
        self.get_logger().info(
            "  좌우 gripper controller 활성화"
        )

        # 실제 상태를 한 번 더 확인한 후 목표를 전송합니다.
        self._verify_controller_states()

    def _verify_controller_states(self) -> None:
        """전환 이후 컨트롤러 상태를 다시 조회합니다."""
        request = ListControllers.Request()
        future = self._list_controllers_client.call_async(
            request
        )
        future.add_done_callback(
            self._verify_controller_states_callback
        )

    def _verify_controller_states_callback(self, future) -> None:
        """dual_arm_controller가 실제 active인지 검증합니다."""
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"전환 후 상태 확인 실패: {exc}"
            )
            self._set_finished(False)
            return

        controller_states = {
            controller.name: controller.state
            for controller in response.controller
        }

        dual_arm_state = controller_states.get(
            DUAL_ARM_CONTROLLER,
            "not_loaded",
        )

        if dual_arm_state != "active":
            self.get_logger().error(
                f"{DUAL_ARM_CONTROLLER} 상태가 active가 아닙니다: "
                f"{dual_arm_state}"
            )
            self._set_finished(False)
            return

        inactive_gripper_controllers = [
            controller_name
            for controller_name in GRIPPER_JOINTS
            if controller_states.get(controller_name) != "active"
        ]
        if inactive_gripper_controllers:
            self.get_logger().error(
                "다음 그리퍼 컨트롤러가 active가 아닙니다: "
                f"{inactive_gripper_controllers}"
            )
            self._set_finished(False)
            return

        still_active = [
            controller_name
            for controller_name in CONTROLLERS_TO_DEACTIVATE
            if controller_states.get(controller_name) == "active"
        ]

        if still_active:
            self.get_logger().error(
                "다음 개별 컨트롤러가 아직 active입니다: "
                f"{still_active}"
            )
            self._set_finished(False)
            return

        self.get_logger().info(
            "전환 상태 검증 완료: dual_arm_controller=active"
        )

        self._send_alignment_goal()

    def _send_alignment_goal(self) -> None:
        """dual_arm_controller에 관절 정렬 목표를 보냅니다."""
        self.get_logger().info(
            f"액션 서버를 기다립니다: "
            f"/{DUAL_ARM_CONTROLLER}/follow_joint_trajectory"
        )

        if not self._action_client.wait_for_server(
            timeout_sec=ACTION_SERVER_WAIT_SEC
        ):
            self.get_logger().error(
                f"/{DUAL_ARM_CONTROLLER}/follow_joint_trajectory "
                "액션 서버를 찾지 못했습니다."
            )
            self._set_finished(False)
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = JOINT_NAMES
        # 0.1초 고속 복귀에서는 초기 tracking lag가 기본 controller
        # path tolerance(0.1 rad)를 넘을 수 있으므로 이 목표에만 넓은
        # 경로 허용오차를 적용합니다. 최종 goal tolerance는 controller
        # 설정을 그대로 사용합니다.
        goal_msg.path_tolerance = []
        for joint_name in JOINT_NAMES:
            tolerance = JointTolerance()
            tolerance.name = joint_name
            tolerance.position = 3.2
            tolerance.velocity = 0.0
            tolerance.acceleration = 0.0
            goal_msg.path_tolerance.append(tolerance)

        point = JointTrajectoryPoint()
        point.positions = TARGET_POSITIONS
        point.velocities = [0.0] * len(JOINT_NAMES)

        duration_sec = int(MOVE_DURATION_SEC)
        duration_nanosec = int(
            (MOVE_DURATION_SEC - duration_sec)
            * 1_000_000_000
        )

        point.time_from_start = Duration(
            sec=duration_sec,
            nanosec=duration_nanosec,
        )

        goal_msg.trajectory.points = [point]

        self.get_logger().info(
            "다음 목표 관절각을 전송합니다."
        )

        for joint_name, target_position in zip(
            JOINT_NAMES,
            TARGET_POSITIONS,
        ):
            self.get_logger().info(
                f"  {joint_name}: "
                f"{target_position:.9f} rad"
            )

        send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback,
        )
        send_goal_future.add_done_callback(
            self._goal_response_callback
        )

    def _goal_response_callback(self, future) -> None:
        """목표 수락 여부를 확인합니다."""
        try:
            self._goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"목표 전송 실패: {exc}"
            )
            self._set_finished(False)
            return

        if not self._goal_handle.accepted:
            self.get_logger().error(
                f"{DUAL_ARM_CONTROLLER}가 목표를 거부했습니다."
            )
            self._set_finished(False)
            return

        self.get_logger().info(
            "목표가 수락되었습니다. 정렬을 시작합니다."
        )

        result_future = (
            self._goal_handle.get_result_async()
        )
        result_future.add_done_callback(
            self._result_callback
        )

    def _feedback_callback(self, feedback_msg) -> None:
        """실행 중 대표 관절의 현재 위치를 표시합니다."""
        feedback = feedback_msg.feedback

        if not feedback.actual.positions:
            return

        actual_spine = feedback.actual.positions[0]

        self.get_logger().info(
            f"이동 중: spine_joint="
            f"{actual_spine:.4f} rad",
            throttle_duration_sec=1.0,
        )

    def _result_callback(self, future) -> None:
        """궤적 실행 결과를 처리합니다."""
        try:
            wrapped_result = future.result()
            result = wrapped_result.result
        except Exception as exc:
            self.get_logger().error(
                f"실행 결과 수신 실패: {exc}"
            )
            self._set_finished(False)
            return

        if (
            result.error_code
            == FollowJointTrajectory.Result.SUCCESSFUL
        ):
            self.get_logger().info(
                "정렬 완료: 모든 dual arm 관절이 "
                "목표 자세로 이동했습니다."
            )
            self._send_gripper_zero_goals()
            return

        self.get_logger().error(
            "정렬 실패: "
            f"error_code={result.error_code}, "
            f"error_string='{result.error_string}'"
        )
        self._set_finished(False)

    def _send_gripper_zero_goals(self) -> None:
        """좌우 그리퍼의 네 관절을 모두 0.0 위치로 복귀시킵니다."""
        for controller_name, client in self._gripper_action_clients.items():
            if not client.wait_for_server(
                timeout_sec=ACTION_SERVER_WAIT_SEC
            ):
                self.get_logger().error(
                    f"/{controller_name}/follow_joint_trajectory "
                    "액션 서버를 찾지 못했습니다."
                )
                self._set_finished(False)
                return

        self._pending_gripper_results = set(GRIPPER_JOINTS)
        self._gripper_failed = False

        for controller_name, joint_names in GRIPPER_JOINTS.items():
            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory.joint_names = joint_names

            point = JointTrajectoryPoint()
            point.positions = [0.0, 0.0]
            point.velocities = [0.0, 0.0]

            duration_sec = int(GRIPPER_MOVE_DURATION_SEC)
            duration_nanosec = int(
                (GRIPPER_MOVE_DURATION_SEC - duration_sec)
                * 1_000_000_000
            )
            point.time_from_start = Duration(
                sec=duration_sec,
                nanosec=duration_nanosec,
            )
            goal_msg.trajectory.points = [point]

            self.get_logger().info(
                f"{controller_name}: {joint_names}를 모두 0.0으로 복귀"
            )
            future = self._gripper_action_clients[
                controller_name
            ].send_goal_async(goal_msg)
            future.add_done_callback(
                lambda done_future, name=controller_name:
                self._gripper_goal_response_callback(name, done_future)
            )

    def _gripper_goal_response_callback(
        self,
        controller_name: str,
        future,
    ) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"{controller_name} 목표 전송 실패: {exc}"
            )
            self._finish_gripper_result(controller_name, False)
            return

        if not goal_handle.accepted:
            self.get_logger().error(
                f"{controller_name}가 0.0 복귀 목표를 거부했습니다."
            )
            self._finish_gripper_result(controller_name, False)
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done_future, name=controller_name:
            self._gripper_result_callback(name, done_future)
        )

    def _gripper_result_callback(
        self,
        controller_name: str,
        future,
    ) -> None:
        try:
            wrapped_result = future.result()
            result = wrapped_result.result
            success = (
                result.error_code
                == FollowJointTrajectory.Result.SUCCESSFUL
            )
            if not success:
                self.get_logger().error(
                    f"{controller_name} 복귀 실패: "
                    f"error_code={result.error_code}, "
                    f"error_string='{result.error_string}'"
                )
        except Exception as exc:
            self.get_logger().error(
                f"{controller_name} 실행 결과 수신 실패: {exc}"
            )
            success = False

        self._finish_gripper_result(controller_name, success)

    def _finish_gripper_result(
        self,
        controller_name: str,
        success: bool,
    ) -> None:
        if controller_name not in self._pending_gripper_results:
            return

        self._pending_gripper_results.remove(controller_name)
        self._gripper_failed = self._gripper_failed or not success

        if self._pending_gripper_results:
            return

        if self._gripper_failed:
            self._set_finished(False)
            return

        self.get_logger().info(
            "attention 자세 및 좌우 그리퍼 0.0 복귀 완료"
        )
        self._set_finished(True)

    def _delete_cylinder_models(self) -> bool:
        """fixed joint 해제 직후, 팔을 움직이기 전에 실린더를 삭제합니다."""
        service = f"/world/{GAZEBO_WORLD_NAME}/remove"
        self.get_logger().info(
            "fixed joint 해제 완료: 팔 이동 전 실린더 삭제 시작"
        )

        for model_name in CYLINDER_MODEL_NAMES:
            request = f'name: "{model_name}" type: MODEL'
            try:
                result = subprocess.run(
                    [
                        "gz",
                        "service",
                        "-s",
                        service,
                        "--reqtype",
                        "gz.msgs.Entity",
                        "--reptype",
                        "gz.msgs.Boolean",
                        "--timeout",
                        str(int(GZ_COMMAND_TIMEOUT_SEC * 1000.0)),
                        "--req",
                        request,
                    ],
                    text=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    check=False,
                    timeout=GZ_COMMAND_TIMEOUT_SEC + 1.0,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.get_logger().error(
                    f"Gazebo 모델 삭제 실패 ({model_name}): {exc}"
                )
                return False

            output = (result.stdout + result.stderr).strip()
            if result.returncode != 0 or "data: true" not in output.lower():
                self.get_logger().error(
                    f"Gazebo 모델 삭제 서비스 실패 ({model_name}): "
                    f"{output}"
                )
                return False

            self.get_logger().info(
                f"Gazebo 실린더 삭제 완료: {model_name}"
            )

        time.sleep(MODEL_REMOVE_SETTLE_SEC)
        self.get_logger().info("a_cylinder, b_cylinder 삭제 반영 완료")
        return True

    def _set_finished(self, success: bool) -> None:
        self._success = success
        self._finished = True

    def cancel_active_goal(self) -> None:
        """시간 초과 시 진행 중인 dual-arm trajectory를 취소합니다."""
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()

    @property
    def finished(self) -> bool:
        return self._finished

    @property
    def success(self) -> bool:
        return self._success


def main(args=None) -> None:
    rclpy.init(args=args)

    node = None
    exit_code = 1

    try:
        node = DualArmAlignNode()

        started = node.prepare_and_execute()

        if started:
            execution_deadline = (
                time.monotonic() + EXECUTION_WALL_TIMEOUT_SEC
            )
            while rclpy.ok() and not node.finished:
                rclpy.spin_once(
                    node,
                    timeout_sec=0.1,
                )
                if time.monotonic() >= execution_deadline:
                    node.get_logger().error(
                        "attention 전체 실행 제한시간을 초과해 "
                        "진행 중인 trajectory를 취소합니다."
                    )
                    node.cancel_active_goal()
                    node._set_finished(False)

            exit_code = 0 if node.success else 1

    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning(
                "사용자가 프로그램을 중단했습니다."
            )
        exit_code = 130

    except Exception as exc:
        if node is not None:
            node.get_logger().error(
                f"예외 발생: {exc}"
            )
        else:
            print(
                f"노드 생성 전 예외 발생: {exc}",
                file=sys.stderr,
            )

        exit_code = 1

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
