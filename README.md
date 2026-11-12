# SMART 듀얼암 AI 스마트 조립 시스템 — 2026 MECA KOREA CUP

| 항목 | 내용 |
|---|---|
| 대회 | **2026 MECA KOREA CUP** (주최: 한국미쓰비시전기오토메이션) |
| 기간 | 2026-07-23 ~ 2026-08-06 |
| 결과 | **스마트제조혁신상** (2026-08-06) |
| 작품 | 듀얼암 AI 스마트 조립 시스템: 지그 없이 두 팔로 부품 A·B를 집어 조립하고, YOLO로 OK/NG를 검사 |
| 팀 | SMART (동양미래대 로봇자동화공학부) |

**한 줄 요약:** 카메라 픽셀 좌표를 로봇 좌표로 바꾸고, 왼팔은 B·오른팔은 A를 동시에 집습니다. 두 부품을 X축으로 끼운 뒤 90° 돌려 내려놓는 듀얼암 동작을 MoveIt 2(TRAC-IK, Pilz LIN)로 계획하고, Gazebo Sim(gz_ros2_control)에서 검증했습니다.

---

## 1. 시스템 구성과 내 역할

**로봇 (smart 상체, `src/smart`)**

| 구성 | 내용 |
|---|---|
| 몸통 | `spine_joint` 승강(prismatic, 0 ~ 0.3 m), `head_joint`(revolute, 제어하지 않음) |
| 팔 | 좌우 각 **7자유도**: `*_shoulder_joint1/2`, `*_elbow_joint`, `*_arm_joint`, `*_wrist_joint1/2/3` |
| 그리퍼 | 좌우 각 2-finger prismatic (`*_gripper_joint1/2`, -0.04 ~ 0.001 m) |
| MoveIt 그룹 | `dual_arm`(spine + left_arm + right_arm, 15 DOF), `left_arm`, `right_arm`(TRAC-IK), `left_gripper`, `right_gripper` |
| 컨트롤러 | `dual_arm_controller`, `left/right_arm_controller`, `left/right_gripper_controller`(JointTrajectory), `left/right_gripper_effort_controller`(JointGroupEffort), `joint_state_broadcaster` |
| 시뮬레이션 | Gazebo Sim + gz_ros2_control. `smart_gazebo.urdf`에 그리퍼 접촉 센서 4개와 그리퍼–부품 `DetachableJoint`가 들어 있음 |
| 플래너 | OMPL(RRTConnect, 자유 이동) + Pilz Industrial Motion Planner(LIN, 직선 하강·상승·조립) |

**실제 설비 (대회 현장):** MELSEC iQ-R PLC(R02CPU, RD77MS2 심플 모션), MR-J5 서보, GOT2000 HMI, Cognex IS2001 카메라, 컨베이어.

**domon 담당:** 듀얼암 로봇 제어(URDF, MoveIt 설정, Gazebo 연동, 듀얼암 동기 pick/assembly/place 스크립트)와 PLC 프로그래밍(`plc/`). 비전(YOLO), GUI, PLC↔ROS 통신, HMI는 팀원 담당이라 이 저장소에는 없습니다.

---

## 2. 폴더 구조

| 경로 | 내용 |
|---|---|
| `src/smart/` | URDF 패키지: `urdf/smart.urdf`(MoveIt용), `urdf/smart_gazebo.urdf`(Gazebo용: ros2_control, 접촉 센서, DetachableJoint), `robot.sdf`, `world/depot.sdf`, `config/gz_ros2_controllers.yaml`, `launch/gazebo.launch.py`, 메시 46개 |
| `src/smart_moveit_config/` | MoveIt 2 설정(SRDF, TRAC-IK, joint_limits, Pilz 한계값)과 직접 작성한 `launch/gazebo_moveit.launch.py`(Gazebo + 컨트롤러 + move_group + RViz 일괄 실행) |
| `src/props/` | Gazebo/Planning Scene용 소품 패키지: `platf`(작업대), `a_cy`(부품 A), `b_cy`(부품 B, B-A 조립 DetachableJoint) |
| `scripts/` | 대회 최종 동작 코드 `pick_mov_me.py`와 보조 스크립트 |
| `plc/` | GX Works3 PLC 프로젝트 `MECA_V3_0802.gx3` ([plc/README.md](plc/README.md)) |
| `history/` | 이전 버전 스냅샷 (`COLCON_IGNORE`로 빌드에서 제외) |
| `docs/SOURCES.md` | 파일별 출처, 소유, 날짜, 제외 목록 |

**scripts/**

| 파일 | 날짜 | 역할 |
|---|---|---|
| `pick_mov_me.py` | 08-04 | **최종본.** 카메라→로봇 좌표 변환(`img2rviz`), 양팔 동기 pick → X축 조립 → 회전·배치, 단계별 실패 코드 |
| `attention_mov.py` | 08-02 | MoveIt(`dual_arm`)으로 준비(attention) 자세 이동. 시작할 때 `dual_arm_controller`로 전환 |
| `attention.py` | 07-26 | 같은 준비 자세를 FollowJointTrajectory로 직접 보내는 버전(그리퍼 열기와 Gazebo 실린더 삭제 포함) |
| `gripper_topic.py` | 08-01 | `/gripper_signal`(`left_open` 등)을 받아 로그로 출력하는 수신 노드. 외부 장치 연동용 신호 확인 |
| `cy_spwan.py` | 07-31 | `a_cy`/`b_cy`를 Gazebo에 스폰(위치와 yaw는 상단 상수나 `--a-x` 같은 인자로 지정), B-A 조립 joint 초기 detach |
| `platf_sp.py` | 07-24 | 작업대를 Gazebo와 MoveIt Planning Scene에 함께 등록 |
| `platf_sp_mov.py` | 07-31 | 작업대를 MoveIt Planning Scene collision으로만 등록 |

---

## 3. 작업 순서와 실패 코드 (`scripts/pick_mov_me.py`)

`execute_synchronized_motion()`은 아래 순서로 실행합니다. 처음에 읽은 `spine_joint` 값을 전체 동작 동안 고정하고, 좌우 궤적은 공통 시간축으로 합친 뒤 `dual_arm_controller` 하나로 실행합니다.

| 단계 | 동작 | 실패 시 반환값 |
|---|---|---|
| 1 | `img2rviz`: camera1(오른쪽, 부품 A)과 camera2(왼쪽, 부품 B)의 픽셀 X/Y, 높이 Z, 회전각을 `base_link` 좌표로 변환 (1280×960 영상 → 약 0.307 × 0.226 m) | `-1` FAIL_IMG2RVIZ |
| 2 | `calculrate_pre_pose`: 파지 자세(고정 RPY + 카메라 yaw 보정)와 +Z 0.07 m 위 접근점 계산, `dual_arm` 및 그리퍼 컨트롤러 활성화 | `-2` FAIL_CAL_POSE |
| 3 | 양팔 동시 접근 (MoveGroup, `dual_arm`) | `-3` FAIL_APPROACH_POSE |
| 4 | 양쪽 그리퍼 열기 | `-6` (코드상 FAIL_GRAP_TARGET 반환) |
| 5 | 양팔 Pilz LIN 직선 하강 0.07 m | `-5` FAIL_MOVE_DOWN |
| 6 | 양쪽 그리퍼 닫기 (-0.015 m) | `-6` FAIL_GRAP_TARGET |
| 7 | 양팔 LIN 상승 (접근점 복귀) | `-7` FAIL_MOVE_UP |
| 8 | 조립 준비 로그 출력 (별도 동작 없음) | (`-8` FAIL_PRE_ASSEMBLY는 정의만 있음) |
| 9 | `check_assembly`: IK로 검증한 고정 조립 준비 관절 자세로 이동한 뒤 조립 목표 계산. 최종 B–A 중심 X 간격은 0.100 m이고, 왼팔이 0.050 m 더 움직임 | `-9` FAIL_CHECK_ASSEMBLY |
| 10 | 양팔 X축 LIN 조립 이동 | `-10` FAIL_ASSEMBLY |
| 11 | 오른쪽 그리퍼 열기 (부품 A 놓기) | `-11` FAIL_OPEN_RIGHT_GRIPPER |
| 12 | 오른팔 X -0.150 m LIN 후퇴 → 오른팔 attention 자세 | `-12` FAIL_MOVE_RIGHT_ARM_LINEAR_BACK |
| 13 | 오른팔을 고정한 채 왼손을 월드 yaw 90° 회전하며 (0.0, -0.015, 0.77) m에 배치 → 왼쪽 그리퍼 열기 | `-13` FAIL_PLACE_PART |
| 14 | 왼팔 Z +0.06 m 직선 복귀(roll 4~7° 후보 탐색) → 양팔 attention 자세 | `-14` FAIL_LEFT_ARM_RETURN |
| 완료 | `ALL_DONE` 로그 | `1` PASS_ALL |

`FAIL_OPEN_GRIPPER(-4)`는 정의만 있고 쓰이지 않습니다. `main()`은 -4, -6, -7에 대해서는 에러 로그를 출력하지 않습니다.

---

## 4. 버전 계보

| 날짜 (KST) | 위치 | 변화 |
|---|---|---|
| 07-21 ~ 07-25 | `history/2026-07-21_props-sw2urdf-export/` | 작업대·실린더 A/B를 SolidWorks에서 URDF로 내보낸 원본(ROS 1 catkin 형식) |
| 07-23 | `history/2026-07-23_backup/` | 첫 백업. smart URDF + MoveIt 설정(KDL IK, 그룹 `left_hand`/`right_hand`), `gazebo_moveit.launch.py` 초안 |
| 07-24 ~ 07-27 | `history/2026-07-26_gazebo/` | IK를 TRAC-IK로 교체, 그룹명을 `left_gripper`/`right_gripper`로 변경. `smart_gazebo.urdf`에 그리퍼 접촉 센서와 DetachableJoint 추가. 소품을 ROS 2 패키지로 정리. `pick_a_b.py`(Gazebo 접촉 기반 attach)와 `cy_spwan.py` 첫 버전 |
| 07-31 | `history/2026-07-31_expo-scripts/` | `pick_a_b.py`에 타겟 yaw 입력 추가. `pick_mov.py`에 MoveIt 전용 planner 클래스와 Pilz LIN 도입(Gazebo 접촉 로직은 유지). `attention_mov.py` 첫 버전 |
| 07-31 ~ 08-02 | `src/` | 손목3 관절 한계 ±1.7 → ±1.5708 rad, `joint_limits.yaml`에 위치 제한 추가, IK timeout 0.2 → 0.03 s, Gazebo 컨트롤러 경로 허용오차 1.0 → 5.0, goal_time 2 → 5 s |
| 08-02 | `plc/` | PLC 프로젝트 `MECA_V3_0802` |
| 08-03 11:26 | `history/2026-08-03_meca-scripts/pick_mov.py` | Gazebo 접촉·attach 로직 제거. MoveIt + ros2_control만 쓰는 구조로 바꾸고 카메라 픽셀 상수 추가 |
| 08-03 13:24 | `history/2026-08-03_meca-scripts/pick_mov_meca.py` | `img2rviz`, 단계별 함수 분리, 실패 코드 -1 ~ -14 |
| 08-03 | `history/2026-08-03_plllll/` | 작업대 1-link 재내보내기(메시 변경). 스크립트에서는 쓰지 않음 |
| **08-04 10:31** | **`scripts/pick_mov_me.py`** | 오른쪽 yaw 기준 변경, Cartesian 최소 비율 0.95 → 0.90, 오른팔 후퇴 뒤 attention 복귀 추가. **대회 최종본.** 팀 통합 패키지에서는 이 파일과 99% 같은 사본으로 실행했음 |
| 08-18 / 09-27 | `history/2026-09-27_local-after-competition/` | 대회 후 로컬 수정본. attention 자세 변경(shoulder2/wrist1 1.309 → 1.745 rad, elbow 0 → -0.524 rad), 접근 거리 0.07 → 0.09 m, `attention_mov.py` 부동소수 허용오차 추가, `cy_spwan.py`에 카메라 픽셀 입력과 그리퍼 joint 초기 detach 추가 |

로컬 `~/ros2_ws/src`의 `pick_a_b.py`와 `pick_mov.py`는 대회본에 cuMotion 백엔드 스위치(`motion_backend.gpu_pipeline()`)만 더한 것입니다. cuMotion은 다른 저장소에서 다루므로 여기에는 넣지 않았습니다.

---

## 5. 실행 방법

ROS 2 **Jazzy** + Gazebo Sim(Harmonic)에서 사용했습니다(Python 3.12). 필요한 패키지: `moveit`, `trac_ik_kinematics_plugin`, `gz_ros2_control`, `ros_gz_sim`, `ros_gz_bridge`, `joint_trajectory_controller`, `effort_controllers`.

```bash
# 0) 빌드: src/ 아래 5개 패키지(smart, smart_moveit_config, platf, a_cy, b_cy)
mkdir -p ~/meca_ws && cd ~/meca_ws
cp -r <이 저장소>/src ./src          # history/는 COLCON_IGNORE로 제외됨
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 1) Gazebo + gz_ros2_control + move_group + RViz를 한 번에 실행 (world: smart/world/depot.sdf)
ros2 launch smart_moveit_config gazebo_moveit.launch.py
#    MoveIt만 확인할 때: ros2 launch smart_moveit_config demo.launch.py
#    Gazebo만 실행할 때: ros2 launch smart gazebo.launch.py

# 2) 소품 배치 (새 터미널, 같은 workspace source)
python3 <이 저장소>/scripts/platf_sp.py      # 작업대: Gazebo + Planning Scene
python3 <이 저장소>/scripts/cy_spwan.py      # 부품 A/B 실린더를 Gazebo에 스폰

# 3) 준비 자세
python3 <이 저장소>/scripts/attention_mov.py

# 4) (선택) 그리퍼 신호 확인
python3 <이 저장소>/scripts/gripper_topic.py

# 5) 듀얼암 pick → 조립 → 배치
python3 <이 저장소>/scripts/pick_mov_me.py
```

- `scripts/`의 파일은 ROS 패키지 노드가 아니라 단독 스크립트입니다. workspace를 source한 셸에서 `python3`로 실행합니다.
- `pick_mov_me.py` 자체는 Gazebo의 접촉 센서나 fixed-joint attach를 쓰지 않습니다(MoveIt + ros2_control만 사용). 그 방식의 Gazebo 버전은 `history/2026-07-31_expo-scripts/pick_a_b.py`입니다.
- Gazebo에서 A·B 부품을 집어 조립하는 데모 영상(`a,b_pick&place.mp4`, 07-27)은 domon의 개인 Drive에 있고, 저장소에는 넣지 않았습니다.

---

## 6. 알려진 문제와 빠진 것

- **카메라 입력이 하드코딩되어 있습니다.** `pick_mov_me.py`는 `execute_synchronized_motion()` 안의 `camera1_dict`/`camera2_dict`에 고정된 픽셀 값을 씁니다. 실제 비전(YOLO, Cognex) 결과를 받는 부분은 팀 통합 코드에 있어서 여기에는 없습니다. 파일 상단의 `camera1_degree = -1.0` 같은 모듈 상수는 `img2rviz()`에서 쓰이지 않습니다.
- **코드상 결함(원본 유지):** `check_assembly()`는 고정 조립 자세 이동에 실패하면 튜플 대신 `False`만 반환합니다. 그래서 호출부에서 언패킹 오류가 납니다. 4단계 실패도 `-4`가 아니라 `-6`을 반환합니다.
- **하드코딩된 경로:** `platf_sp.py`/`platf_sp_mov.py`는 패키지를 못 찾으면 `~/ros2_ws/src/<package>`를 대신 찾습니다. 여러 스크립트의 오류 메시지가 `~/ros2_ws/install/setup.bash`와 `/opt/ros/jazzy`를 가리킵니다. `src/smart/launch/gazebo.launch.py`의 주석에는 `/home/dohyeon/ros2_ws/...` 예시 경로가 있습니다. Gazebo world 이름은 `depot`으로 고정되어 있습니다(`attention.py`).
- **패키지 메타데이터:** `smart`와 props의 `package.xml`/`setup.py`에는 템플릿에서 가져온 maintainer(`ros-industrial`)와 `TODO` 설명이 그대로 있습니다. URDF 머리말의 이메일은 SolidWorks URDF Exporter 저작자 표기입니다.
- `smart_moveit_config/package.xml`은 `warehouse_ros_mongo`에 의존합니다. 배포판에 따라 패키지가 없어 `rosdep install`이 실패할 수 있습니다. 실행에는 쓰지 않습니다.
- `history/2026-07-26_gazebo/smart/meshes`와 `history/2026-07-21_props-sw2urdf-export/*/meshes`는 최종본과 같아서 생략했습니다. 이 두 스냅샷은 그대로는 빌드나 표시가 되지 않습니다. `history/2026-07-21_…`과 `history/2026-08-03_plllll`은 ROS 1 catkin 형식입니다.
- 소스 확인 결과: `src/`의 SRDF, ros2_control xacro, `moveit_controllers.yaml`, `ros2_controllers.yaml`, `gz_ros2_controllers.yaml`, `joint_limits.yaml`, `initial_positions.yaml`에 나오는 관절·링크 이름은 모두 `smart.urdf`에 있습니다. `smart.urdf.xacro`는 `$(find smart)/urdf/smart.urdf`를, `gazebo_moveit.launch.py`는 `smart` 패키지의 `smart_gazebo.urdf`를 참조해 패키지 이름도 맞습니다. 이 환경에서 `colcon build`를 실제로 돌려 보지는 않았습니다.
- PLC 프로젝트는 GX Works3 전용 바이너리입니다. 팀원이 올린 다른 버전과 HMI 화면 파일은 넣지 않았습니다.
