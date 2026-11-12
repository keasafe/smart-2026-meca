# 출처 표 (SOURCES)

- 날짜는 파일 수정 시각(KST)입니다. Drive 원본의 ModTime은 UTC라 9시간 차이가 납니다.
- 드라이브 표기: **2026_PROJECT** = 팀 공유 폴더 `2026_PROJECT`, **2025EXPO** = 팀 공유 폴더 `2025EXPO`, **개인 Drive** = domon 개인 Drive 루트, **로컬** = `/home/dohyeon/ros2_ws/src`.
- 이 저장소의 파일은 모두 domon이 작성하고 소유한 파일입니다. 팀원이 올린 URDF/MoveIt 사본("teammate-uploaded copy")은 찾아봤지만 `MECA/`와 `dongulee/dongulee/MECA/` 어디에도 없어서 넣지 않았습니다.
- 코드는 원본 그대로입니다(바이트 단위 동일). 제외한 것은 `__pycache__`/`*.pyc`와 SolidWorks `export.log`뿐입니다.

## 포함한 파일

| 저장소 경로 | 출처 | 소유 | 수정일 (KST) | 비고 |
|---|---|---|---|---|
| `src/smart/` | 2026_PROJECT `MECA/smart/` (dir `1yCLq8LQLBR0GKT1dmj-bDi-zsQAk2rhQ`) | domon | 07-23 ~ 08-02 16:13 | URDF 패키지(ament_python). 메시 46개. `launch/__pycache__` 제외 |
| `src/smart_moveit_config/` | 2026_PROJECT `MECA/smart_moveit_config/` (dir `1a3Ow5uMeEd34PQnijzYaiYBAyvxmbnY6`) | domon | 07-24 ~ 08-02 16:13 | MoveIt 2 설정 + 직접 작성한 `gazebo_moveit.launch.py`. `launch/__pycache__` 제외 |
| `src/props/platf/` | 2025EXPO `가제보용/platf/` | domon | 07-21 ~ 07-26 | 작업대(플랫폼) ROS 2 패키지 |
| `src/props/a_cy/` | 2025EXPO `가제보용/a_cy/` | domon | 07-22 ~ 07-26 | 부품 A 실린더 |
| `src/props/b_cy/` | 2025EXPO `가제보용/b_cy/` | domon | 07-22 ~ 07-26 | 부품 B 실린더 (B-A 조립 DetachableJoint 포함) |
| `scripts/pick_mov_me.py` | 2026_PROJECT `MECA/pick_mov_me.py` (`1aX5h4VXernCT004qD40YoyyMJBG974bR`) | domon | 08-04 10:31 | **대회 최종본** |
| `scripts/attention_mov.py` | 2026_PROJECT `MECA/attention_mov.py` (`1Wnfy5HERrPRpHmmTlKlmnrFMZ6_B9q97`) | domon | 08-02 16:16 | |
| `scripts/gripper_topic.py` | 2026_PROJECT `MECA/gripper_topic.py` (`1P3C4f6qRmxaKpmrF282TCA-b3x2dTTTS`) | domon | 08-01 17:40 | 로컬 파일과 동일 |
| `scripts/attention.py` | 2025EXPO `attention.py` (`1XfbbL4tMjujYuQADKwq2MeuTjRtr09tu`) | domon | 07-26 21:53 | 로컬 파일과 동일 |
| `scripts/cy_spwan.py` | 2025EXPO `cy_spwan.py` (`1EClgon1G3aaWgUdAVmDVzfOqPpfMtFwk`) | domon | 07-31 19:36 | 대회 기간 마지막 버전 |
| `scripts/platf_sp.py` | 2025EXPO `가제보용/platf_sp.py` (`14Nsjs0gCJbtvvV4M0QtH_hPvEwUC5EDG`) | domon | 07-24 16:08 | 로컬 파일과 동일 |
| `scripts/platf_sp_mov.py` | 2025EXPO `platf_sp_mov.py` (`1tz0hhN2iiyCQ8G7WU7ZVd2qUyxrGbuoH`) | domon | 07-31 23:41 | 로컬 파일과 동일 |
| `plc/MECA_V3_0802.gx3` | 2026_PROJECT `MECA/MECA_V3_0802.gx3` (`1ST-Fx_L4690fjRRsCKzEcjEuRfgTUgdY`) | domon | 08-02 13:45 | 개인 Drive 루트에도 같은 크기의 사본이 있음 |
| `history/2026-07-21_props-sw2urdf-export/platf/` | 개인 Drive `platf.zip` | domon | 07-21 10:45 | SolidWorks→URDF 원본(ROS 1 catkin). 메시는 `src/props/platf`와 md5가 같아 생략 |
| `history/2026-07-21_props-sw2urdf-export/a_cy/`, `b_cy/` | 개인 Drive `a_cy.zip`, `b_cy.zip` | domon | 07-25 08:21 | 위와 같음 (메시 md5 동일하여 생략) |
| `history/2026-07-23_backup/` | 개인 Drive `백업.zip` (07-23 22:36) | domon | 07-21 ~ 07-23 | smart + smart_moveit_config 첫 백업. 메시는 최종본과 달라 포함 |
| `history/2026-07-26_gazebo/smart/`, `smart_moveit_config/` | 2025EXPO `가제보용/smart` (`1IY58Fah_R0Bg12SG9v1ujvx2RhEIPIRL`), `가제보용/smart_moveit_config` (`1t3QGwPnUezsYcxEaCSShyUk9oMvANVpx`) | domon | 07-23 ~ 07-27 03:05 | 메시는 `src/smart/meshes`와 크기·수정시각이 모두 같아 생략 |
| `history/2026-07-26_gazebo/pick_a_b.py` | 2025EXPO `가제보용/pick_a_b.py` (`1e1d8FAM8zbWTBfMafSrANdSibO5ElRCs`) | domon | 07-27 02:57 | Gazebo 전용 첫 버전 |
| `history/2026-07-26_gazebo/cy_spwan.py` | 2025EXPO `가제보용/cy_spwan.py` (`1q_7gBLQieYdaJ-rtrn1pS1RE7nfFxmm-`) | domon | 07-26 20:45 | |
| `history/2026-07-31_expo-scripts/pick_a_b.py` | 2025EXPO `pick_a_b.py` (`1WW0OC_6J83D5h60fRmQqOViAVD8Wh91m`) | domon | 07-31 19:36 | 로컬 `.cumotion_runtime/original_clients/pick_a_b.py`와 동일 |
| `history/2026-07-31_expo-scripts/pick_mov.py` | 2025EXPO `pick_mov.py` (`1K0iri486tsb3Oa7MQPL7QlXs6mrBcgZ8`) | domon | 08-01 00:07 | |
| `history/2026-07-31_expo-scripts/attention_mov.py` | 2025EXPO `attention_mov.py` (`12B5PoezQnE7odUKO9tQSg0UMzyStHsUd`) | domon | 07-31 21:31 | |
| `history/2026-08-03_meca-scripts/pick_mov.py` | 2026_PROJECT `MECA/pick_mov.py` (`1sFBztFlSnEAR1HFyvAErTzYrzeGnqOfU`) | domon | 08-03 11:26 | 로컬 `original_clients/pick_mov.py`와 동일 |
| `history/2026-08-03_meca-scripts/pick_mov_meca.py` | 2026_PROJECT `MECA/pick_mov_meca.py` (`1YKmT5hF-S4WywukplYDhCmp13wBiL_mv`) | domon | 08-03 13:24 | |
| `history/2026-08-03_plllll/plllll/` | 2026_PROJECT `plllll/` (dir `1feVpwnS1aIsDaAa6e4SvKinQyOHbQbqC`) | domon | 08-03 17:28 | 1-link 플랫폼 재내보내기(ROS 1 catkin). 스크립트에서 쓰지 않음 |
| `history/2026-09-27_local-after-competition/pick_mov_me.py` | 로컬 `.cumotion_runtime/original_clients/pick_mov_me.py` | domon | 09-27 12:37 (스냅샷 시각) | cuMotion 스위치를 넣기 직전의 로컬 사본. 대회본과는 파라미터가 다름 |
| `history/2026-09-27_local-after-competition/attention_mov.py` | 로컬 `.cumotion_runtime/original_clients/attention_mov.py` | domon | 09-27 12:37 (스냅샷 시각) | 위와 같음 |
| `history/2026-09-27_local-after-competition/cy_spwan.py` | 로컬 `cy_spwan.py` | domon | 08-18 17:27 | 대회 후 수정본 |

## 로컬 파일과 비교한 결과

| 로컬 파일 (`~/ros2_ws/src/`) | 대회본과의 차이 | 처리 |
|---|---|---|
| `pick_a_b.py`, `pick_mov.py` | `motion_backend` import와 `gpu_pipeline()`/`gpu_planner()` 래핑(cuMotion 스위치)만 추가됨 | 넣지 않음 (cuMotion은 다른 저장소에서 다룸) |
| `pick_mov_me.py`, `attention_mov.py` | cuMotion 스위치 + 대회 후 파라미터 변경 | cuMotion 이전 사본(`original_clients/`)만 `history/2026-09-27_…`에 넣음 |
| `cy_spwan.py` (08-18) | 카메라 픽셀 입력과 그리퍼 fixed joint 초기 detach 추가 | `history/2026-09-27_…`에 넣음 |
| `attention.py`, `gripper_topic.py`, `platf_sp.py`, `platf_sp_mov.py` | 동일 | — |

## 넣지 않은 것

| 대상 | 이유 |
|---|---|
| `MECA/본선/` (재학증명서·발표자료·사진 등) | 문서류이고 개인정보가 들어 있음 |
| `MECA/pick_mov (1).py`, `MECA/pick_mov (2).py`, `dongulee/…` (GUI, PLC 통신, 모터 노드, `pick_back_up.py` 등) | 팀원이 올린 코드 |
| `MECA/MECA_V3.gx3`, `MECA/MECA_V3_0803.gx3`, `MECA/*.GTX`, GOT 설치 파일 | 팀원 소유 PLC/HMI 파일과 설치 프로그램 |
| `MECA/사진/`, `MECA/AI관제/`, `*.pptx`, `*.mp4` | 사진·발표자료·영상 |
| 2025EXPO `asm_tt`, `greeeeeeep` | 팀원이 다시 내보낸 사본 |
| 개인 Drive `컨베이어.zip`, `정신차려 (181)` | SolidWorks CAD 원본 |
| 개인 Drive `a,b_pick&place.mp4` (07-27, 약 3.7 MB) | 영상이라 제외. Gazebo pick&place 데모 영상이 따로 있다는 것만 README에 적음 |
| SolidWorks `export.log` (platf/a_cy/b_cy/plllll) | 내보내기 도구 로그이고 Windows 사용자 경로가 들어 있음 |
| `history/2026-07-26_gazebo/smart/meshes`, `history/2026-07-21_props-sw2urdf-export/*/meshes` | 최종본과 동일해서 중복 제거 |
| `__pycache__/`, `*.pyc` | 빌드 산출물 |
