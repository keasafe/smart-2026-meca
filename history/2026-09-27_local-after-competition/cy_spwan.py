#!/usr/bin/env python3

import argparse
import subprocess
import sys
import tempfile
import time
import math
from pathlib import Path
from typing import Optional

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)


# ============================================================
# A_CY / B_CY 스폰 설정
# ============================================================
# 위치 단위: m
# 회전 단위: degree
#
# 아래 값만 수정하면 각 모델의 스폰 위치와 각도를 바꿀 수 있습니다.
# YAW_DEG에는 외부 프로그램 기준 각도를 입력합니다.
# A: 외부 -180도 -> 스폰 -90도, 외부 -170도 -> 스폰 -100도
# B: 외부    0도 -> 스폰 -90도, 외부   10도 -> 스폰 -100도

# pick_a_b.py와 동일한 외부 타겟 형식: (X, Y, Z, yaw[deg])
# left_target은 B 실린더, right_target은 A 실린더로 소환합니다.
camera2_X = 685
camera2_Y = 1419
camera2_Z = 1.755
camera2_degree = 1.0
camera1_X = 655
camera1_Y = 1423
camera1_Z = 1.755
camera1_degree = -170.0

# 카메라 픽셀 좌표를 base_link 월드 좌표[m]로 변환합니다.
# 식의 50 mm는 월드 좌표 단위에 맞춰 0.05 m로 변환합니다.
# left:  x = X / 307,       -y = (Y / 226) - 0.05
# right: -x = (1280-X)/308, -y = (Y / 232) - 0.05
left_target = (
    ((307.0/ 1280.0)*0.001)*camera2_X,
    -(((226.0/ 960)*0.001)*camera2_Y) - 0.025,
    camera2_Z,
    camera2_degree,
)
right_target = (
    -((308.0/ 1280.0)*0.001)*(1280.0 - camera1_X),
    -(((232.0/ 960)*0.001)*camera1_Y) - 0.025,
    camera1_Z,
    camera1_degree,
)

# a_cy 스폰 위치: right_target
A_SPAWN_X = right_target[0]
A_SPAWN_Y = right_target[1]
A_SPAWN_Z = right_target[2]

# a_cy 스폰 각도
A_SPAWN_ROLL_DEG = 0.0
A_SPAWN_PITCH_DEG = 0.0
A_SPAWN_YAW_DEG = right_target[3]

# b_cy 스폰 위치: left_target
B_SPAWN_X = left_target[0]
B_SPAWN_Y = left_target[1]
B_SPAWN_Z = left_target[2]

# b_cy 스폰 각도
B_SPAWN_ROLL_DEG = 0.0
B_SPAWN_PITCH_DEG = 0.0
B_SPAWN_YAW_DEG = left_target[3]


def a_external_yaw_to_spawn_deg(external_yaw_deg: float) -> float:
    """A 실린더의 외부 yaw를 Gazebo 스폰 yaw로 변환합니다."""
    return -90.0 - (float(external_yaw_deg) + 180.0)


def b_external_yaw_to_spawn_deg(external_yaw_deg: float) -> float:
    """B 실린더의 외부 yaw를 Gazebo 스폰 yaw로 변환합니다."""
    return -90.0 - float(external_yaw_deg)


def get_package_share(package_name: str) -> Path:
    """
    설치된 ROS 2 패키지의 share 경로를 반환합니다.
    """
    try:
        return Path(
            get_package_share_directory(package_name)
        )
    except PackageNotFoundError as error:
        raise RuntimeError(
            f"ROS 2 패키지를 찾을 수 없습니다: {package_name}\n"
            "다음 명령을 먼저 실행했는지 확인하세요.\n"
            "source /opt/ros/jazzy/setup.bash\n"
            "source ~/ros2_ws/install/setup.bash"
        ) from error


def find_description_file(
    package_name: str,
    preferred_filename: Optional[str] = None,
) -> Path:
    """
    패키지에서 URDF 또는 Xacro 파일을 찾습니다.
    """
    package_share = get_package_share(package_name)

    if preferred_filename:
        candidates = [
            package_share / "urdf" / preferred_filename,
            package_share / preferred_filename,
        ]

        for candidate in candidates:
            if candidate.is_file():
                return candidate

        raise FileNotFoundError(
            f"{package_name} 패키지에서 파일을 찾지 못했습니다: "
            f"{preferred_filename}"
        )

    search_roots = [
        package_share / "urdf",
        package_share,
    ]

    patterns = [
        "*.urdf",
        "*.urdf.xacro",
        "*.xacro",
    ]

    for search_root in search_roots:
        if not search_root.is_dir():
            continue

        for pattern in patterns:
            files = sorted(
                path
                for path in search_root.rglob(pattern)
                if path.is_file()
            )

            if files:
                return files[0]

    raise FileNotFoundError(
        f"{package_name} 패키지에서 URDF/Xacro를 찾지 못했습니다.\n"
        f"검색 경로: {package_share}"
    )


def convert_xacro_to_urdf(
    source_path: Path,
) -> tuple[Path, Optional[Path]]:
    """
    Xacro 파일이면 임시 URDF로 변환합니다.
    일반 URDF라면 그대로 반환합니다.
    """
    if not source_path.name.lower().endswith(".xacro"):
        return source_path, None

    temp_file = tempfile.NamedTemporaryFile(
        prefix="spawn_xacro_",
        suffix=".urdf",
        delete=False,
    )
    temp_file.close()

    temp_path = Path(temp_file.name)

    result = subprocess.run(
        [
            "xacro",
            str(source_path),
            "-o",
            str(temp_path),
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )

    if result.returncode != 0:
        temp_path.unlink(missing_ok=True)

        raise RuntimeError(
            f"Xacro 변환 실패: {source_path}\n"
            f"{result.stderr}"
        )

    return temp_path, temp_path


def create_resolved_urdf(
    source_urdf: Path,
    package_name: str,
) -> Path:
    """
    URDF 내부의 package:// 또는 model:// 경로를
    절대 file:// 경로로 변환한 임시 URDF를 만듭니다.
    """
    package_share = get_package_share(package_name)

    try:
        urdf_text = source_urdf.read_text(
            encoding="utf-8"
        )
    except UnicodeDecodeError:
        urdf_text = source_urdf.read_text(
            encoding="utf-8-sig"
        )

    package_uri = f"package://{package_name}/"
    model_uri = f"model://{package_name}/"
    absolute_uri = f"file://{package_share}/"

    urdf_text = urdf_text.replace(
        package_uri,
        absolute_uri,
    )

    urdf_text = urdf_text.replace(
        model_uri,
        absolute_uri,
    )

    # 드물게 $(find 패키지명) 형식이 남아 있을 경우 처리
    urdf_text = urdf_text.replace(
        f"$(find {package_name})",
        str(package_share),
    )

    temp_file = tempfile.NamedTemporaryFile(
        prefix=f"{package_name}_resolved_",
        suffix=".urdf",
        mode="w",
        encoding="utf-8",
        delete=False,
    )

    temp_file.write(urdf_text)
    temp_file.close()

    return Path(temp_file.name)


def gazebo_is_running() -> bool:
    """
    Gazebo Sim 월드가 실행 중인지 확인합니다.
    """
    result = subprocess.run(
        [
            "gz",
            "topic",
            "-l",
        ],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )

    if result.returncode != 0:
        return False

    return "/world/" in result.stdout


def wait_for_gazebo(
    timeout_sec: float,
) -> None:
    """
    Gazebo Sim이 준비될 때까지 대기합니다.
    """
    print("[INFO] Gazebo Sim 실행 상태 확인 중...")

    start_time = time.monotonic()

    while time.monotonic() - start_time < timeout_sec:
        if gazebo_is_running():
            print("[INFO] Gazebo Sim 월드가 확인되었습니다.")
            return

        time.sleep(0.5)

    raise TimeoutError(
        f"{timeout_sec:.1f}초 동안 Gazebo Sim을 찾지 못했습니다.\n"
        "먼저 Gazebo를 실행하세요."
    )


def spawn_entity(
    urdf_path: Path,
    entity_name: str,
    x: float,
    y: float,
    z: float,
    roll: float,
    pitch: float,
    yaw: float,
    allow_renaming: bool,
) -> None:
    """
    ros_gz_sim create를 이용해 엔티티를 생성합니다.
    """
    command = [
        "ros2",
        "run",
        "ros_gz_sim",
        "create",
        "-file",
        str(urdf_path),
        "-name",
        entity_name,
        "-x",
        str(x),
        "-y",
        str(y),
        "-z",
        str(z),
        "-R",
        str(roll),
        "-P",
        str(pitch),
        "-Y",
        str(yaw),
        "-allow_renaming",
        "true" if allow_renaming else "false",
    ]

    print()
    print(f"[INFO] {entity_name} 소환 중")
    print(f"       URDF: {urdf_path}")
    print(f"       위치: x={x}, y={y}, z={z}")
    print(
        f"       자세: roll={roll}, pitch={pitch}, yaw={yaw}"
    )

    result = subprocess.run(
        command,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )

    if result.stdout:
        print(result.stdout.rstrip())

    if result.returncode != 0:
        raise RuntimeError(
            f"{entity_name} 소환 실패\n"
            f"명령: {' '.join(command)}\n"
            f"stderr:\n{result.stderr}"
        )

    print(f"[INFO] {entity_name} 소환 완료")


def detach_fixed_joints(topics: list[str]) -> None:
    """소환 직후 자동으로 연결된 DetachableJoint들을 해제합니다."""
    for topic in topics:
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
            timeout=3.0,
        )

        if result.returncode != 0:
            detail = result.stderr.strip() or result.stdout.strip()
            raise RuntimeError(
                f"fixed joint 초기 detach 실패 ({topic}): {detail}"
            )

        print(f"[INFO] fixed joint 초기 detach 완료: {topic}")


def prepare_spawn_urdf(
    package_name: str,
    preferred_filename: Optional[str],
    temporary_files: list[Path],
) -> Path:
    """
    패키지에서 모델 파일을 찾아:
    1. Xacro이면 URDF로 변환
    2. mesh URI를 절대 경로로 변환
    3. Spawn 가능한 임시 URDF 반환
    """
    description_path = find_description_file(
        package_name=package_name,
        preferred_filename=preferred_filename,
    )

    print(
        f"[INFO] {package_name} 원본 파일: "
        f"{description_path}"
    )

    urdf_path, xacro_temp = convert_xacro_to_urdf(
        description_path
    )

    if xacro_temp is not None:
        temporary_files.append(xacro_temp)

    resolved_urdf = create_resolved_urdf(
        source_urdf=urdf_path,
        package_name=package_name,
    )

    temporary_files.append(resolved_urdf)

    print(
        f"[INFO] {package_name} 변환 URDF: "
        f"{resolved_urdf}"
    )

    return resolved_urdf


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "실행 중인 Gazebo Sim에 "
            "a_cy와 b_cy 모델을 생성합니다."
        )
    )

    parser.add_argument(
        "--a-file",
        default=None,
        help="a_cy 패키지의 URDF/Xacro 파일명",
    )

    parser.add_argument(
        "--b-file",
        default=None,
        help="b_cy 패키지의 URDF/Xacro 파일명",
    )

    parser.add_argument(
        "--a-name",
        default="a_cylinder",
    )

    parser.add_argument(
        "--b-name",
        default="b_cylinder",
    )

    parser.add_argument(
        "--left-target",
        type=float,
        nargs=4,
        metavar=("X", "Y", "Z", "YAW_DEG"),
        help=(
            "외부 left_target: X Y Z yaw[deg]. "
            "B 실린더의 위치와 각도로 사용"
        ),
    )
    parser.add_argument(
        "--right-target",
        type=float,
        nargs=4,
        metavar=("X", "Y", "Z", "YAW_DEG"),
        help=(
            "외부 right_target: X Y Z yaw[deg]. "
            "A 실린더의 위치와 각도로 사용"
        ),
    )

    parser.add_argument("--a-x", type=float, default=A_SPAWN_X)
    parser.add_argument("--a-y", type=float, default=A_SPAWN_Y)
    parser.add_argument("--a-z", type=float, default=A_SPAWN_Z)
    parser.add_argument(
        "--a-roll",
        type=float,
        default=math.radians(A_SPAWN_ROLL_DEG),
        help="a_cy Roll 각도(rad). 미지정 시 상단 degree 설정 사용",
    )
    parser.add_argument(
        "--a-pitch",
        type=float,
        default=math.radians(A_SPAWN_PITCH_DEG),
        help="a_cy Pitch 각도(rad). 미지정 시 상단 degree 설정 사용",
    )
    parser.add_argument(
        "--a-yaw",
        type=float,
        default=math.radians(
            a_external_yaw_to_spawn_deg(A_SPAWN_YAW_DEG)
        ),
        help=(
            "a_cy Gazebo Yaw 각도(rad). 미지정 시 상단 외부 각도를 "
            "A 기준으로 변환하여 사용"
        ),
    )

    parser.add_argument("--b-x", type=float, default=B_SPAWN_X)
    parser.add_argument("--b-y", type=float, default=B_SPAWN_Y)
    parser.add_argument("--b-z", type=float, default=B_SPAWN_Z)
    parser.add_argument(
        "--b-roll",
        type=float,
        default=math.radians(B_SPAWN_ROLL_DEG),
        help="b_cy Roll 각도(rad). 미지정 시 상단 degree 설정 사용",
    )
    parser.add_argument(
        "--b-pitch",
        type=float,
        default=math.radians(B_SPAWN_PITCH_DEG),
        help="b_cy Pitch 각도(rad). 미지정 시 상단 degree 설정 사용",
    )
    parser.add_argument(
        "--b-yaw",
        type=float,
        default=math.radians(
            b_external_yaw_to_spawn_deg(B_SPAWN_YAW_DEG)
        ),
        help=(
            "b_cy Gazebo Yaw 각도(rad). 미지정 시 상단 외부 각도를 "
            "B 기준으로 변환하여 사용"
        ),
    )

    parser.add_argument(
        "--delay",
        type=float,
        default=1.0,
        help="A 소환 후 B 소환까지 대기 시간",
    )

    parser.add_argument(
        "--timeout",
        type=float,
        default=30.0,
        help="Gazebo 실행 대기 제한시간",
    )

    parser.add_argument(
        "--allow-renaming",
        action="store_true",
        help="동일 이름이 있으면 자동 이름 변경 허용",
    )

    return parser


def main() -> int:
    args = build_parser().parse_args()

    # 외부 타겟이 전달되면 개별 A/B 옵션보다 우선 적용합니다.
    # left_target은 B, right_target은 A에 대응합니다.
    if args.left_target is not None:
        left_x, left_y, left_z, left_yaw_deg = args.left_target
        args.b_x = left_x
        args.b_y = left_y
        args.b_z = left_z
        args.b_yaw = math.radians(
            b_external_yaw_to_spawn_deg(left_yaw_deg)
        )

    if args.right_target is not None:
        right_x, right_y, right_z, right_yaw_deg = args.right_target
        args.a_x = right_x
        args.a_y = right_y
        args.a_z = right_z
        args.a_yaw = math.radians(
            a_external_yaw_to_spawn_deg(right_yaw_deg)
        )

    temporary_files: list[Path] = []

    try:
        wait_for_gazebo(
            timeout_sec=args.timeout
        )

        a_urdf = prepare_spawn_urdf(
            package_name="a_cy",
            preferred_filename=args.a_file,
            temporary_files=temporary_files,
        )

        b_urdf = prepare_spawn_urdf(
            package_name="b_cy",
            preferred_filename=args.b_file,
            temporary_files=temporary_files,
        )

        spawn_entity(
            urdf_path=a_urdf,
            entity_name=args.a_name,
            x=args.a_x,
            y=args.a_y,
            z=args.a_z,
            roll=args.a_roll,
            pitch=args.a_pitch,
            yaw=args.a_yaw,
            allow_renaming=args.allow_renaming,
        )

        if args.delay > 0.0:
            time.sleep(args.delay)

        spawn_entity(
            urdf_path=b_urdf,
            entity_name=args.b_name,
            x=args.b_x,
            y=args.b_y,
            z=args.b_z,
            roll=args.b_roll,
            pitch=args.b_pitch,
            yaw=args.b_yaw,
            allow_renaming=args.allow_renaming,
        )

        # DetachableJoint는 대상 모델이 생성되면 초기 상태에서 붙을 수
        # 있습니다. A/B가 중력의 영향을 받도록 양쪽 그리퍼 조인트와
        # B-A 조립 조인트를 모두 즉시 해제합니다.
        time.sleep(0.5)
        detach_fixed_joints(
            [
                "/smart/right_gripper/fixed_joint/detach",
                "/smart/left_gripper/fixed_joint/detach",
                "/assembly/b_a_fixed_joint/detach",
            ]
        )

        print()
        print("[INFO] A·B 실린더 소환 완료")
        return 0

    except (
        FileNotFoundError,
        RuntimeError,
        TimeoutError,
    ) as error:
        print(
            f"[ERROR] {error}",
            file=sys.stderr,
        )
        return 1

    except KeyboardInterrupt:
        print(
            "\n[WARN] 사용자에 의해 중단되었습니다.",
            file=sys.stderr,
        )
        return 130

    finally:
        for temporary_file in temporary_files:
            try:
                temporary_file.unlink(
                    missing_ok=True
                )
            except OSError:
                pass


if __name__ == "__main__":
    sys.exit(main())
