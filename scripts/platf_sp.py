#!/usr/bin/env python3

import argparse
import math
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shape_msgs.msg import Mesh, MeshTriangle
from visualization_msgs.msg import Marker


DEFAULT_PACKAGE = "platf"
DEFAULT_SOURCE_DIR = Path.home() / "ros2_ws" / "src" / DEFAULT_PACKAGE
DESCRIPTION_SUFFIXES = (".urdf", ".urdf.xacro", ".xacro")


class SpawnError(RuntimeError):
    pass


def run_command(command: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        command,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )


def require_command(command_name: str) -> None:
    if shutil.which(command_name) is None:
        raise SpawnError(f"필수 명령을 찾을 수 없습니다: {command_name}")


def get_installed_package_share(package_name: str) -> Optional[Path]:
    try:
        return Path(get_package_share_directory(package_name)).resolve()
    except PackageNotFoundError:
        return None


def find_package_root(package_name: str, source_dir: Path) -> tuple[Path, bool]:
    installed_share = get_installed_package_share(package_name)
    if installed_share is not None:
        return installed_share, True

    source_dir = source_dir.expanduser().resolve()
    if source_dir.is_dir():
        return source_dir, False

    raise SpawnError(
        f"'{package_name}' 패키지를 찾을 수 없습니다.\n"
        f"source ~/ros2_ws/install/setup.bash 실행 여부와 {source_dir} 경로를 확인하세요."
    )


def description_priority(path: Path) -> tuple[int, int, str]:
    lower_name = path.name.lower()
    priority = 0 if lower_name.endswith(".urdf") else 1
    return priority, len(path.parts), str(path)


def find_description_file(package_root: Path, preferred_file: Optional[str]) -> Path:
    search_roots = [package_root / "urdf", package_root / "description", package_root]

    if preferred_file:
        requested = Path(preferred_file).expanduser()
        candidates = [requested] if requested.is_absolute() else [
            root / requested for root in search_roots
        ]
        for candidate in candidates:
            if candidate.is_file():
                return candidate.resolve()
        raise SpawnError(f"지정한 URDF/Xacro 파일을 찾지 못했습니다: {preferred_file}")

    found: set[Path] = set()
    for search_root in search_roots:
        if search_root.is_dir():
            for path in search_root.rglob("*"):
                if path.is_file() and path.name.lower().endswith(DESCRIPTION_SUFFIXES):
                    found.add(path.resolve())

    if not found:
        raise SpawnError(f"URDF/Xacro 파일을 찾지 못했습니다: {package_root}")

    files = sorted(found, key=description_priority)
    if len(files) > 1:
        print(f"[INFO] 자동 선택한 모델 파일: {files[0]}")
    return files[0]


def convert_xacro(source_path: Path, temp_files: list[Path]) -> Path:
    if not source_path.name.lower().endswith(".xacro"):
        return source_path

    require_command("xacro")
    with tempfile.NamedTemporaryFile(
        prefix="platf_xacro_", suffix=".urdf", delete=False
    ) as temp_file:
        output_path = Path(temp_file.name)
    temp_files.append(output_path)

    result = run_command(["xacro", str(source_path), "-o", str(output_path)])
    if result.returncode != 0:
        raise SpawnError(f"Xacro 변환 실패:\n{result.stderr.strip()}")
    return output_path


def resolve_resource_path(
    uri: str,
    current_package_name: str,
    current_package_root: Path,
) -> Path:
    if uri.startswith("file://"):
        return Path(uri[7:]).resolve()

    match = re.fullmatch(r"(?:package|model)://([^/]+)/(.+)", uri)
    if match:
        package_name, relative_path = match.groups()
        if package_name == current_package_name:
            root = current_package_root
        else:
            root = get_installed_package_share(package_name)
            if root is None:
                root = Path.home() / "ros2_ws" / "src" / package_name
        path = (root / relative_path).resolve()
    else:
        path = (current_package_root / uri).resolve()

    if not path.is_file():
        raise SpawnError(f"메시 파일을 찾지 못했습니다: {path}")
    return path


def create_resolved_urdf(
    source_urdf: Path,
    current_package_name: str,
    current_package_root: Path,
    temp_files: list[Path],
) -> Path:
    text = source_urdf.read_text(encoding="utf-8-sig")
    pattern = re.compile(r"(?:package|model)://([^/\s\"']+)/([^\s\"']+)")

    def replace_uri(match: re.Match[str]) -> str:
        package_name, relative_path = match.groups()
        if package_name == current_package_name:
            root = current_package_root
        else:
            root = get_installed_package_share(package_name)
            if root is None:
                root = Path.home() / "ros2_ws" / "src" / package_name
        return (root / relative_path).resolve().as_uri()

    text = pattern.sub(replace_uri, text)
    with tempfile.NamedTemporaryFile(
        prefix=f"{current_package_name}_resolved_",
        suffix=".urdf",
        mode="w",
        encoding="utf-8",
        delete=False,
    ) as temp_file:
        temp_file.write(text)
        output_path = Path(temp_file.name)
    temp_files.append(output_path)
    return output_path


def parse_vector(text: Optional[str], default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not text:
        return default
    values = tuple(float(value) for value in text.split())
    if len(values) != 3:
        raise SpawnError(f"3개 값이어야 합니다: {text}")
    return values


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def multiply_quaternions(
    first: tuple[float, float, float, float],
    second: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate_vector(
    vector: tuple[float, float, float],
    quaternion: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    qx, qy, qz, qw = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def make_pose(
    xyz: tuple[float, float, float],
    rpy: tuple[float, float, float],
    model_xyz: tuple[float, float, float],
    model_rpy: tuple[float, float, float],
) -> Pose:
    model_q = quaternion_from_rpy(*model_rpy)
    local_q = quaternion_from_rpy(*rpy)
    final_q = multiply_quaternions(model_q, local_q)
    rotated = rotate_vector(xyz, model_q)

    pose = Pose()
    pose.position.x = model_xyz[0] + rotated[0]
    pose.position.y = model_xyz[1] + rotated[1]
    pose.position.z = model_xyz[2] + rotated[2]
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = final_q
    return pose


def get_mesh_from_urdf(
    urdf_path: Path,
    element_name: str,
    package_name: str,
    package_root: Path,
) -> tuple[Path, tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    root = ET.parse(urdf_path).getroot()
    element = root.find(f"./link/{element_name}")
    if element is None:
        raise SpawnError(f"URDF에 <{element_name}> 요소가 없습니다.")

    mesh_element = element.find("./geometry/mesh")
    if mesh_element is None or not mesh_element.get("filename"):
        raise SpawnError(f"<{element_name}>에 mesh filename이 없습니다.")

    origin = element.find("origin")
    xyz = parse_vector(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
    rpy = parse_vector(origin.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0))
    scale = parse_vector(mesh_element.get("scale"), (1.0, 1.0, 1.0))
    mesh_path = resolve_resource_path(
        mesh_element.get("filename"), package_name, package_root
    )
    return mesh_path, xyz, rpy, scale


def load_stl_mesh(path: Path, scale: tuple[float, float, float]) -> Mesh:
    data = path.read_bytes()
    mesh = Mesh()

    is_binary = len(data) >= 84 and 84 + struct.unpack_from("<I", data, 80)[0] * 50 == len(data)
    triangles: list[tuple[tuple[float, float, float], ...]] = []

    if is_binary:
        count = struct.unpack_from("<I", data, 80)[0]
        for index in range(count):
            offset = 84 + index * 50 + 12
            values = struct.unpack_from("<9f", data, offset)
            triangles.append((
                (values[0], values[1], values[2]),
                (values[3], values[4], values[5]),
                (values[6], values[7], values[8]),
            ))
    else:
        text = data.decode("utf-8", errors="ignore")
        vertices = [
            tuple(float(value) for value in match)
            for match in re.findall(
                r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)",
                text,
                flags=re.IGNORECASE,
            )
        ]
        if not vertices or len(vertices) % 3 != 0:
            raise SpawnError(f"STL 형식을 해석하지 못했습니다: {path}")
        triangles = [
            (vertices[index], vertices[index + 1], vertices[index + 2])
            for index in range(0, len(vertices), 3)
        ]

    # 인덱스 공유를 하지 않아도 MoveIt에서 정상적인 triangle mesh로 처리됩니다.
    for triangle_vertices in triangles:
        triangle = MeshTriangle()
        base_index = len(mesh.vertices)
        triangle.vertex_indices = [base_index, base_index + 1, base_index + 2]
        for x, y, z in triangle_vertices:
            point = Point()
            point.x = x * scale[0]
            point.y = y * scale[1]
            point.z = z * scale[2]
            mesh.vertices.append(point)
        mesh.triangles.append(triangle)

    return mesh


def gazebo_is_running() -> bool:
    result = run_command(["gz", "topic", "-l"])
    return result.returncode == 0 and "/world/" in result.stdout


def wait_for_gazebo(timeout_sec: float) -> None:
    print("[INFO] Gazebo Sim 실행 상태 확인 중...")
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if gazebo_is_running():
            return
        time.sleep(0.5)
    raise SpawnError(f"{timeout_sec:.1f}초 동안 Gazebo Sim을 찾지 못했습니다.")


def spawn_entity(
    urdf_path: Path,
    entity_name: str,
    xyz: tuple[float, float, float],
    rpy: tuple[float, float, float],
    allow_renaming: bool,
) -> None:
    command = [
        "ros2", "run", "ros_gz_sim", "create",
        "-file", str(urdf_path),
        "-name", entity_name,
        "-x", str(xyz[0]), "-y", str(xyz[1]), "-z", str(xyz[2]),
        "-R", str(rpy[0]), "-P", str(rpy[1]), "-Y", str(rpy[2]),
        "-allow_renaming", "true" if allow_renaming else "false",
    ]
    result = run_command(command)
    if result.returncode != 0:
        raise SpawnError(f"Gazebo 모델 소환 실패:\n{result.stderr.strip()}")
    print(f"[INFO] Gazebo에 '{entity_name}' 소환 완료")


class PlanningScenePlatform(Node):
    def __init__(
        self,
        object_id: str,
        frame_id: str,
        collision_mesh: Mesh,
        collision_pose: Pose,
        visual_path: Path,
        visual_pose: Pose,
        visual_scale: tuple[float, float, float],
    ) -> None:
        super().__init__("platform_planning_scene_loader")
        self.object_id = object_id
        self.frame_id = frame_id
        self.collision_mesh = collision_mesh
        self.collision_pose = collision_pose
        self.visual_path = visual_path
        self.visual_pose = visual_pose
        self.visual_scale = visual_scale
        self.client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")

        marker_qos = QoSProfile(depth=1)
        marker_qos.reliability = ReliabilityPolicy.RELIABLE
        marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.marker_publisher = self.create_publisher(
            Marker, "/platform_visual_marker", marker_qos
        )

    def apply_collision(self, timeout_sec: float) -> None:
        if not self.client.wait_for_service(timeout_sec=timeout_sec):
            raise SpawnError(
                f"{timeout_sec:.1f}초 동안 /apply_planning_scene 서비스를 찾지 못했습니다.\n"
                "MoveIt move_group이 실행 중인지 확인하세요."
            )

        collision_object = CollisionObject()
        collision_object.header.frame_id = self.frame_id
        collision_object.id = self.object_id
        collision_object.meshes = [self.collision_mesh]
        collision_object.mesh_poses = [self.collision_pose]
        collision_object.operation = CollisionObject.ADD

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [collision_object]
        request = ApplyPlanningScene.Request()
        request.scene = scene

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done() or future.result() is None:
            raise SpawnError("Planning Scene 서비스 호출이 완료되지 않았습니다.")
        if not future.result().success:
            raise SpawnError("MoveIt이 플랫폼 CollisionObject 적용을 거부했습니다.")

        print(
            f"[INFO] MoveIt CollisionObject 등록 완료: "
            f"id={self.object_id}, frame={self.frame_id}"
        )

    def publish_visual(self) -> None:
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "platform_visual"
        marker.id = 0
        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD
        marker.pose = self.visual_pose
        marker.scale.x, marker.scale.y, marker.scale.z = self.visual_scale
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.mesh_resource = self.visual_path.as_uri()
        marker.mesh_use_embedded_materials = True
        self.marker_publisher.publish(marker)
        print("[INFO] RViz visual marker 발행 완료: /platform_visual_marker")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="플랫폼을 Gazebo와 MoveIt Planning Scene에 동시에 등록합니다."
    )
    parser.add_argument("--package", default=DEFAULT_PACKAGE)
    parser.add_argument("--source-dir", type=Path, default=DEFAULT_SOURCE_DIR)
    parser.add_argument("--file", default=None)
    parser.add_argument("--name", default="platform")
    parser.add_argument("--planning-frame", default="base_link")
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--z", type=float, default=0.0)
    parser.add_argument("--roll", type=float, default=0.0)
    parser.add_argument("--pitch", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=math.pi)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--allow-renaming", action="store_true")
    parser.add_argument(
        "--keep-alive",
        action="store_true",
        help="visual marker 노드를 계속 실행합니다. 기본은 발행 후 종료합니다.",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    temp_files: list[Path] = []
    node: Optional[PlanningScenePlatform] = None
    rclpy_initialized = False

    try:
        require_command("ros2")
        require_command("gz")

        package_root, installed = find_package_root(args.package, args.source_dir)
        print(f"[INFO] {'설치된' if installed else '소스'} 패키지 사용: {package_root}")

        source_description = find_description_file(package_root, args.file)
        urdf_path = convert_xacro(source_description, temp_files)
        resolved_urdf = create_resolved_urdf(
            urdf_path, args.package, package_root, temp_files
        )

        collision_path, collision_xyz, collision_rpy, collision_scale = get_mesh_from_urdf(
            urdf_path, "collision", args.package, package_root
        )
        visual_path, visual_xyz, visual_rpy, visual_scale = get_mesh_from_urdf(
            urdf_path, "visual", args.package, package_root
        )

        model_xyz = (args.x, args.y, args.z)
        model_rpy = (args.roll, args.pitch, args.yaw)
        collision_pose = make_pose(collision_xyz, collision_rpy, model_xyz, model_rpy)
        visual_pose = make_pose(visual_xyz, visual_rpy, model_xyz, model_rpy)
        collision_mesh = load_stl_mesh(collision_path, collision_scale)

        wait_for_gazebo(args.timeout)
        spawn_entity(
            resolved_urdf, args.name, model_xyz, model_rpy, args.allow_renaming
        )

        rclpy.init()
        rclpy_initialized = True
        node = PlanningScenePlatform(
            object_id=args.name,
            frame_id=args.planning_frame,
            collision_mesh=collision_mesh,
            collision_pose=collision_pose,
            visual_path=visual_path,
            visual_pose=visual_pose,
            visual_scale=visual_scale,
        )
        node.apply_collision(args.timeout)
        node.publish_visual()

        # Transient-local marker가 DDS에 전달될 시간을 확보합니다.
        end_time = time.monotonic() + 1.0
        while time.monotonic() < end_time:
            rclpy.spin_once(node, timeout_sec=0.1)

        if args.keep_alive:
            print("[INFO] Ctrl+C로 종료할 수 있습니다.")
            rclpy.spin(node)
        return 0

    except (SpawnError, ET.ParseError, OSError, ValueError) as error:
        print(f"[ERROR] {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n[INFO] 종료합니다.")
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy_initialized and rclpy.ok():
            rclpy.shutdown()
        for temp_file in temp_files:
            try:
                temp_file.unlink(missing_ok=True)
            except OSError:
                pass


if __name__ == "__main__":
    sys.exit(main())