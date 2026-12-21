#!/usr/bin/env python3
"""Replay the vehicle-arm cylindrical-volume experiment in Meshcat."""

from __future__ import annotations

import argparse
import json
import math
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent


@dataclass
class Visual:
    link: str
    kind: str
    dimensions: tuple[float, ...]
    color: int
    opacity: float
    origin: np.ndarray


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Replay the PlaCo vehicle-arm cylindrical welding experiment."
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=HERE.parent / "vehicle_arm" / "vehicle_arm.urdf",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        default=HERE / "vehicle_arm_volume_trajectory.json",
    )
    parser.add_argument("--speed", type=float, default=4.0)
    parser.add_argument("--once", action="store_true")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Validate the URDF and trajectory without starting Meshcat.",
    )
    return parser.parse_args()


def xyz(text: str | None, default: tuple[float, ...]) -> tuple[float, ...]:
    if text is None:
        return default
    values = tuple(float(value) for value in text.split())
    if len(values) != len(default):
        raise ValueError(f"Expected {len(default)} values, got: {text}")
    return values


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr - cy * cr, sy * sp * cr + cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def origin_matrix(element: ET.Element | None) -> np.ndarray:
    transform = np.eye(4)
    if element is not None:
        transform[:3, 3] = xyz(element.get("xyz"), (0.0, 0.0, 0.0))
        transform[:3, :3] = rpy_matrix(
            *xyz(element.get("rpy"), (0.0, 0.0, 0.0))
        )
    return transform


def rgba_to_meshcat(rgba: tuple[float, ...]) -> tuple[int, float]:
    red, green, blue, alpha = rgba
    return (
        (round(255 * red) << 16)
        | (round(255 * green) << 8)
        | round(255 * blue),
        alpha,
    )


def load_urdf_visuals(path: Path) -> list[Visual]:
    root = ET.parse(path).getroot()
    named_materials: dict[str, tuple[int, float]] = {}
    for material in root.findall("material"):
        color = material.find("color")
        if color is not None and material.get("name"):
            named_materials[material.get("name", "")] = rgba_to_meshcat(
                xyz(color.get("rgba"), (0.7, 0.7, 0.7, 1.0))
            )

    visuals: list[Visual] = []
    for link in root.findall("link"):
        link_name = link.get("name", "")
        for element in link.findall("visual"):
            geometry = element.find("geometry")
            if geometry is None:
                continue

            if (box := geometry.find("box")) is not None:
                kind = "box"
                dimensions = xyz(box.get("size"), (1.0, 1.0, 1.0))
            elif (cylinder := geometry.find("cylinder")) is not None:
                kind = "cylinder"
                dimensions = (
                    float(cylinder.get("length", "1")),
                    float(cylinder.get("radius", "0.5")),
                )
            elif (sphere := geometry.find("sphere")) is not None:
                kind = "sphere"
                dimensions = (float(sphere.get("radius", "0.5")),)
            else:
                raise ValueError(
                    f"Unsupported geometry on {link_name}; expected box/cylinder/sphere"
                )

            color, opacity = 0xAAAAAA, 1.0
            material = element.find("material")
            if material is not None:
                inline = material.find("color")
                if inline is not None:
                    color, opacity = rgba_to_meshcat(
                        xyz(inline.get("rgba"), (0.7, 0.7, 0.7, 1.0))
                    )
                elif material.get("name") in named_materials:
                    color, opacity = named_materials[material.get("name", "")]

            visuals.append(
                Visual(
                    link_name,
                    kind,
                    dimensions,
                    color,
                    opacity,
                    origin_matrix(element.find("origin")),
                )
            )
    return visuals


def load_trajectory(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        data = json.load(stream)
    if data.get("format") != "placo.vehicle_arm_volume.trajectory.v1":
        raise ValueError(f"Unsupported trajectory format in {path}")
    return data


def bend_clearance(
    previous: np.ndarray, joint: np.ndarray, following: np.ndarray
) -> float:
    incoming = previous - joint
    outgoing = following - joint
    if np.linalg.norm(incoming) < 1e-9 or np.linalg.norm(outgoing) < 1e-9:
        raise ValueError("Cannot evaluate bend angle from a zero-length segment")
    cosine = np.clip(
        np.dot(incoming, outgoing)
        / (np.linalg.norm(incoming) * np.linalg.norm(outgoing)),
        -1.0,
        1.0,
    )
    angle = math.acos(float(cosine))
    return min(angle, math.pi - angle)


def validate(args: argparse.Namespace, data: dict, visuals: list[Visual]) -> None:
    if not args.urdf.is_file():
        raise FileNotFoundError(args.urdf)
    if args.speed <= 0:
        raise ValueError("--speed must be positive")
    cylinder_length = float(data["cylinder_length"])
    cylinder_radius = float(data["cylinder_radius"])
    tcp_standoff = float(data["tcp_standoff"])
    base_clearance = float(data["base_surface_clearance"])
    if cylinder_length <= 0.0:
        raise ValueError("Cylinder length must be positive")
    if cylinder_radius <= 0.0:
        raise ValueError("Cylinder radius must be positive")
    if not 0.0 <= tcp_standoff < cylinder_radius:
        raise ValueError("TCP standoff must be in [0, cylinder radius)")
    if not 0.0 < base_clearance < cylinder_radius:
        raise ValueError("Base surface clearance must be in (0, cylinder radius)")
    seam_x = float(data["seam_x"])
    vehicle_track_x = float(data["vehicle_track_x"])
    right_offset = float(data["vehicle_to_seam_right_offset"])
    if not math.isclose(
        seam_x - vehicle_track_x, right_offset, rel_tol=0.0, abs_tol=1e-9
    ):
        raise ValueError("Vehicle track is inconsistent with the configured right offset")

    frames = data.get("frames", [])
    if len(frames) < 2:
        raise ValueError("Trajectory must contain at least two frames")
    required = {
        "t",
        "phase",
        "q",
        "base_xyz",
        "base_target_xyz",
        "tcp_xyz",
        "tcp_target_xyz",
        "link_poses",
    }
    if any(not required.issubset(frame) for frame in frames):
        raise ValueError("A trajectory frame is missing required fields")

    links = data.get("links", [])
    if not links:
        raise ValueError("Trajectory has no visual links")
    if any(len(frame["link_poses"]) != len(links) for frame in frames):
        raise ValueError("Frame link pose count does not match links")
    if any(
        len(pose) != 7 for frame in frames for pose in frame["link_poses"]
    ):
        raise ValueError("Every link pose must be [x,y,z,qx,qy,qz,qw]")

    visual_links = {visual.link for visual in visuals}
    missing = sorted(visual_links.difference(links))
    if missing:
        raise ValueError(f"Trajectory is missing URDF visual links: {missing}")

    phases = []
    for frame in frames:
        if frame["phase"] not in phases:
            phases.append(frame["phase"])
    if phases != ["approach", "align", "engage", "weld"]:
        raise ValueError(f"Unexpected phase sequence: {phases}")

    minimum_side_offset = min(
        seam_x - float(frame["base_xyz"][0]) for frame in frames
    )
    if minimum_side_offset <= 0.0:
        raise ValueError("Vehicle crossed the target seam plane")

    base_link_index = links.index("base_link")
    maximum_tcp_local_y = -math.inf
    for frame in frames:
        world_from_base = quaternion_matrix(
            frame["link_poses"][base_link_index]
        )
        world_tcp = np.ones(4)
        world_tcp[:3] = frame["tcp_xyz"]
        base_tcp = np.linalg.inv(world_from_base) @ world_tcp
        maximum_tcp_local_y = max(maximum_tcp_local_y, float(base_tcp[1]))
    if maximum_tcp_local_y >= -0.325:
        raise ValueError("TCP left the vehicle's right-hand side")

    required_bend_angle = float(data["minimum_arm_bend_angle"])
    bend_frames = (
        ("arm_link1", "arm_link2", "arm_link3"),
        ("arm_link2", "arm_link3", "arm_link4"),
        ("arm_link4", "arm_link5", "arm_link6"),
    )
    minimum_bend_angle = math.inf
    for frame in frames:
        points = {
            link: np.asarray(frame["link_poses"][links.index(link)][:3])
            for triple in bend_frames
            for link in triple
        }
        for previous, joint, following in bend_frames:
            minimum_bend_angle = min(
                minimum_bend_angle,
                bend_clearance(
                    points[previous], points[joint], points[following]
                ),
            )
    if minimum_bend_angle < required_bend_angle:
        raise ValueError("Arm bend angle fell below the singularity margin")

    duration = float(frames[-1]["t"]) - float(frames[0]["t"])
    print(f"URDF       : {args.urdf}")
    print(f"Trajectory : {args.trajectory}")
    print(f"Frames     : {len(frames)}")
    print(f"q size     : {len(frames[0]['q'])}")
    print(f"Visuals    : {len(visuals)}")
    print(f"Cylinder   : L={data['cylinder_length']:.1f} m, R={data['cylinder_radius']:.1f} m")
    print(
        f"Side track : x={vehicle_track_x:.3f} m, "
        f"minimum seam offset={minimum_side_offset:.3f} m"
    )
    print(f"TCP side   : max local Y={maximum_tcp_local_y:.3f} m (right is -Y)")
    print(
        f"Arm bends  : minimum={math.degrees(minimum_bend_angle):.1f} deg, "
        f"required={math.degrees(required_bend_angle):.1f} deg"
    )
    print(f"Duration   : {duration:.3f} s")
    print(f"Phases     : {', '.join(phases)}")


def quaternion_matrix(pose: list[float]) -> np.ndarray:
    x, y, z, qx, qy, qz, qw = pose
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    transform = np.eye(4)
    transform[:3, :3] = np.array(
        [
            [
                1 - 2 * (qy * qy + qz * qz),
                2 * (qx * qy - qz * qw),
                2 * (qx * qz + qy * qw),
            ],
            [
                2 * (qx * qy + qz * qw),
                1 - 2 * (qx * qx + qz * qz),
                2 * (qy * qz - qx * qw),
            ],
            [
                2 * (qx * qz - qy * qw),
                2 * (qy * qz + qx * qw),
                1 - 2 * (qx * qx + qy * qy),
            ],
        ]
    )
    transform[:3, 3] = (x, y, z)
    return transform


def circle_points(x: float, radius: float, center_z: float) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * math.pi, 181)
    return np.vstack(
        (
            np.full_like(angles, x),
            radius * np.sin(angles),
            center_z - radius * np.cos(angles),
        )
    )


def main() -> None:
    args = parse_args()
    data = load_trajectory(args.trajectory)
    visuals = load_urdf_visuals(args.urdf)
    validate(args, data, visuals)
    if args.check:
        print("Visualization inputs: PASS")
        return

    try:
        import meshcat
        import meshcat.geometry as geometry
        import meshcat.transformations as transformations
    except ImportError as error:
        raise SystemExit("Meshcat is required: python -m pip install meshcat") from error

    viewer = meshcat.Visualizer()
    print(f"Viewer URL: {viewer.url()}")

    length = float(data["cylinder_length"])
    radius = float(data["cylinder_radius"])
    center_z = radius
    seam_x = float(data["seam_x"])
    vehicle_track_x = float(data["vehicle_track_x"])
    stand_off = float(data["tcp_standoff"])
    base_clearance = float(data["base_surface_clearance"])

    cylinder_transform = (
        transformations.translation_matrix([0.0, 0.0, center_z])
        @ transformations.rotation_matrix(-math.pi / 2.0, [0.0, 0.0, 1.0])
    )
    viewer["environment"]["cylinder_shell"].set_object(
        geometry.Cylinder(length, radius),
        geometry.MeshLambertMaterial(color=0x355B73, opacity=0.10),
    )
    viewer["environment"]["cylinder_shell"].set_transform(cylinder_transform)

    for index, x in enumerate((-0.5 * length, 0.5 * length)):
        viewer["environment"]["end_rings"][str(index)].set_object(
            geometry.Line(
                geometry.PointsGeometry(circle_points(x, radius, center_z)),
                geometry.LineBasicMaterial(color=0x7297AA),
            )
        )

    for index, angle in enumerate((0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi)):
        guide = np.array(
            [
                [-0.5 * length, 0.5 * length],
                [radius * math.sin(angle), radius * math.sin(angle)],
                [
                    center_z - radius * math.cos(angle),
                    center_z - radius * math.cos(angle),
                ],
            ]
        )
        viewer["environment"]["longitudinal_guides"][str(index)].set_object(
            geometry.Line(
                geometry.PointsGeometry(guide),
                geometry.LineBasicMaterial(color=0x567A8E),
            )
        )

    viewer["paths"]["target_seam"].set_object(
        geometry.Line(
            geometry.PointsGeometry(
                circle_points(seam_x, radius - stand_off, center_z)
            ),
            geometry.LineBasicMaterial(color=0xFF9F0A),
        )
    )
    viewer["paths"]["vehicle_support_circle"].set_object(
        geometry.Line(
            geometry.PointsGeometry(
                circle_points(vehicle_track_x, radius - base_clearance, center_z)
            ),
            geometry.LineBasicMaterial(color=0x5E5CE6),
        )
    )

    frames = data["frames"]
    base_path = np.asarray([frame["base_xyz"] for frame in frames], dtype=float)
    base_target = np.asarray(
        [frame["base_target_xyz"] for frame in frames], dtype=float
    )
    tcp_path = np.asarray([frame["tcp_xyz"] for frame in frames], dtype=float)
    tcp_target = np.asarray(
        [frame["tcp_target_xyz"] for frame in frames], dtype=float
    )
    path_specs = (
        ("base_actual", base_path, 0x32ADE6),
        ("base_target", base_target, 0x5E5CE6),
        ("tcp_actual", tcp_path, 0x30D158),
        ("tcp_target", tcp_target, 0xFFD60A),
    )
    for name, points, color in path_specs:
        viewer["paths"][name].set_object(
            geometry.Line(
                geometry.PointsGeometry(points.T),
                geometry.LineBasicMaterial(color=color),
            )
        )

    viewer["tcp_target"].set_object(
        geometry.Sphere(0.04), geometry.MeshPhongMaterial(color=0xFFD60A)
    )

    urdf_cylinder_alignment = transformations.rotation_matrix(
        math.pi / 2.0, [1.0, 0.0, 0.0]
    )
    for index, visual in enumerate(visuals):
        node = viewer["vehicle_arm"][visual.link][str(index)]
        material = geometry.MeshLambertMaterial(
            color=visual.color, opacity=visual.opacity
        )
        if visual.kind == "box":
            shape = geometry.Box(np.asarray(visual.dimensions))
            alignment = np.eye(4)
        elif visual.kind == "cylinder":
            shape = geometry.Cylinder(*visual.dimensions)
            alignment = urdf_cylinder_alignment
        else:
            shape = geometry.Sphere(visual.dimensions[0])
            alignment = np.eye(4)
        node.set_object(shape, material)
        node.set_transform(visual.origin @ alignment)

    links = data["links"]
    link_index = {name: index for index, name in enumerate(links)}
    print("Open the Viewer URL. Press Ctrl+C to stop.")
    try:
        while True:
            previous_t = float(frames[0]["t"])
            previous_phase = ""
            for frame in frames:
                frame_t = float(frame["t"])
                delay = max(0.0, (frame_t - previous_t) / args.speed)
                if delay:
                    time.sleep(delay)

                if frame["phase"] != previous_phase:
                    print(f"Phase: {frame['phase']}")
                    previous_phase = frame["phase"]
                for link in links:
                    viewer["vehicle_arm"][link].set_transform(
                        quaternion_matrix(frame["link_poses"][link_index[link]])
                    )
                viewer["tcp_target"].set_transform(
                    transformations.translation_matrix(frame["tcp_target_xyz"])
                )
                previous_t = frame_t

            if args.once:
                break
    except KeyboardInterrupt:
        print("\nVisualization stopped.")


if __name__ == "__main__":
    main()
