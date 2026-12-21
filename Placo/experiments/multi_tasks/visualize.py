#!/usr/bin/env python3
"""Validate and replay the two-target cylindrical welding experiment."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
BASE_VISUALIZER_DIR = HERE.parent / "vehicle_arm_volume"
sys.path.insert(0, str(BASE_VISUALIZER_DIR))
from visualize import (  # noqa: E402
    circle_points,
    load_urdf_visuals,
    quaternion_matrix,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Replay the PlaCo multi-target cylindrical welding task."
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=HERE.parent / "vehicle_arm" / "vehicle_arm.urdf",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        default=HERE / "multi_tasks_trajectory.json",
    )
    parser.add_argument("--speed", type=float, default=4.0)
    parser.add_argument("--once", action="store_true")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Validate files and task invariants without starting Meshcat.",
    )
    return parser.parse_args()


def load_trajectory(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        data = json.load(stream)
    if data.get("format") != "placo.multi_tasks.trajectory.v2":
        raise ValueError(f"Unsupported trajectory format in {path}")
    return data


def bend_clearance(
    previous: np.ndarray, joint: np.ndarray, following: np.ndarray
) -> float:
    incoming = previous - joint
    outgoing = following - joint
    cosine = np.clip(
        np.dot(incoming, outgoing)
        / (np.linalg.norm(incoming) * np.linalg.norm(outgoing)),
        -1.0,
        1.0,
    )
    angle = math.acos(float(cosine))
    return min(angle, math.pi - angle)


def signed_box_clearance(point: np.ndarray, half_extents: np.ndarray) -> float:
    delta = np.abs(point) - half_extents
    outside = np.maximum(delta, 0.0)
    return float(np.linalg.norm(outside) if np.any(outside) else np.max(delta))


def validate(
    args: argparse.Namespace, data: dict, visual_links: set[str]
) -> None:
    if not args.urdf.is_file():
        raise FileNotFoundError(args.urdf)
    if args.speed <= 0.0:
        raise ValueError("--speed must be positive")

    cylinder_min_x = float(data["cylinder_min_x"])
    cylinder_max_x = float(data["cylinder_max_x"])
    radius = float(data["cylinder_radius"])
    stand_off = float(data["tcp_standoff"])
    target_a_x = float(data["target_a_x"])
    target_b_x = float(data["target_b_x"])
    start_x = float(data["start_x"])
    a_track_start_x = float(data["vehicle_a_track_start_x"])
    a_track_end_x = float(data["vehicle_a_track_end_x"])
    b_track_start_x = float(data["vehicle_b_track_start_x"])
    b_track_end_x = float(data["vehicle_b_track_end_x"])
    if not cylinder_min_x < cylinder_max_x:
        raise ValueError("Cylinder X interval must be increasing")
    if not math.isclose(
        cylinder_max_x - cylinder_min_x,
        float(data["cylinder_length"]),
        abs_tol=1e-9,
    ):
        raise ValueError("Cylinder length is inconsistent with its X interval")
    if not math.isclose(target_b_x - target_a_x, 10.0, abs_tol=1e-9):
        raise ValueError("Target circles A and B are not 10 m apart")
    if not (
        cylinder_min_x <= start_x < a_track_start_x
        < target_a_x < a_track_end_x < b_track_start_x
        < target_b_x < b_track_end_x <= cylinder_max_x
    ):
        raise ValueError("Start and A/B side tracks are not in the required order")
    if not 0.0 <= stand_off < radius:
        raise ValueError("TCP standoff must be in [0, cylinder radius)")

    frames = data.get("frames", [])
    links = data.get("links", [])
    if len(frames) < 2 or not links:
        raise ValueError("Trajectory must contain frames and visual links")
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
    if any(len(frame["link_poses"]) != len(links) for frame in frames):
        raise ValueError("Frame link pose count does not match links")
    missing = sorted(visual_links.difference(links))
    if missing:
        raise ValueError(f"Trajectory is missing URDF visual links: {missing}")

    phases: list[str] = []
    for frame in frames:
        if frame["phase"] not in phases:
            phases.append(frame["phase"])
    expected_phases = [
        "approach_a",
        "align_a",
        "engage_a",
        "weld_a",
        "lift_tcp",
        "transfer_b",
        "engage_b",
        "weld_b",
    ]
    if phases != expected_phases:
        raise ValueError(f"Unexpected phase sequence: {phases}")

    weld_specs = (
        ("A", "weld_a", target_a_x, a_track_start_x, a_track_end_x),
        ("B", "weld_b", target_b_x, b_track_start_x, b_track_end_x),
    )
    weld_summaries: dict[str, dict[str, np.ndarray | float]] = {}
    for name, phase, target_x, track_start_x, track_end_x in weld_specs:
        weld_frames = [frame for frame in frames if frame["phase"] == phase]
        base_x = np.asarray([frame["base_xyz"][0] for frame in weld_frames])
        if abs(base_x[0] - track_start_x) > 0.01:
            raise ValueError(
                f"Vehicle did not begin welding {name} on its low-X side"
            )
        if abs(base_x[-1] - track_end_x) > 0.01:
            raise ValueError(
                f"Vehicle did not finish welding {name} on its high-X side"
            )
        if np.min(np.diff(base_x)) < -1e-3:
            raise ValueError(
                f"Vehicle did not progress monotonically across target {name}"
            )

        tcp = np.asarray(
            [frame["tcp_xyz"] for frame in weld_frames], dtype=float
        )
        tcp_target = np.asarray(
            [frame["tcp_target_xyz"] for frame in weld_frames], dtype=float
        )
        if np.max(np.linalg.norm(tcp - tcp_target, axis=1)) > 2e-3:
            raise ValueError(
                f"TCP tracking error exceeded 2 mm on target {name}"
            )
        if np.max(np.abs(tcp[:, 0] - target_x)) > 2e-3:
            raise ValueError(f"TCP left target {name}'s cross-sectional plane")
        tcp_radius = np.hypot(tcp[:, 1], tcp[:, 2] - radius)
        if np.max(np.abs(tcp_radius - (radius - stand_off))) > 2e-3:
            raise ValueError(f"TCP left target {name}'s circular path")
        angles = np.unwrap(np.arctan2(tcp[:, 1], radius - tcp[:, 2]))
        angular_sweep = float(angles[-1] - angles[0])
        if abs(angular_sweep) < 2.0 * math.pi - 0.02:
            raise ValueError(f"TCP did not complete target {name}'s full circle")
        weld_summaries[name] = {
            "base_x": base_x,
            "angular_sweep": angular_sweep,
        }

    lift_frames = [frame for frame in frames if frame["phase"] == "lift_tcp"]
    lift_start_tcp = np.asarray(lift_frames[0]["tcp_xyz"], dtype=float)
    lift_end_tcp = np.asarray(lift_frames[-1]["tcp_xyz"], dtype=float)
    actual_lift = float(lift_end_tcp[2] - lift_start_tcp[2])
    configured_lift = float(data["tcp_lift_distance"])
    lift_base_error = max(
        float(
            np.linalg.norm(
                np.asarray(frame["base_xyz"], dtype=float)
                - np.asarray(frame["base_target_xyz"], dtype=float)
            )
        )
        for frame in lift_frames
    )
    if actual_lift < configured_lift - 0.02 or lift_base_error >= 2e-3:
        raise ValueError("TCP lift after target A was incomplete or moved the base")

    transfer_times = [
        float(value) for value in data["transfer_subphase_times"]
    ]
    if len(transfer_times) != 3:
        raise ValueError(
            "transfer_b must contain A-side turn, lifted drive, and B-side turn"
        )
    transfer_turn_end, transfer_drive_end, transfer_end = transfer_times
    link_index = {name: index for index, name in enumerate(links)}

    def tcp_in_base(frame: dict) -> np.ndarray:
        world_from_base = quaternion_matrix(
            frame["link_poses"][link_index["base_link"]]
        )
        return (
            np.linalg.inv(world_from_base)
            @ np.append(np.asarray(frame["tcp_xyz"], dtype=float), 1.0)
        )[:3]

    transfer_phase_frames = [
        frame for frame in frames if frame["phase"] == "transfer_b"
    ]
    turn_frames = [
        frame
        for frame in transfer_phase_frames
        if float(frame["t"]) <= transfer_turn_end
    ]
    drive_frames = [
        frame
        for frame in transfer_phase_frames
        if transfer_turn_end < float(frame["t"]) <= transfer_drive_end
    ]
    b_turn_frames = [
        frame
        for frame in transfer_phase_frames
        if transfer_drive_end < float(frame["t"]) <= transfer_end
    ]
    if not turn_frames or not drive_frames or not b_turn_frames:
        raise ValueError("transfer_b subphases do not contain trajectory frames")

    transfer_tcp_local = np.asarray(
        [tcp_in_base(frame) for frame in transfer_phase_frames]
    )
    transfer_hold_error = float(
        np.max(
            np.linalg.norm(
                transfer_tcp_local - transfer_tcp_local[0], axis=1
            )
        )
    )
    transfer_height_error = float(
        np.max(
            np.abs(
                np.asarray(
                    [frame["tcp_xyz"][2] for frame in transfer_phase_frames]
                )
                - lift_end_tcp[2]
            )
        )
    )
    if transfer_hold_error >= 2e-3 or transfer_height_error >= 2e-3:
        raise ValueError("TCP did not retain its lifted pose during transfer_b")
    if (
        abs(drive_frames[0]["base_xyz"][0] - a_track_end_x) > 0.01
        or abs(drive_frames[-1]["base_xyz"][0] - b_track_start_x) > 0.01
    ):
        raise ValueError("Vehicle transfer did not connect A's end side to B")
    b_arrival_tcp = np.asarray(b_turn_frames[-1]["tcp_xyz"], dtype=float)
    b_arrival_height = float(b_arrival_tcp[2])
    if b_arrival_height < stand_off + configured_lift - 0.02:
        raise ValueError("TCP was lowered before the vehicle arrived at B")
    b_above_seam_error = float(
        np.linalg.norm(b_arrival_tcp[:2] - np.array((target_b_x, 0.0)))
    )
    b_arrival_local = tcp_in_base(b_turn_frames[-1])
    if b_above_seam_error >= 2e-3 or b_arrival_local[1] <= 0.325:
        raise ValueError(
            "Clockwise B-side turn did not carry the left-side TCP above B"
        )

    engage_b_frames = [
        frame for frame in frames if frame["phase"] == "engage_b"
    ]
    engage_b_start_tcp = np.asarray(
        engage_b_frames[0]["tcp_xyz"], dtype=float
    )
    engage_b_end_tcp = np.asarray(
        engage_b_frames[-1]["tcp_xyz"], dtype=float
    )
    engage_b_drop = float(engage_b_start_tcp[2] - engage_b_end_tcp[2])
    engage_b_endpoint_error = float(
        np.linalg.norm(
            engage_b_end_tcp - np.array((target_b_x, 0.0, stand_off))
        )
    )
    if (
        engage_b_drop < configured_lift - 0.02
        or engage_b_endpoint_error >= 2e-3
    ):
        raise ValueError("TCP did not descend to the B seam during engage_b")

    tcp_local: dict[str, list[np.ndarray]] = {"A": [], "B": []}
    minimum_arm_clearance = math.inf
    protected_box = np.array((0.55, 0.375, 0.175))
    arm_chain = (
        "arm_link2",
        "arm_link3",
        "arm_link4",
        "arm_link5",
        "arm_link6",
        "torch",
        "tcp",
    )
    bend_frames = (
        ("arm_link1", "arm_link2", "arm_link3"),
        ("arm_link2", "arm_link3", "arm_link4"),
        ("arm_link4", "arm_link5", "arm_link6"),
    )
    minimum_bend = math.inf
    required_bend = float(data["minimum_arm_bend_angle"])

    for frame in frames:
        world_from_base = quaternion_matrix(
            frame["link_poses"][link_index["base_link"]]
        )
        base_from_world = np.linalg.inv(world_from_base)
        local_points = {
            link: (
                base_from_world
                @ np.append(
                    frame["link_poses"][link_index[link]][:3], 1.0
                )
            )[:3]
            for link in arm_chain
        }
        for first, second in zip(arm_chain, arm_chain[1:]):
            for ratio in np.linspace(0.0, 1.0, 21):
                point = (
                    (1.0 - ratio) * local_points[first]
                    + ratio * local_points[second]
                )
                minimum_arm_clearance = min(
                    minimum_arm_clearance,
                    signed_box_clearance(point, protected_box),
                )
        points_world = {
            link: np.asarray(frame["link_poses"][link_index[link]][:3])
            for triple in bend_frames
            for link in triple
        }
        for previous, joint, following in bend_frames:
            minimum_bend = min(
                minimum_bend,
                bend_clearance(
                    points_world[previous],
                    points_world[joint],
                    points_world[following],
                ),
            )
        if frame["phase"] == "weld_a":
            tcp_local["A"].append(local_points["tcp"])
        elif frame["phase"] == "weld_b":
            tcp_local["B"].append(local_points["tcp"])

    for name in ("A", "B"):
        tcp_local_array = np.asarray(tcp_local[name])
        middle = tcp_local_array[
            int(0.45 * len(tcp_local_array)) :
            int(0.55 * len(tcp_local_array))
        ]
        if (
            tcp_local_array[0, 1] * tcp_local_array[-1, 1] >= 0.0
            or abs(tcp_local_array[0, 1]) <= 0.325
            or abs(tcp_local_array[-1, 1]) <= 0.325
        ):
            raise ValueError(f"TCP did not change sides on target {name}")
        if np.min(middle[:, 0]) >= -0.50:
            raise ValueError(
                f"TCP crossed target {name} without going behind the chassis"
            )
        weld_summaries[name]["tcp_local"] = tcp_local_array
        weld_summaries[name]["middle_min_x"] = float(np.min(middle[:, 0]))
    if minimum_arm_clearance <= 0.0:
        raise ValueError("Arm, torch, or TCP entered the protected chassis box")
    if minimum_bend < required_bend:
        raise ValueError("Arm bend angle fell below the singularity margin")

    duration = float(frames[-1]["t"]) - float(frames[0]["t"])
    print(f"URDF       : {args.urdf}")
    print(f"Trajectory : {args.trajectory}")
    print(f"Frames     : {len(frames)}")
    print(
        f"Cylinder   : X=[{cylinder_min_x:.1f}, {cylinder_max_x:.1f}] m, "
        f"R={radius:.1f} m"
    )
    print(f"Targets    : A={target_a_x:.1f} m, B={target_b_x:.1f} m")
    for name in ("A", "B"):
        summary = weld_summaries[name]
        base_x = np.asarray(summary["base_x"])
        tcp_local_array = np.asarray(summary["tcp_local"])
        target_x = target_a_x if name == "A" else target_b_x
        print(
            f"Target {name}   : base X {base_x[0]:.3f} -> "
            f"{base_x[-1]:.3f} m (seam={target_x:.3f} m, "
            f"sweep={float(summary['angular_sweep']):.3f} rad)"
        )
        print(
            f"Bypass {name}   : local Y {tcp_local_array[0, 1]:.3f} -> "
            f"{tcp_local_array[-1, 1]:.3f} m, "
            f"middle min X={float(summary['middle_min_x']):.3f} m"
        )
    print(
        f"TCP lift   : {actual_lift:.3f} m "
        f"(base error={lift_base_error:.4f} m)"
    )
    print(
        f"Lift carry : relative error={transfer_hold_error:.6f} m, "
        f"height error={transfer_height_error:.6f} m, "
        f"B height={b_arrival_height:.3f} m, "
        f"above-seam error={b_above_seam_error:.6f} m"
    )
    print(
        f"Engage B   : TCP drop={engage_b_drop:.3f} m, "
        f"endpoint error={engage_b_endpoint_error:.6f} m"
    )
    print(
        f"Clearance  : all-phase arm/chassis minimum="
        f"{minimum_arm_clearance:.4f} m"
    )
    print(f"Arm bends  : minimum={math.degrees(minimum_bend):.1f} deg")
    print(f"Duration   : {duration:.3f} s")
    print(f"Phases     : {', '.join(phases)}")


def main() -> None:
    args = parse_args()
    data = load_trajectory(args.trajectory)
    visuals = load_urdf_visuals(args.urdf)
    validate(args, data, {visual.link for visual in visuals})
    if args.check:
        print("Visualization inputs and task invariants: PASS")
        return

    try:
        import meshcat
        import meshcat.geometry as geometry
        import meshcat.transformations as transformations
    except ImportError as error:
        raise SystemExit("Meshcat is required: python -m pip install meshcat") from error

    viewer = meshcat.Visualizer()
    print(f"Viewer URL: {viewer.url()}")

    cylinder_min_x = float(data["cylinder_min_x"])
    cylinder_max_x = float(data["cylinder_max_x"])
    length = float(data["cylinder_length"])
    radius = float(data["cylinder_radius"])
    center_x = 0.5 * (cylinder_min_x + cylinder_max_x)
    center_z = radius
    target_a_x = float(data["target_a_x"])
    target_b_x = float(data["target_b_x"])
    stand_off = float(data["tcp_standoff"])
    base_clearance = float(data["base_surface_clearance"])

    cylinder_transform = (
        transformations.translation_matrix([center_x, 0.0, center_z])
        @ transformations.rotation_matrix(-math.pi / 2.0, [0.0, 0.0, 1.0])
    )
    viewer["environment"]["cylinder_shell"].set_object(
        geometry.Cylinder(length, radius),
        geometry.MeshLambertMaterial(color=0x355B73, opacity=0.10),
    )
    viewer["environment"]["cylinder_shell"].set_transform(cylinder_transform)

    for index, x_value in enumerate((cylinder_min_x, cylinder_max_x)):
        viewer["environment"]["end_rings"][str(index)].set_object(
            geometry.Line(
                geometry.PointsGeometry(circle_points(x_value, radius, center_z)),
                geometry.LineBasicMaterial(color=0x7297AA),
            )
        )
    for index, angle in enumerate(
        (0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi)
    ):
        guide = np.array(
            [
                [cylinder_min_x, cylinder_max_x],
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

    target_specs = (
        ("target_a", target_a_x, 0xFF9F0A),
        ("target_b", target_b_x, 0x64D2FF),
    )
    for name, x_value, color in target_specs:
        viewer["targets"][name].set_object(
            geometry.Line(
                geometry.PointsGeometry(
                    circle_points(x_value, radius - stand_off, center_z)
                ),
                geometry.LineBasicMaterial(color=color),
            )
        )
    for name, x_value, color in (
        ("a_start_side", float(data["vehicle_a_track_start_x"]), 0xAF52DE),
        ("a_end_side", float(data["vehicle_a_track_end_x"]), 0x5E5CE6),
        ("b_start_side", float(data["vehicle_b_track_start_x"]), 0xAF52DE),
        ("b_end_side", float(data["vehicle_b_track_end_x"]), 0x5E5CE6),
    ):
        viewer["paths"][name].set_object(
            geometry.Line(
                geometry.PointsGeometry(
                    circle_points(x_value, radius - base_clearance, center_z)
                ),
                geometry.LineBasicMaterial(color=color),
            )
        )

    frames = data["frames"]
    path_specs = (
        ("base_actual", "base_xyz", 0x32ADE6),
        ("base_target", "base_target_xyz", 0x5E5CE6),
        ("tcp_actual", "tcp_xyz", 0x30D158),
        ("tcp_target", "tcp_target_xyz", 0xFFD60A),
    )
    for name, field, color in path_specs:
        points = np.asarray([frame[field] for frame in frames], dtype=float)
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
                        quaternion_matrix(
                            frame["link_poses"][link_index[link]]
                        )
                    )
                viewer["tcp_target"].set_transform(
                    transformations.translation_matrix(
                        frame["tcp_target_xyz"]
                    )
                )
                previous_t = frame_t
            if args.once:
                break
    except KeyboardInterrupt:
        print("\nVisualization stopped.")


if __name__ == "__main__":
    main()
