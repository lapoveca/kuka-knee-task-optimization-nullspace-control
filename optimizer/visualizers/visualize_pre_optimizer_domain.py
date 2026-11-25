#!/usr/bin/env python3
"""Pre-optimizer geometry and task-context visualizer.

Generates review figures from:
  - a task envelope,
  - the placement domain configuration,
  - the attachment catalog,
  - the robot URDF.

This tool never runs optimization, inverse kinematics, collision checks,
or controller code.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pinocchio as pin
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle as MplRectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = Path(__file__).resolve().parent
OPTIMIZER_DIR = HERE.parent
if str(OPTIMIZER_DIR) not in sys.path:
    sys.path.insert(0, str(OPTIMIZER_DIR))

from attachment import make_attachment_catalog
from placement_domain import PlacementDomain
from robot_model import RobotModel
from task_envelope import TaskEnvelope
from tibia_collision import TibiaCollisionChecker
from transforms import validate_transform

TIBIA_LENGTH_M = 0.31
TIBIA_RADIUS_M = 0.03
ARROW_LENGTH_M = 0.02

ARM_COLORS = {
    "+X": "tab:red",
    "-X": "tab:blue",
    "+Y": "tab:green",
    "-Y": "tab:orange",
}


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def matrix(value, name: str) -> np.ndarray:
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise ValueError(f"{name} must be a finite 4x4 transform")
    validate_transform(value)
    return value


def transform_points(points: np.ndarray, transform: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must have shape (n, 3)")
    return points @ transform[:3, :3].T + transform[:3, 3]


def read_stl(path: Path) -> np.ndarray:
    raw = Path(path).read_bytes()
    if raw[:5] == b"solid" and b"facet" in raw[:512]:
        return _read_ascii_stl(raw)
    return _read_binary_stl(raw)


def _read_binary_stl(raw: bytes) -> np.ndarray:
    if len(raw) < 84:
        raise ValueError("binary STL file is too short")
    triangle_count = int(struct.unpack("<I", raw[80:84])[0])
    expected = 84 + triangle_count * 50
    if len(raw) < expected:
        raise ValueError("binary STL file is truncated")
    records = np.frombuffer(raw[84:expected], dtype=np.uint8).reshape(
        triangle_count, 50
    )
    first = records[:, 12:24].copy().view(np.float32).reshape(-1, 3)
    second = records[:, 24:36].copy().view(np.float32).reshape(-1, 3)
    third = records[:, 36:48].copy().view(np.float32).reshape(-1, 3)
    return np.stack((first, second, third), axis=1).astype(float)


def _read_ascii_stl(raw: bytes) -> np.ndarray:
    text = raw.decode("ascii", errors="ignore")
    vertices = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[0] == "vertex":
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if not vertices or len(vertices) % 3:
        raise ValueError("ASCII STL file does not contain complete triangles")
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def box_faces(lower: np.ndarray, upper: np.ndarray) -> list[list[list[float]]]:
    lower = np.asarray(lower, dtype=float)
    upper = np.asarray(upper, dtype=float)
    x0, y0, z0 = lower
    x1, y1, z1 = upper
    return [
        [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0]],
        [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        [[x0, y1, z0], [x1, y1, z0], [x1, y1, z1], [x0, y1, z1]],
        [[x0, y0, z0], [x0, y1, z0], [x0, y1, z1], [x0, y0, z1]],
        [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
    ]


def cylinder_faces(
    radius: float, length: float, segments: int = 48
) -> np.ndarray:
    theta = np.linspace(0.0, 2.0 * np.pi, segments + 1)
    ring_x0 = np.full(segments + 1, 0.0)
    ring_x1 = np.full(segments + 1, length)
    bottom = np.column_stack(
        (ring_x0, radius * np.cos(theta), radius * np.sin(theta))
    )
    top = np.column_stack(
        (ring_x1, radius * np.cos(theta), radius * np.sin(theta))
    )
    center_bottom = np.array([0.0, 0.0, 0.0])
    center_top = np.array([length, 0.0, 0.0])
    faces = []
    for index in range(segments):
        faces.append([bottom[index], bottom[index + 1], top[index]])
        faces.append([bottom[index + 1], top[index + 1], top[index]])
        faces.append([center_bottom, bottom[index], bottom[index + 1]])
        faces.append([center_top, top[index], top[index + 1]])
    return np.asarray(faces, dtype=float)


def draw_frame(ax, transform, length=0.05, width=2.0, alpha=1.0, label=None):
    origin = transform[:3, 3]
    colors = ("tab:red", "tab:green", "tab:blue")
    for index, color in enumerate(colors):
        direction = transform[:3, index]
        ax.quiver(
            origin[0],
            origin[1],
            origin[2],
            direction[0] * length,
            direction[1] * length,
            direction[2] * length,
            color=color,
            linewidth=width,
            alpha=alpha,
            arrow_length_ratio=0.18,
        )
    if label:
        ax.text(
            origin[0],
            origin[1],
            origin[2],
            label,
            fontsize=7,
            color="black",
        )


def set_proportional_limits(ax, points, pad: float = 0.05) -> None:
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) == 0:
        raise ValueError("points must be a nonempty (n, 3) array")
    lower = points.min(axis=0)
    upper = points.max(axis=0)
    center = 0.5 * (lower + upper)
    span = np.maximum(upper - lower, 1e-6)
    half = 0.5 * span * (1.0 + pad)
    ax.set_xlim(center[0] - half[0], center[0] + half[0])
    ax.set_ylim(center[1] - half[1], center[1] + half[1])
    ax.set_zlim(center[2] - half[2], center[2] + half[2])
    ax.set_box_aspect(tuple(span))


def set_explicit_2d_limits(ax, points, first: int, second: int, pad=0.05):
    points = np.asarray(points, dtype=float)
    lower = points.min(axis=0)
    upper = points.max(axis=0)
    center = 0.5 * (lower + upper)
    span = np.maximum(upper - lower, 1e-6)
    half = 0.5 * span * (1.0 + pad)
    ax.set_xlim(center[first] - half[first], center[first] + half[first])
    ax.set_ylim(center[second] - half[second], center[second] + half[second])


def draw_domain_3d(ax, domain: PlacementDomain, alpha: float = 0.18) -> None:
    for rectangle in domain.rectangles():
        lower = np.array([
            rectangle.x_min_m,
            rectangle.y_min_m,
            rectangle.z_min_exclusive_m,
        ])
        upper = np.array([
            rectangle.x_max_m,
            rectangle.y_max_m,
            rectangle.z_max_m,
        ])
        faces = box_faces(lower, upper)
        collection = Poly3DCollection(
            faces,
            alpha=alpha,
            facecolor=ARM_COLORS.get(rectangle.arm, "tab:blue"),
            edgecolor="tab:blue",
            linewidths=0.6,
        )
        ax.add_collection3d(collection)


def save_figure(fig, path: Path) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def write_readme(path: Path, context: dict) -> None:
    lines = [
        "# Pre-optimizer visual review",
        "",
        "This directory contains geometry and task-context review figures.",
        "It does **not** contain optimizer results, feasibility guarantees,",
        "or measured robot performance.",
        "",
        "## Mode",
        "",
        "- Config-only pre-optimizer review.",
        "- No proposal pool is used or required.",
        f"- Robot posture source: `{context['posture_source']}`",
        "",
        "## Figures",
        "",
        "- `placement_domain_3d.png`: full placement domain with the robot",
        "  base frame at the origin.",
        "- `placement_domain_projections.png`: XY, XZ, and YZ views of the",
        "  full domain.",
        "- `robot_scene.png`: robot URDF collision meshes and placement",
        "  domain. No tibia, femur, or EE frame is shown because placing",
        "  the femur reference inside the domain would require IK.",
        "- `tibia_attachments_3d.png`: nine attachment origins and short",
        "  EE `+z` direction indicators in the tibia frame.",
        "- `tibia_attachment_cross_section.png`: peripheral ring cross-section",
        "  and axial-mount location.",
        "",
        "## Important limitations",
        "",
        "- The placement domain is a geometric restriction, not a",
        "  feasibility map.",
        "- The robot mesh is a URDF collision model, not a clinical anatomy",
        "  model.",
        "- The tibia is a simplified cylinder, not patient anatomy.",
        "- No collision, reachability, force-capacity, or controller claim is",
        "  made by these figures.",
    ]
    path.write_text("\n".join(lines) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--task-envelope",
        type=Path,
        required=True,
        help="Task envelope directory containing task.json and arrays",
    )
    parser.add_argument(
        "--placement-domain",
        type=Path,
        default=Path("configs/placement_domain.json"),
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--nominal-posture",
        type=str,
        default=None,
        help=(
            "Comma-separated seven joint values in radians. "
            "Default: mid-range URDF joint posture."
        ),
    )
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)

    domain = PlacementDomain.from_json(args.placement_domain)
    task = TaskEnvelope(args.task_envelope)
    robot = RobotModel()
    checker = TibiaCollisionChecker(robot)
    catalog = {
        item["attachment_id"]: item
        for item in make_attachment_catalog()
    }

    mesh_records = []
    for geometry_object in checker.geom.geometryObjects:
        triangles = read_stl(geometry_object.meshPath)
        scale = np.asarray(geometry_object.meshScale, dtype=float)
        if scale.shape == (3,):
            triangles = triangles * scale
        mesh_records.append((geometry_object.name, triangles))

    def robot_mesh_triangles(q: np.ndarray) -> list[tuple[str, np.ndarray]]:
        pin.updateGeometryPlacements(
            robot._model,
            robot._data,
            checker.geom,
            checker.geom_data,
            robot._configuration(q),
        )
        rendered = []
        for (name, triangles), pose in zip(
            mesh_records, checker.geom_data.oMg
        ):
            rendered.append(
                (
                    name,
                    transform_points(
                        triangles.reshape(-1, 3), pose.homogeneous
                    ).reshape(-1, 3, 3),
                )
            )
        return rendered

    if args.nominal_posture is not None:
        q = np.asarray(
            [float(value) for value in args.nominal_posture.split(",")],
            dtype=float,
        )
        if q.shape != (7,):
            raise ValueError("nominal posture must contain seven values")
        posture_source = "user-supplied nominal posture"
    else:
        q = 0.5 * (robot.position_lower + robot.position_upper)
        posture_source = "mid-range URDF joint posture"

    domain_corners = []
    for rectangle in domain.rectangles():
        domain_corners.append(np.array([
            rectangle.x_min_m,
            rectangle.y_min_m,
            rectangle.z_min_exclusive_m,
        ]))
        domain_corners.append(np.array([
            rectangle.x_max_m,
            rectangle.y_max_m,
            rectangle.z_max_m,
        ]))
    domain_corners = np.asarray(domain_corners, dtype=float)

    # ------------------------------------------------------------------
    # Placement domain, 3D
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")
    draw_domain_3d(ax, domain, alpha=0.18)
    draw_frame(ax, np.eye(4), 0.08, width=2.5, label="B\nrobot base")

    set_proportional_limits(ax, domain_corners, pad=0.05)
    ax.set_xlabel("Base X [m]")
    ax.set_ylabel("Base Y [m]")
    ax.set_zlabel("Base Z [m]")
    ax.set_title(
        "Placement domain\n"
        "Geometric domain for the femur reference origin; not a "
        "feasibility map."
    )
    save_figure(fig, args.output_dir / "placement_domain_3d.png")

    # ------------------------------------------------------------------
    # Placement domain, projections
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    projection_specs = (
        (0, 1, "Base X [m]", "Base Y [m]", "XY projection"),
        (0, 2, "Base X [m]", "Base Z [m]", "XZ projection"),
        (1, 2, "Base Y [m]", "Base Z [m]", "YZ projection"),
    )
    for ax, (first, second, x_label, y_label, title) in zip(
        axes, projection_specs
    ):
        for rectangle in domain.rectangles():
            lower = np.array([
                rectangle.x_min_m,
                rectangle.y_min_m,
                rectangle.z_min_exclusive_m,
            ])
            upper = np.array([
                rectangle.x_max_m,
                rectangle.y_max_m,
                rectangle.z_max_m,
            ])
            ax.add_patch(
                MplRectangle(
                    (lower[first], lower[second]),
                    upper[first] - lower[first],
                    upper[second] - lower[second],
                    facecolor=ARM_COLORS[rectangle.arm],
                    alpha=0.25,
                    edgecolor=ARM_COLORS[rectangle.arm],
                    linewidth=0.8,
                )
            )
        ax.scatter(0.0, 0.0, marker="o", s=45, color="black", zorder=5)
        ax.annotate(
            "robot base",
            (0.0, 0.0),
            textcoords="offset points",
            xytext=(6, 6),
            fontsize=7,
        )
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_label)
        ax.set_title(title)
        set_explicit_2d_limits(
            ax, domain_corners, first, second, pad=0.08
        )
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.25)
    handles = [
        Line2D(
            [0],
            [0],
            marker="s",
            color="w",
            markerfacecolor=color,
            markeredgecolor="black",
            markersize=8,
            label=f"{arm} domain",
        )
        for arm, color in ARM_COLORS.items()
    ]
    fig.legend(
        handles=handles,
        loc="lower center",
        ncol=4,
        fontsize=7,
        frameon=False,
    )
    fig.suptitle(
        "Placement-domain projections\n"
        "Shaded regions are the geometric domain; the central plate is "
        "excluded."
    )
    save_figure(fig, args.output_dir / "placement_domain_projections.png")

    # ------------------------------------------------------------------
    # Robot scene
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection="3d")
    draw_domain_3d(ax, domain, alpha=0.10)

    mesh_points = []
    for name, triangles in robot_mesh_triangles(q):
        collection = Poly3DCollection(
            triangles,
            alpha=0.22,
            facecolor="tab:gray",
            edgecolor="none",
        )
        ax.add_collection3d(collection)
        mesh_points.append(triangles.reshape(-1, 3)[::50])

    draw_frame(ax, np.eye(4), 0.08, width=2.5, label="B\nrobot base")

    scene_points = np.vstack(
        [domain_corners, *mesh_points]
    )
    set_proportional_limits(ax, scene_points, pad=0.05)
    ax.set_xlabel("Base X [m]")
    ax.set_ylabel("Base Y [m]")
    ax.set_zlabel("Base Z [m]")
    ax.set_title(
        "Robot and placement domain\n"
        "Robot geometry is a URDF collision model."
    )
    save_figure(fig, args.output_dir / "robot_scene.png")

    # ------------------------------------------------------------------
    # Attachment catalog in tibia frame
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    cylinder_local = cylinder_faces(TIBIA_RADIUS_M, TIBIA_LENGTH_M)
    tibia_collection = Poly3DCollection(
        cylinder_local,
        alpha=0.22,
        facecolor="tab:orange",
        edgecolor="black",
        linewidths=0.4,
    )
    ax.add_collection3d(tibia_collection)

    attachment_points = [cylinder_local.reshape(-1, 3)]
    for attachment_id, attachment in catalog.items():
        origin = attachment["X_TE"][:3, 3]
        ee_z_in_tibia = attachment["X_TE"][:3, 2]
        is_axial = attachment_id == "axial_inline"
        color = "tab:red" if is_axial else "tab:blue"
        marker = "s" if is_axial else "o"
        ax.scatter(
            origin[0],
            origin[1],
            origin[2],
            s=35,
            marker=marker,
            color=color,
            edgecolor="black",
            linewidth=0.4,
            depthshade=False,
        )
        ax.quiver(
            origin[0],
            origin[1],
            origin[2],
            ee_z_in_tibia[0] * ARROW_LENGTH_M,
            ee_z_in_tibia[1] * ARROW_LENGTH_M,
            ee_z_in_tibia[2] * ARROW_LENGTH_M,
            color=color,
            linewidth=1.5,
            arrow_length_ratio=0.3,
        )
        attachment_points.append(origin.reshape(1, 3))

    draw_frame(ax, np.eye(4), 0.05, label="T")

    handles = [
        Line2D(
            [0],
            [0],
            marker="s",
            color="w",
            markerfacecolor="tab:red",
            markeredgecolor="black",
            markersize=8,
            label="axial in-line mount",
        ),
        Line2D(
            [0],
            [0],
            marker="o",
            color="w",
            markerfacecolor="tab:blue",
            markeredgecolor="black",
            markersize=8,
            label="peripheral ring mount",
        ),
        Line2D(
            [0],
            [0],
            color="tab:blue",
            linewidth=1.5,
            label="EE +z direction",
        ),
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=7)

    set_proportional_limits(
        ax, np.vstack(attachment_points), pad=0.15
    )
    ax.set_xlabel("Tibia X [m]")
    ax.set_ylabel("Tibia Y [m]")
    ax.set_zlabel("Tibia Z [m]")
    ax.set_title(
        "Attachment catalog in tibia frame\n"
        "Cylinder axis is tibia +x. Short arrows show EE +z directions."
    )
    save_figure(fig, args.output_dir / "tibia_attachments_3d.png")

    # ------------------------------------------------------------------
    # Cross-section
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(7, 6))
    circle = plt.Circle(
        (0.0, 0.0),
        TIBIA_RADIUS_M,
        fill=False,
        edgecolor="black",
        linewidth=1.5,
    )
    ax.add_patch(circle)

    peripheral_ids = [
        attachment_id
        for attachment_id in catalog
        if attachment_id.startswith("peripheral")
    ]
    for attachment_id in peripheral_ids:
        origin = catalog[attachment_id]["X_TE"][:3, 3]
        ax.scatter(
            origin[1],
            origin[2],
            s=32,
            color="tab:blue",
            edgecolor="black",
            linewidth=0.3,
        )
        ax.annotate(
            attachment_id,
            (origin[1], origin[2]),
            textcoords="offset points",
            xytext=(6, 6),
            fontsize=7,
        )

    axial_origin = catalog["axial_inline"]["X_TE"][:3, 3]
    ax.scatter(
        axial_origin[1],
        axial_origin[2],
        s=55,
        marker="s",
        color="tab:red",
        edgecolor="black",
    )
    ax.annotate(
        "axial_inline\nx_T = 0.31 m",
        (axial_origin[1], axial_origin[2]),
        textcoords="offset points",
        xytext=(8, -14),
        fontsize=7,
    )

    ax.annotate(
        "",
        xy=(
            TIBIA_RADIUS_M * np.cos(np.pi / 4),
            TIBIA_RADIUS_M * np.sin(np.pi / 4),
        ),
        xytext=(0.0, 0.0),
        arrowprops=dict(arrowstyle="<->", color="black", lw=1.0),
    )
    ax.text(
        0.018,
        0.018,
        "0.03 m radial offset",
        fontsize=7,
        rotation=45,
        ha="center",
    )

    ax.set_xlabel("Tibia Y [m]")
    ax.set_ylabel("Tibia Z [m]")
    ax.set_xlim(-0.06, 0.06)
    ax.set_ylim(-0.06, 0.06)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    ax.set_title(
        "Peripheral attachment cross-section at x_T = 0.28 m\n"
        "The axial mount lies 0.03 m further distal, at x_T = 0.31 m."
    )
    save_figure(fig, args.output_dir / "tibia_attachment_cross_section.png")

    # ------------------------------------------------------------------
    # Checks and README
    # ------------------------------------------------------------------
    checks = {
        "status": "pre_optimizer_geometry_review_PASS",
        "mode": "config_only",
        "posture_source": posture_source,
        "inputs": {
            "task_envelope": str(args.task_envelope.resolve()),
            "task_envelope_sha256": sha256(
                args.task_envelope / "task.json"
            ),
            "placement_domain": str(args.placement_domain.resolve()),
            "placement_domain_sha256": sha256(args.placement_domain),
            "robot_urdf": str(robot.urdf_path),
            "robot_urdf_sha256": robot.urdf_sha256,
        },
        "task_envelope_summary": {
            "samples": int(len(task.time_s)),
            "duration_s": float(task.time_s[-1] - task.time_s[0]),
            "phases": len(task.phases),
            "groups": list(task.groups),
            "wrench_cases": int(task.wrenches.shape[0]),
        },
        "placement_domain_summary": domain.metadata(),
        "figures": [
            "placement_domain_3d.png",
            "placement_domain_projections.png",
            "robot_scene.png",
            "tibia_attachments_3d.png",
            "tibia_attachment_cross_section.png",
        ],
        "scope": (
            "Geometry and task-context review only. No optimization, IK, "
            "collision, force-capacity, safety, or controller claim."
        ),
    }
    (args.output_dir / "checks.json").write_text(
        json.dumps(checks, indent=2, allow_nan=False) + "\n"
    )
    write_readme(
        args.output_dir / "README.md",
        {
            "posture_source": posture_source,
        },
    )

    print(
        json.dumps(
            {
                "status": checks["status"],
                "output_dir": str(args.output_dir),
                "mode": checks["mode"],
                "posture_source": posture_source,
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())