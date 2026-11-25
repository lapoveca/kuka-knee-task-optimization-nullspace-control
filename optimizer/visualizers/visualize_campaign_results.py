#!/usr/bin/env python3
"""Generic post-campaign visualizer.

Reads a completed optimizer campaign and produces a review atlas.
Works for any task envelope; no task-specific assumptions.

Run from optimizer/:

    python3 visualizers/visualize_campaign_results.py \
        CAMPAIGN_DIR OUTPUT_DIR --top 5

Add --gif to generate motion GIFs (slow).
"""
from __future__ import annotations

import argparse
import csv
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
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle as MplRectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
OPTIMIZER_DIR = HERE.parent
if str(OPTIMIZER_DIR) not in sys.path:
    sys.path.insert(0, str(OPTIMIZER_DIR))

from attachment import make_attachment_catalog
from robot_model import RobotModel
from task_envelope import TaskEnvelope
from tibia_collision import TibiaCollisionChecker
from transforms import validate_transform

TIBIA_LENGTH_M = 0.31
TIBIA_RADIUS_M = 0.03

ARM_COLORS = {
    "+X": "tab:red",
    "-X": "tab:blue",
    "+Y": "tab:green",
    "-Y": "tab:orange",
}

STAGE_COLORS = [
    ("No screen pass", "#aaaaaa", 0),
    ("Screen pass", "#5585bd", 1),
    ("Audited", "#d28732", 2),
    ("Ranked", "#208158", 3),
]

SENSITIVITY_POLICIES = [
    ("campaign", None),
    ("equal_components", (1 / 3, 1 / 3, 1 / 3)),
    ("capability_focus", (0.8, 0.1, 0.1)),
    ("joint_room_focus", (0.1, 0.1, 0.8)),
]


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_json(path: Path):
    return json.loads(Path(path).read_text())


def read_csv(path: Path) -> list[dict]:
    with Path(path).open(newline="") as stream:
        return list(csv.DictReader(stream))


def require(condition, message: str) -> None:
    if not condition:
        raise ValueError(message)


def matrix(value) -> np.ndarray:
    value = np.asarray(value, dtype=float)
    require(
        value.shape == (4, 4) and np.isfinite(value).all(),
        "Expected a finite 4x4 transform",
    )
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
    count = int(struct.unpack("<I", raw[80:84])[0])
    expected = 84 + count * 50
    if len(raw) < expected:
        raise ValueError("binary STL file is truncated")
    records = np.frombuffer(raw[84:expected], dtype=np.uint8).reshape(count, 50)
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


def box_faces(lower: np.ndarray, upper: np.ndarray) -> list:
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


def cylinder_faces(radius: float, length: float, segments: int = 48) -> np.ndarray:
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


def draw_frame(
    ax,
    transform,
    label=None,
    length=0.05,
    width=2.0,
    alpha=1.0,
    dashed=False,
):
    origin = transform[:3, 3]
    for index, color in enumerate(("tab:red", "tab:green", "tab:blue")):
        end = origin + length * transform[:3, index]
        ax.plot(
            *np.stack([origin, end]).T,
            color=color,
            linewidth=width,
            alpha=alpha,
            linestyle="--" if dashed else "-",
        )
    if label:
        ax.text(*origin, label, fontsize=7, color="black")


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


def save_figure(fig, output_dir: Path, stem: str) -> None:
    fig.savefig(
        output_dir / f"{stem}.png",
        bbox_inches="tight",
        dpi=200,
    )
    plt.close(fig)


def horizontal_bars(ax, labels, values, title):
    bars = ax.barh(labels, values, color="#39768c")
    ax.bar_label(bars, padding=4)
    ax.invert_yaxis()
    ax.margins(x=0.16)
    ax.set_title(title)


def capability_curves(path_dir: Path, task: TaskEnvelope):
    """Generic capability curve: worst active case at each loaded time."""
    cases = read_csv(path_dir / "capability_cases.csv")
    lookup = {
        (float(row["time_s"]), int(row["case_index"])): float(row["lambda_max"])
        for row in cases
    }
    curves = []
    for phase in task.phases:
        active = phase["active_case_indices"]
        if not active:
            continue
        start = float(phase["start_time_s"])
        end = float(phase["end_time_s"])
        times = sorted(
            sample_time
            for sample_time, case_index in lookup
            if start <= sample_time <= end and case_index in active
        )
        if not times:
            continue
        values = [
            min(lookup[sample_time, case_index] for case_index in active)
            for sample_time in times
        ]
        curves.append((times, values))
    return curves


def load_campaign(campaign: Path) -> dict:
    manifest = read_json(campaign / "campaign_manifest.json")
    summary = read_json(campaign / "campaign_summary.json")
    require(
        summary.get("status") == "complete",
        "Expected a completed ranked campaign",
    )

    ranking = campaign / "ranking_guarded"
    ranking_manifest = read_json(ranking / "ranking_manifest.json")
    design_ranking = read_csv(ranking / "design_ranking.csv")
    path_scores = read_csv(ranking / "path_scores.csv")

    collision_path = campaign / "collision_checks.json"
    collision = read_json(collision_path)["results"]
    require(
        sha256(collision_path) == ranking_manifest["collision_report_sha256"],
        "Collision-report hash mismatch",
    )

    proposals = read_json(campaign / "generation" / "proposals.json")
    proposal_by_id = {
        design["id"]: design for design in proposals["designs"]
    }

    screening = read_json(campaign / "screening" / "summary.json")
    screening_by_id = {
        result["design_id"]: result for result in screening["results"]
    }

    evaluation = read_json(campaign / "evaluation" / "summary.json")
    evaluation_by_id = {
        job["design_id"]: job for job in evaluation["jobs"]
    }

    screen_passes = {
        design_id
        for design_id, result in screening_by_id.items()
        if result["status"] == "pointwise_screen_pass"
    }
    audited_designs = {
        design_id
        for design_id, job in evaluation_by_id.items()
        if job["status"] == "audited_path_found"
    }
    accepted_paths = {
        str(Path(result["path"]).parent): result
        for result in collision
        if result["result"]["sampled_pass"]
    }
    eligible_paths = [
        result for result in path_scores if result["eligible"] == "True"
    ]

    best_path_by_design = {}
    for result in eligible_paths:
        design_id = result["design_id"]
        candidate = (float(result["score"]), result["path"])
        if (
            design_id not in best_path_by_design
            or candidate > (
                float(best_path_by_design[design_id]["score"]),
                best_path_by_design[design_id]["path"],
            )
        ):
            best_path_by_design[design_id] = result

    task = TaskEnvelope(manifest["task_envelope"])
    task_json = Path(manifest["task_envelope"]) / "task.json"
    require(
        sha256(task_json) == ranking_manifest["task_json_sha256"],
        "Task JSON hash mismatch",
    )

    urdf_path = next(
        Path(path)
        for path in manifest["files"]
        if Path(path).name == "med14_runtime.urdf"
    )
    require(
        sha256(urdf_path) == ranking_manifest["urdf_sha256"],
        "URDF hash mismatch",
    )

    return {
        "campaign": campaign,
        "manifest": manifest,
        "summary": summary,
        "ranking_manifest": ranking_manifest,
        "design_ranking": design_ranking,
        "path_scores": path_scores,
        "collision": collision,
        "proposals": proposals,
        "proposal_by_id": proposal_by_id,
        "screening_by_id": screening_by_id,
        "evaluation_by_id": evaluation_by_id,
        "screen_passes": screen_passes,
        "audited_designs": audited_designs,
        "accepted_paths": accepted_paths,
        "eligible_paths": eligible_paths,
        "best_path_by_design": best_path_by_design,
        "task": task,
        "task_json": task_json,
        "urdf_path": urdf_path,
    }


def render_scene(
    ax,
    configuration,
    requested_tibia,
    actual_tibia,
    actual_ee,
    caption,
    close=False,
    camera=(24, -55),
    mesh_alpha=0.5,
    show_task=True,
    fixed_limits=None,
    attachment=None,
    placement=None,
    requested_ee=None,
    requested_ee_path=None,
    actual_ee_path=None,
    requested_tibia_path=None,
    actual_tibia_path=None,
    robot=None,
    checker=None,
    meshes=None,
    cylinder=None,
):
    ax.clear()
    for geometry, triangles in zip(
        checker.geom.geometryObjects,
        [
            transform_points(
                mesh.reshape(-1, 3),
                pose.homogeneous,
            ).reshape(-1, 3, 3)
            for mesh, pose in zip(
                meshes,
                [
                    pose
                    for pose in _robot_poses(robot, checker, configuration)
                ],
            )
        ],
    ):
        ax.add_collection3d(
            Poly3DCollection(
                triangles,
                facecolor=(
                    "darkorange"
                    if geometry.name == "lbr_link_7_0"
                    else "silver"
                ),
                edgecolor="none",
                alpha=0.15 if close else mesh_alpha,
            )
        )

    poses = robot.frame_poses(configuration)
    skeleton = np.array(
        [matrix(poses[name])[:3, 3] for name in robot.chain_frames]
    )
    ax.plot(
        *skeleton.T,
        "o-",
        color="midnightblue",
        linewidth=2,
        markersize=3,
    )

    ax.add_collection3d(
        Poly3DCollection(
            transform_points(
                cylinder.reshape(-1, 3), actual_tibia
            ).reshape(-1, 3, 3),
            facecolor="steelblue",
            edgecolor="none",
            alpha=0.32,
        )
    )

    for axial_position in (0.0, 0.155, 0.31):
        theta = np.linspace(0.0, 2.0 * np.pi, 49)
        ring = np.stack(
            [
                np.full_like(theta, axial_position),
                TIBIA_RADIUS_M * np.cos(theta),
                TIBIA_RADIUS_M * np.sin(theta),
            ],
            axis=1,
        )
        ax.plot(
            *transform_points(ring, requested_tibia).T,
            color="magenta",
            linewidth=1,
            linestyle="--",
        )

    ax.plot(
        *transform_points(
            np.array([[0, 0, 0], [TIBIA_LENGTH_M, 0, 0]]),
            requested_tibia,
        ).T,
        color="magenta",
        linestyle="--",
    )

    draw_frame(ax, actual_tibia, "T actual", 0.045)
    draw_frame(
        ax, requested_tibia, "T requested", 0.035, dashed=False
    )
    draw_frame(ax, actual_ee, "E actual", 0.04)
    draw_frame(
        ax,
        requested_tibia @ np.linalg.inv(attachment),
        "E required",
        0.035,
    )

    if not close:
        draw_frame(ax, np.eye(4), "B", 0.10)
        draw_frame(ax, placement, "F", 0.08)

    if show_task:
        ax.plot(
            *requested_ee_path[:, :3, 3].T,
            color="darkorange",
            linewidth=1,
            label="Required EE path",
        )
        ax.plot(
            *actual_ee_path[:, :3, 3].T,
            color="black",
            linestyle="--",
            linewidth=1,
            label="FK EE path",
        )
        ax.plot(
            *requested_tibia_path[:, :3, 3].T,
            color="purple",
            linewidth=1,
            label="Requested tibia path",
        )
        ax.plot(
            *actual_tibia_path[:, :3, 3].T,
            color="steelblue",
            linestyle="--",
            linewidth=1,
            label="Actual tibia path",
        )

    if fixed_limits is not None:
        set_proportional_limits(ax, fixed_limits)
    else:
        set_proportional_limits(
            ax,
            np.vstack(
                [
                    transform_points(
                        cylinder.reshape(-1, 3), actual_tibia
                    ),
                    transform_points(
                        cylinder.reshape(-1, 3), requested_tibia
                    ),
                    actual_ee[:3, 3][None],
                ]
            ),
        )

    ax.view_init(*camera)
    ax.set_title(caption, fontsize=9)


def _robot_poses(robot, checker, configuration):
    pin.updateGeometryPlacements(
        robot._model,
        robot._data,
        checker.geom,
        checker.geom_data,
        robot._configuration(configuration),
    )
    return checker.geom_data.oMg


def write_readme(path: Path, context: dict) -> None:
    lines = [
        "# Post-campaign visual review",
        "",
        "This directory contains a review of a **completed optimizer",
        "campaign**. It does **not** contain new optimization results,",
        "measured hardware performance, or clinical claims.",
        "",
        "## Scope",
        "",
        f"- Campaign: `{context['campaign']}`",
        f"- Task envelope: `{context['task_envelope']}`",
        f"- Top designs reviewed: {context['top']}",
        f"- GIFs generated: {context['gif']}",
        "",
        "## Figures",
        "",
        "- `01_stage_yield`: campaign funnel.",
        "- `02_score_distribution`: score and component distributions.",
        "- `03_score_decomposition`: top-20 stacked components.",
        "- `04_tradeoff`: capability vs joint room.",
        "- `05_top_designs_table`: top-5 and top-10 tables.",
        "- `06_placement_coverage`: placement coverage by stage.",
        "- `07_attachment_yield`: arm x attachment yield.",
        "- `08_selected_path_profiles`: capability, room, velocity.",
        "- `09_collision_rejections`: rejected paths.",
        "- `10_*_scenes`: per-design 3D scenes.",
        "- `11_*_errors`: per-design FK-vs-requested error.",
        "- `12_*_motion.gif`: per-design motion (only with --gif).",
        "- `13_capability_extrema`: best/worst capability postures.",
        "- `14_same_time_comparison`: same-progress cross-design comparison.",
        "- `15_ranking_sensitivity`: ranking under alternative weights.",
        "- `16_limiting_joints`: limiting-joint frequency.",
        "- `17_per_joint_room`: per-joint room profiles.",
        "- `18_ee_error_velocity`: EE error and velocity.",
        "- `19_controller_manifest`: controller-ready manifest.",
        "",
        "## Important limitations",
        "",
        "- Capability is a nominal actuator-budget prediction, not measured",
        "  hardware load capacity.",
        "- Collision results are sampled geometric checks, not a safety",
        "  certificate.",
        "- No clinical, patient-safety, or controller-performance claim is",
        "  made by these figures.",
    ]
    path.write_text("\n".join(lines) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("campaign", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--top", type=int, default=5)
    parser.add_argument("--frames", type=int, default=60)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument(
        "--gif",
        action="store_true",
        help="Generate motion GIFs (slow). Default: off.",
    )
    args = parser.parse_args()

    campaign = args.campaign.resolve()
    output = args.output.resolve()
    require(args.top > 0, "--top must be positive")
    require(not output.exists(), f"Output directory already exists: {output}")
    require(
        not output.is_relative_to(campaign),
        "Output directory must be outside the campaign directory",
    )

    data = load_campaign(campaign)
    output.mkdir(parents=True)

    task = data["task"]
    phases = task.phases
    design_ranking = data["design_ranking"]
    path_scores = data["path_scores"]
    collision = data["collision"]
    proposals = data["proposals"]
    proposal_by_id = data["proposal_by_id"]
    screen_passes = data["screen_passes"]
    audited_designs = data["audited_designs"]
    eligible_paths = data["eligible_paths"]
    best_path_by_design = data["best_path_by_design"]

    robot = RobotModel()
    checker = TibiaCollisionChecker(robot)
    meshes = [
        read_stl(geometry.meshPath)
        * np.asarray(geometry.meshScale, dtype=float)
        for geometry in checker.geom.geometryObjects
    ]
    cylinder = cylinder_faces(TIBIA_RADIUS_M, TIBIA_LENGTH_M)

    def robot_geometry(configuration):
        pin.updateGeometryPlacements(
            robot._model,
            robot._data,
            checker.geom,
            checker.geom_data,
            robot._configuration(configuration),
        )
        return [
            transform_points(
                mesh.reshape(-1, 3), pose.homogeneous
            ).reshape(-1, 3, 3)
            for mesh, pose in zip(meshes, checker.geom_data.oMg)
        ]

    selected = []
    for ranked in design_ranking[: args.top]:
        path_directory = Path(ranked["path"])
        trajectory_path = path_directory / "whole_trajectory_path.npz"
        require(
            trajectory_path.resolve().is_relative_to(campaign),
            "Selected trajectory lies outside campaign directory",
        )
        require(
            sha256(trajectory_path) == ranked["path_sha256"],
            "Selected trajectory hash mismatch",
        )
        with np.load(trajectory_path, allow_pickle=False) as saved:
            time = np.asarray(saved["time_s"], dtype=float)
            joints = np.asarray(saved["q"], dtype=float)
            attachment = matrix(saved["A"])
            placement = matrix(saved["X_BF"])

        room = np.rad2deg(
            np.minimum(
                joints - robot.position_lower,
                robot.position_upper - joints,
            )
        )
        curves = capability_curves(path_directory, task)
        selected.append(
            {
                "ranked": ranked,
                "time": time,
                "joints": joints,
                "room": room,
                "capability_curves": curves,
                "attachment": attachment,
                "placement": placement,
                "path_directory": path_directory,
                "trajectory_path": trajectory_path,
            }
        )

    plt.rcParams.update(
        {
            "axes.spines.top": False,
            "axes.spines.right": False,
            "figure.dpi": 120,
        }
    )

    # 01: Stage yield
    figure, axes = plt.subplots(
        1, 2, figsize=(12, 4), layout="constrained"
    )
    horizontal_bars(
        axes[0],
        [
            "Generated",
            "Screen pass",
            "Audited >=1 path",
            "Accepted >=1 path",
            "Ranked",
        ],
        [
            len(proposal_by_id),
            len(screen_passes),
            len(audited_designs),
            len({r["design_id"] for r in path_scores}),
            len(design_ranking),
        ],
        "Design counts",
    )
    horizontal_bars(
        axes[1],
        ["Audited", "Collision accepted", "Eligible"],
        [
            len(collision),
            len(path_scores),
            len(eligible_paths),
        ],
        "Path counts",
    )
    save_figure(figure, output, "01_stage_yield")

    # 02: Score distribution
    scores = [float(r["score"]) for r in eligible_paths]
    figure, axes = plt.subplots(
        1, 2, figsize=(12, 4), layout="constrained"
    )
    axes[0].hist(scores, bins=30, color="#39768c")
    axes[0].set(
        xlabel="Path score",
        ylabel="Count",
        title="All eligible path scores",
    )
    for field, label, color in (
        ("component_min", "Minimum capability", "tab:blue"),
        ("component_mean", "Active-time mean", "tab:orange"),
        ("component_joint", "Joint comfort", "tab:green"),
    ):
        values = [float(r[field]) for r in eligible_paths]
        axes[1].hist(
            values,
            bins=30,
            alpha=0.5,
            label=label,
            color=color,
        )
    axes[1].legend(fontsize=7)
    axes[1].set(
        xlabel="Normalized component",
        ylabel="Count",
        title="Score component distributions",
    )
    save_figure(figure, output, "02_score_distribution")

    # 03: Score decomposition
    top_twenty = list(reversed(design_ranking[:20]))
    figure, axis = plt.subplots(figsize=(10, 8))
    left = np.zeros(len(top_twenty))
    for field, label in (
        ("component_min", "Minimum capability"),
        ("component_mean", "Active-time mean"),
        ("component_joint", "Joint comfort"),
    ):
        values = np.array([float(r[field]) for r in top_twenty])
        axis.barh(
            [r["design_id"] for r in top_twenty],
            values,
            left=left,
            label=label,
        )
        left += values
    axis.set(
        xlabel="Weighted score",
        title="Top 20 designs: score decomposition",
    )
    axis.legend()
    save_figure(figure, output, "03_score_decomposition")

    # 04: Tradeoff
    figure, axis = plt.subplots(figsize=(8, 5))
    for eligible, label in (
        ("False", "Buffer not met"),
        ("True", "Eligible"),
    ):
        results = [
            r for r in path_scores if r["eligible"] == eligible
        ]
        axis.scatter(
            [float(r["extra_room_deg"]) for r in results],
            [float(r["min_lambda"]) for r in results],
            label=label,
            alpha=0.6,
        )
    axis.axvline(
        data["ranking_manifest"]["min_extra_deg"],
        linestyle="--",
        color="black",
    )
    axis.set(
        xlabel="Extra joint room beyond reserve [deg]",
        ylabel="Minimum capability multiplier",
        title="All collision-accepted paths",
    )
    axis.legend()
    save_figure(figure, output, "04_tradeoff")

    # 05: Top designs table
    for count in (5, 10):
        rows = design_ranking[:count]
        figure, axis = plt.subplots(figsize=(12, 0.5 * count + 2))
        axis.axis("off")
        table = axis.table(
            cellText=[
                [
                    str(r["rank"]),
                    r["design_id"],
                    f"{float(r['min_lambda']):.2f}",
                    f"{float(r['minimum_hard_room_deg']):.2f}",
                    f"{float(r['score']):.3f}",
                ]
                for r in rows
            ],
            colLabels=[
                "Rank",
                "Design",
                "Min capability",
                "Min room [deg]",
                "Score",
            ],
            loc="center",
        )
        table.auto_set_font_size(False)
        table.set_fontsize(7)
        table.scale(1, 1.4)
        axis.set_title(f"Top {count} ranked designs")
        save_figure(figure, output, f"05_top_{count}_designs")
        with (output / f"top_{count}_designs.csv").open(
            "w", newline=""
        ) as stream:
            writer = csv.DictWriter(
                stream,
                fieldnames=[
                    "rank",
                    "design_id",
                    "min_lambda",
                    "minimum_hard_room_deg",
                    "score",
                ],
            )
            writer.writeheader()
            for r in rows:
                writer.writerow(
                    {
                        "rank": r["rank"],
                        "design_id": r["design_id"],
                        "min_lambda": r["min_lambda"],
                        "minimum_hard_room_deg": r[
                            "minimum_hard_room_deg"
                        ],
                        "score": r["score"],
                    }
                )

    # 06: Placement coverage
    placements = {}
    for design in proposals["designs"]:
        key = tuple(np.ravel(design["placement"]["X_BF"]))
        placements.setdefault(key, []).append(design["id"])
    ranked_ids = set(best_path_by_design)
    figure, axes = plt.subplots(
        1, 3, figsize=(15, 5), layout="constrained"
    )
    for axis, (first, second) in zip(
        axes, ((0, 1), (0, 2), (1, 2))
    ):
        for rectangle in proposals["placement_domain"]["rectangles"]:
            lower = np.array(
                [
                    rectangle["x_min_m"],
                    rectangle["y_min_m"],
                    rectangle["z_min_exclusive_m"],
                ]
            )
            upper = np.array(
                [
                    rectangle["x_max_m"],
                    rectangle["y_max_m"],
                    rectangle["z_max_m"],
                ]
            )
            axis.add_patch(
                MplRectangle(
                    (lower[first], lower[second]),
                    upper[first] - lower[first],
                    upper[second] - lower[second],
                    fill=False,
                    edgecolor="0.75",
                )
            )
        for label, color, stage in STAGE_COLORS:
            points = []
            for key, design_ids in placements.items():
                reached = 0
                for stage_index, stage_ids in enumerate(
                    (screen_passes, audited_designs, ranked_ids),
                    start=1,
                ):
                    if stage_ids.intersection(design_ids):
                        reached = stage_index
                if reached == stage:
                    points.append(
                        np.reshape(key, (4, 4))[:3, 3]
                    )
            if points:
                points = np.asarray(points)
                axis.scatter(
                    points[:, first],
                    points[:, second],
                    color=color,
                    label=label,
                    s=20,
                )
        axis.autoscale_view()
        axis.set_aspect("equal")
        axis.set(
            xlabel=f"Base {'xyz'[first]} [m]",
            ylabel=f"Base {'xyz'[second]} [m]",
        )
        axis.legend(fontsize=7)
    figure.suptitle(
        "Unique femur placements: furthest stage reached by any attachment"
    )
    save_figure(figure, output, "06_placement_coverage")

    # 07: Attachment yield
    attachment_ids = sorted(
        {
            design["attachment"]["attachment_id"]
            for design in proposals["designs"]
        }
    )
    arms = ["+X", "-X", "+Y", "-Y"]

    def yield_matrix(stage_ids):
        matrix = np.zeros((len(arms), len(attachment_ids)))
        for arm_index, arm in enumerate(arms):
            for mount_index, mount in enumerate(attachment_ids):
                generated = sum(
                    design["placement"]["arm"] == arm
                    and design["attachment"]["attachment_id"] == mount
                    for design in proposals["designs"]
                )
                retained = sum(
                    proposal_by_id[design_id]["placement"]["arm"] == arm
                    and proposal_by_id[design_id]["attachment"][
                        "attachment_id"
                    ]
                    == mount
                    for design_id in stage_ids
                )
                matrix[arm_index, mount_index] = (
                    retained / generated if generated else 0
                )
        return matrix

    figure, axes = plt.subplots(
        1, 2, figsize=(12, 5), layout="constrained"
    )
    for axis, stage_ids, title in zip(
        axes,
        (screen_passes, ranked_ids),
        ("Screen-passing designs", "Ranked designs"),
    ):
        image = axis.imshow(
            yield_matrix(stage_ids),
            vmin=0,
            vmax=1,
            cmap="Blues",
            aspect="auto",
        )
        axis.set_xticks(
            range(len(attachment_ids)),
            attachment_ids,
            rotation=60,
            ha="right",
        )
        axis.set_yticks(range(len(arms)), arms)
        axis.set_title(title)
    figure.colorbar(
        image, ax=axes, label="Fraction of generated designs"
    )
    save_figure(figure, output, "07_attachment_yield")

    # 08: Selected path profiles
    figure, axes = plt.subplots(
        3, 1, figsize=(12, 9), sharex=True, layout="constrained"
    )
    velocity_limits = robot.velocity_limits
    for index, result in enumerate(selected):
        ranked = result["ranked"]
        label = f"#{ranked['rank']} {ranked['design_id']}"
        color = f"C{index % 10}"
        for times, values in result["capability_curves"]:
            axes[0].plot(
                times,
                values,
                color=color,
                label=(
                    label
                    if times == result["capability_curves"][0][0]
                    else None
                ),
            )
        axes[1].plot(
            result["time"],
            result["room"].min(axis=1),
            color=color,
        )
        axes[2].stairs(
            np.max(
                np.abs(np.diff(result["joints"], axis=0))
                / np.diff(result["time"])[:, None]
                / velocity_limits,
                axis=1,
            ),
            result["time"],
            color=color,
            baseline=None,
        )
    for axis in axes:
        for phase in phases:
            if not phase["active_case_indices"]:
                axis.axvspan(
                    phase["start_time_s"],
                    phase["end_time_s"],
                    color="0.9",
                    zorder=-1,
                )
    reserve = data["manifest"]["evaluation"]["reserve_deg"]
    axes[1].axhline(reserve, color="0.4", linestyle=":")
    axes[1].axhline(
        reserve + data["ranking_manifest"]["min_extra_deg"],
        color="0.4",
        linestyle="--",
    )
    axes[2].axhline(1, color="0.4", linestyle="--")
    axes[0].legend(fontsize=8, ncol=2)
    axes[0].set_ylabel("Worst active multiplier")
    axes[1].set_ylabel("Hard-limit room [deg]")
    axes[2].set(
        ylabel="Max joint speed / limit",
        xlabel="Task time [s]",
    )
    save_figure(figure, output, "08_selected_path_profiles")

    # 09: Collision rejections
    rejections = []
    for result in collision:
        result_data = result["result"]
        if result_data["sampled_pass"]:
            continue
        first = result_data.get("first_violation") or {}
        worst = result_data.get("worst_sample") or {}
        rejections.append(
            {
                "design": result["design_id"],
                "path": Path(result["path"]).parent.name,
                "minimum_m": result_data["minimum_distance_m"],
                "worst_geometry": worst.get(
                    "minimum_distance_geometry", "unreported"
                ),
                "first_violating": ";".join(
                    first.get("violating_geometries", [])
                )
                or "unreported",
                "first_sample": json.dumps(first),
            }
        )
    if rejections:
        with (output / "collision_rejections.csv").open(
            "w", newline=""
        ) as stream:
            writer = csv.DictWriter(
                stream, fieldnames=list(rejections[0])
            )
            writer.writeheader()
            writer.writerows(rejections)
        figure, axis = plt.subplots(figsize=(10, 8))
        sorted_rejections = sorted(
            rejections, key=lambda r: r["minimum_m"]
        )
        axis.barh(
            [
                f"{r['design']}/{r['path']}"
                for r in sorted_rejections
            ],
            [1000 * r["minimum_m"] for r in sorted_rejections],
            color="#aa5548",
        )
        axis.invert_yaxis()
        axis.set(
            xlabel="Minimum reported signed distance [mm]",
            title=(
                "Rejected paths: worst distance, not necessarily "
                "first policy violation"
            ),
        )
        save_figure(figure, output, "09_collision_rejections")

    # 10-12: Per-design review
    trajectory_reviews = []
    for index, result in enumerate(selected):
        ranked = result["ranked"]
        time = result["time"]
        joints = result["joints"]
        attachment = result["attachment"]
        placement = result["placement"]

        actual_ee = np.array(
            [matrix(robot.fk_ee(q)) for q in joints]
        )
        requested_tibia = np.array(
            [
                placement @ matrix(task.pose_at(float(sample_time)))
                for sample_time in time
            ]
        )
        actual_tibia = actual_ee @ attachment
        requested_ee = requested_tibia @ np.linalg.inv(attachment)

        ee_position_error = 1000 * np.linalg.norm(
            actual_ee[:, :3, 3] - requested_ee[:, :3, 3],
            axis=1,
        )
        ee_orientation_error = np.rad2deg(
            Rotation.from_matrix(
                np.swapaxes(requested_ee[:, :3, :3], 1, 2)
                @ actual_ee[:, :3, :3]
            ).magnitude()
        )
        tibia_position_error = 1000 * np.linalg.norm(
            actual_tibia[:, :3, 3] - requested_tibia[:, :3, 3],
            axis=1,
        )
        tibia_orientation_error = np.rad2deg(
            Rotation.from_matrix(
                np.swapaxes(requested_tibia[:, :3, :3], 1, 2)
                @ actual_tibia[:, :3, :3]
            ).magnitude()
        )

        fixed_points = np.vstack(
            [
                np.zeros((1, 3)),
                placement[:3, 3][None],
                requested_tibia[:, :3, 3],
                actual_tibia[:, :3, 3],
                actual_ee[:, :3, 3],
                requested_ee[:, :3, 3],
            ]
            + [
                mesh.reshape(-1, 3)
                for sample_index in (0, len(time) // 2, len(time) - 1)
                for mesh in robot_geometry(joints[sample_index])
            ]
        )

        label = (
            f"rank_{int(ranked['rank']):02d}_"
            f"{ranked['design_id']}"
        )

        figure = plt.figure(figsize=(16, 4.5 * 4))
        for row, (sample_time, close) in enumerate(
            [
                (time[0], False),
                (time[len(time) // 2], False),
                (time[-1], False),
                (time[np.argmax(ee_position_error)], True),
            ]
        ):
            configuration = np.array(
                [
                    np.interp(sample_time, time, joints[:, joint])
                    for joint in range(7)
                ]
            )
            actual_ee_pose = matrix(robot.fk_ee(configuration))
            actual_tibia_pose = actual_ee_pose @ attachment
            requested_tibia_pose = placement @ matrix(
                task.pose_at(float(sample_time))
            )
            for column, camera in enumerate(
                ((24, -55), (90, -90), (0, -90))
            ):
                axis = figure.add_subplot(
                    4, 3, 3 * row + column + 1, projection="3d"
                )
                render_scene(
                    axis,
                    configuration,
                    requested_tibia_pose,
                    actual_tibia_pose,
                    actual_ee_pose,
                    (
                        f"{label}\n"
                        f"{'Interface' if close else 'Full robot'} | "
                        f"t={sample_time:.2f}s | "
                        f"EE error "
                        f"{np.interp(sample_time, time, ee_position_error):.3f}"
                        "mm / "
                        f"{np.interp(sample_time, time, ee_orientation_error):.3f}"
                        "deg"
                    ),
                    close=close,
                    camera=camera,
                    show_task=not close,
                    fixed_limits=(
                        None if close else fixed_points
                    ),
                    attachment=attachment,
                    placement=placement,
                    requested_ee_path=requested_ee,
                    actual_ee_path=actual_ee,
                    requested_tibia_path=requested_tibia,
                    actual_tibia_path=actual_tibia,
                    robot=robot,
                    checker=checker,
                    meshes=meshes,
                    cylinder=cylinder,
                )
        figure.suptitle(
            f"{label}\n"
            "Silver: URDF collision meshes; orange: link 7; "
            "blue: attached tibia; magenta dashed: requested tibia\n"
            "RGB axes = x/y/z. Geometry review, not a safety certificate.",
            fontsize=12,
        )
        figure.tight_layout(rect=(0, 0, 1, 0.94))
        save_figure(figure, output, f"10_{label}_scenes")

        figure, axes = plt.subplots(
            3, 1, figsize=(12, 9), sharex=True
        )
        for joint in range(joints.shape[1]):
            axes[0].plot(
                time,
                np.rad2deg(joints[:, joint]),
                label=f"J{joint + 1}",
            )
        axes[0].set_ylabel("Joint angle [deg]")
        axes[0].legend(ncol=7)
        axes[1].plot(time, ee_position_error, label="EE")
        axes[1].plot(
            time, tibia_position_error, label="Tibia origin"
        )
        axes[1].set_ylabel("Position error [mm]")
        axes[1].legend()
        axes[2].plot(time, ee_orientation_error, label="EE")
        axes[2].plot(
            time, tibia_orientation_error, label="Tibia"
        )
        axes[2].set_ylabel("Orientation error [deg]")
        axes[2].set_xlabel("Task time [s]")
        axes[2].legend()
        for axis in axes:
            axis.grid(alpha=0.25)
        figure.suptitle(
            f"{label} - saved-node FK versus independently requested task"
        )
        figure.tight_layout()
        save_figure(figure, output, f"11_{label}_errors")

        if args.gif:
            animation_times = np.linspace(
                time[0], time[-1], args.frames
            )
            animation_joints = np.column_stack(
                [
                    np.interp(
                        animation_times,
                        time,
                        joints[:, joint],
                    )
                    for joint in range(7)
                ]
            )
            figure = plt.figure(figsize=(13, 10))
            views = [
                (False, (24, -55), "Whole robot - fixed base/axes"),
                (False, (15, 45), "Whole robot - fixed base/axes"),
                (True, (90, -90), "Interface - top"),
                (True, (0, -90), "Interface - side"),
            ]
            axes = [
                figure.add_subplot(
                    2, 2, index, projection="3d"
                )
                for index in range(1, 5)
            ]

            def update(frame):
                configuration = animation_joints[frame]
                actual_ee_pose = matrix(robot.fk_ee(configuration))
                actual_tibia_pose = actual_ee_pose @ attachment
                requested_tibia_pose = placement @ matrix(
                    task.pose_at(float(animation_times[frame]))
                )
                for axis, (close, camera, view_label) in zip(
                    axes, views
                ):
                    render_scene(
                        axis,
                        configuration,
                        requested_tibia_pose,
                        actual_tibia_pose,
                        actual_ee_pose,
                        view_label,
                        close=close,
                        camera=camera,
                        show_task=not close,
                        fixed_limits=(
                            None if close else fixed_points
                        ),
                        attachment=attachment,
                        placement=placement,
                        requested_ee_path=requested_ee,
                        actual_ee_path=actual_ee,
                        requested_tibia_path=requested_tibia,
                        actual_tibia_path=actual_tibia,
                        robot=robot,
                        checker=checker,
                        meshes=meshes,
                        cylinder=cylinder,
                    )
                figure.suptitle(
                    f"{label} | t={animation_times[frame]:.2f}s | "
                    f"{(time[-1] - time[0]) / ((args.frames - 1) / args.fps):.1f}"
                    "x playback\n"
                    "Blue: attached tibia; magenta: requested; "
                    "RGB: x/y/z; joint-linear interpolation",
                    fontsize=10,
                )
                return []

            animation = FuncAnimation(
                figure,
                update,
                frames=args.frames,
                interval=1000 / args.fps,
                blit=False,
            )
            animation.save(
                output / f"12_{label}_motion.gif",
                writer=PillowWriter(fps=args.fps),
                dpi=85,
            )
            plt.close(figure)

        capability_times = np.concatenate(
            [times for times, _ in result["capability_curves"]]
        )
        capability_values = np.concatenate(
            [values for _, values in result["capability_curves"]]
        )
        minimum_index = int(np.argmin(capability_values))
        maximum_index = int(np.argmax(capability_values))

        trajectory_reviews.append(
            {
                "ranked": ranked,
                "time": time,
                "joints": joints,
                "room": result["room"],
                "attachment": attachment,
                "placement": placement,
                "actual_ee": actual_ee,
                "requested_tibia": requested_tibia,
                "actual_tibia": actual_tibia,
                "requested_ee": requested_ee,
                "ee_position_error": ee_position_error,
                "ee_orientation_error": ee_orientation_error,
                "capability_times": capability_times,
                "capability_values": capability_values,
                "minimum_index": minimum_index,
                "maximum_index": maximum_index,
                "fixed_points": fixed_points,
            }
        )

    # 13: Capability extrema
    def capability_extrema_figure(review_pair, title, stem):
        figure = plt.figure(figsize=(18, 12))
        for column, review in enumerate(review_pair):
            ranked = review["ranked"]
            time = review["time"]
            joints = review["joints"]
            for row, kind in enumerate(("minimum", "maximum")):
                index = (
                    review["minimum_index"]
                    if kind == "minimum"
                    else review["maximum_index"]
                )
                sample_time = review["capability_times"][index]
                value = review["capability_values"][index]
                configuration = np.array(
                    [
                        np.interp(sample_time, time, joints[:, joint])
                        for joint in range(7)
                    ]
                )
                actual_ee = matrix(robot.fk_ee(configuration))
                actual_tibia = actual_ee @ review["attachment"]
                requested_tibia = review["placement"] @ matrix(
                    task.pose_at(float(sample_time))
                )
                axis = figure.add_subplot(
                    2, 2, 2 * row + column + 1, projection="3d"
                )
                render_scene(
                    axis,
                    configuration,
                    requested_tibia,
                    actual_tibia,
                    actual_ee,
                    (
                        f"#{ranked['rank']} {ranked['design_id']}\n"
                        f"{kind.capitalize()} capability: {value:.3f}\n"
                        f"t={sample_time:.2f}s\n"
                        "Modeled zero-bias multiplier, not hardware limit"
                    ),
                    close=False,
                    camera=(24, -55),
                    show_task=True,
                    fixed_limits=review["fixed_points"],
                    attachment=review["attachment"],
                    placement=review["placement"],
                    requested_ee_path=review["requested_ee"],
                    actual_ee_path=review["actual_ee"],
                    requested_tibia_path=review["requested_tibia"],
                    actual_tibia_path=review["actual_tibia"],
                    robot=robot,
                    checker=checker,
                    meshes=meshes,
                    cylinder=cylinder,
                )
        figure.suptitle(title)
        figure.tight_layout(rect=(0, 0, 1, 0.94))
        save_figure(figure, output, stem)

    capability_extrema_figure(
        trajectory_reviews[:2],
        (
            "Best versus worst capability posture: rank 1 and rank 2\n"
            "Each design is evaluated at its own capability extrema"
        ),
        "13_capability_extrema",
    )
    capability_extrema_figure(
        [trajectory_reviews[0], trajectory_reviews[-1]],
        (
            "Best versus worst capability posture: rank 1 versus "
            f"rank {trajectory_reviews[-1]['ranked']['rank']}\n"
            "Each design is evaluated at its own capability extrema"
        ),
        "13b_best_vs_last_capability_extrema",
    )

    # 14: Same-time comparison
    if len(trajectory_reviews) >= 2:
        first = trajectory_reviews[0]
        second = trajectory_reviews[1]
        progress_fractions = (0.25, 0.5, 0.75)
        figure = plt.figure(figsize=(16, 12))
        for row, fraction in enumerate(progress_fractions):
            for column, review in enumerate(
                (first, second)
            ):
                ranked = review["ranked"]
                time = review["time"]
                joints = review["joints"]
                sample_time = float(
                    time[0]
                    + fraction * (time[-1] - time[0])
                )
                configuration = np.array(
                    [
                        np.interp(
                            sample_time, time, joints[:, joint]
                        )
                        for joint in range(7)
                    ]
                )
                actual_ee = matrix(robot.fk_ee(configuration))
                actual_tibia = (
                    actual_ee @ review["attachment"]
                )
                requested_tibia = review["placement"] @ matrix(
                    task.pose_at(sample_time)
                )
                axis = figure.add_subplot(
                    3, 2, 2 * row + column + 1, projection="3d"
                )
                render_scene(
                    axis,
                    configuration,
                    requested_tibia,
                    actual_tibia,
                    actual_ee,
                    (
                        f"#{ranked['rank']} "
                        f"{ranked['design_id']}\n"
                        f"Progress {fraction:.0%} | "
                        f"t={sample_time:.2f}s"
                    ),
                    close=False,
                    camera=(24, -55),
                    show_task=True,
                    fixed_limits=review["fixed_points"],
                    attachment=review["attachment"],
                    placement=review["placement"],
                    requested_ee_path=review["requested_ee"],
                    actual_ee_path=review["actual_ee"],
                    requested_tibia_path=review[
                        "requested_tibia"
                    ],
                    actual_tibia_path=review["actual_tibia"],
                    robot=robot,
                    checker=checker,
                    meshes=meshes,
                    cylinder=cylinder,
                )
        figure.suptitle(
            "Same task progress: rank 1 versus rank 2\n"
            "Compared at identical normalized task progress, "
            "not at each design's own capability minimum."
        )
        figure.tight_layout(rect=(0, 0, 1, 0.94))
        save_figure(
            figure, output, "14_same_time_comparison"
        )

    # 15: Ranking sensitivity
    sensitivity_ref = float(
        data["ranking_manifest"]["weights"]
        .get("lambda_ref", {})
        .get(task.meta["task_id"], 1.0)
    )
    require(
        np.isfinite(sensitivity_ref) and sensitivity_ref > 0.0,
        "Sensitivity normalization must be finite and positive",
    )
    sensitivity = {}
    for policy, weights in SENSITIVITY_POLICIES:
        scores = {}
        for result in eligible_paths:
            if policy == "campaign":
                score = float(result["score"])
            else:
                score = (
                    weights[0] * float(result["min_lambda"]) / sensitivity_ref
                    + weights[1]
                    * float(result["time_mean_active_lambda"])
                    / sensitivity_ref
                    + weights[2] * float(result["joint_utility"])
                )
            design_id = result["design_id"]
            if (
                design_id not in scores
                or (score, result["path"]) > scores[design_id]
            ):
                scores[design_id] = (score, result["path"])
        sensitivity[policy] = sorted(
            scores.items(),
            key=lambda item: (-item[1][0], item[0]),
        )
    figure, axes = plt.subplots(
        1,
        len(SENSITIVITY_POLICIES),
        figsize=(4.5 * len(SENSITIVITY_POLICIES), 8),
        sharey=False,
        layout="constrained",
    )
    for axis, (policy, ranking_result) in zip(
        axes, sensitivity.items()
    ):
        top = ranking_result[:15]
        axis.barh(
            [design_id for design_id, _ in top],
            [score for _, (score, _) in top],
            color="#39768c",
        )
        axis.invert_yaxis()
        axis.set_title(policy.replace("_", " "))
    figure.suptitle(
        "Ranking sensitivity: best path reselected within each design\n"
        "Original campaign ranking remains unchanged"
    )
    save_figure(figure, output, "15_ranking_sensitivity")

    # 16: Limiting joints
    limiting_joints = {}
    for review in trajectory_reviews:
        path_directory = Path(review["ranked"]["path"])
        capability_cases = read_csv(
            path_directory / "capability_cases.csv"
        )
        for case in capability_cases:
            limiting_joints[case["limiting_joint"]] = (
                limiting_joints.get(case["limiting_joint"], 0) + 1
            )
    if limiting_joints:
        figure, axis = plt.subplots(figsize=(10, 5))
        labels, values = zip(
            *sorted(
                limiting_joints.items(),
                key=lambda item: -item[1],
            )
        )
        axis.bar(labels, values, color="#aa5548")
        axis.set(
            ylabel="Capability-limiting cases",
            xlabel="Limiting joint",
            title="Limiting joints across selected designs",
        )
        save_figure(figure, output, "16_limiting_joints")

    # 17: Per-joint room profiles
    figure, axes = plt.subplots(
        7, 1, figsize=(12, 16), sharex=True, layout="constrained"
    )
    for index, review in enumerate(trajectory_reviews):
        ranked = review["ranked"]
        color = f"C{index % 10}"
        for joint in range(7):
            axes[joint].plot(
                review["time"],
                review["room"][:, joint],
                color=color,
                label=(
                    f"#{ranked['rank']} {ranked['design_id']}"
                    if joint == 0
                    else None
                ),
            )
    for axis in axes:
        axis.grid(alpha=0.25)
    for joint, axis in enumerate(axes):
        axis.set_ylabel(f"J{joint + 1} room [deg]")
    axes[0].legend(fontsize=8, ncol=2)
    axes[-1].set_xlabel("Task time [s]")
    figure.suptitle(
        "Per-joint hard-limit room for selected designs\n"
        "Positive room is distance to the nearer joint limit"
    )
    save_figure(figure, output, "17_per_joint_room")

    # 18: EE error and velocity profiles
    figure, axes = plt.subplots(
        3, 1, figsize=(12, 9), sharex=True, layout="constrained"
    )
    for index, review in enumerate(trajectory_reviews):
        ranked = review["ranked"]
        color = f"C{index % 10}"
        label = f"#{ranked['rank']} {ranked['design_id']}"
        axes[0].plot(
            review["time"],
            review["ee_position_error"],
            color=color,
            label=label,
        )
        axes[1].plot(
            review["time"],
            review["ee_orientation_error"],
            color=color,
            label=label,
        )
        axes[2].stairs(
            np.max(
                np.abs(np.diff(review["joints"], axis=0))
                / np.diff(review["time"])[:, None]
                / velocity_limits,
                axis=1,
            ),
            review["time"],
            color=color,
            baseline=None,
            label=label,
        )
    axes[2].axhline(1, color="0.4", linestyle="--")
    axes[0].set_ylabel("EE position error [mm]")
    axes[1].set_ylabel("EE orientation error [deg]")
    axes[2].set(
        ylabel="Max joint speed / limit",
        xlabel="Task time [s]",
    )
    axes[0].legend(fontsize=8, ncol=2)
    save_figure(figure, output, "18_ee_error_velocity")

    # 19: Controller manifest
    controller_manifest = []
    for review in trajectory_reviews:
        ranked = review["ranked"]
        design = proposal_by_id[ranked["design_id"]]
        path_directory = Path(ranked["path"])
        controller_manifest.append(
            {
                "rank": int(ranked["rank"]),
                "design_id": ranked["design_id"],
                "arm": design["placement"]["arm"],
                "attachment_id": design["attachment"][
                    "attachment_id"
                ],
                "selected_path": str(path_directory),
                "selected_path_sha256": ranked["path_sha256"],
                "audit_report": data["evaluation_by_id"][
                    ranked["design_id"]
                ]["independent_audit"],
                "collision_status": "accepted",
                "minimum_capability": float(ranked["min_lambda"]),
                "active_time_mean_capability": float(
                    ranked["time_mean_active_lambda"]
                ),
                "minimum_hard_limit_room_deg": float(
                    ranked["minimum_hard_room_deg"]
                ),
                "extra_room_beyond_reserve_deg": float(
                    ranked["extra_room_deg"]
                ),
                "weighted_score": float(ranked["score"]),
                "controller_ready_ee_reference": str(
                    path_directory
                    / "whole_trajectory_path.npz"
                ),
            }
        )
    (output / "controller_test_manifest.json").write_text(
        json.dumps(controller_manifest, indent=2) + "\n"
    )
    with (output / "controller_test_manifest.csv").open(
        "w", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(controller_manifest[0])
        )
        writer.writeheader()
        writer.writerows(controller_manifest)

    # Summary and README
    (output / "summary.json").write_text(
        json.dumps(
            {
                "campaign": data["summary"],
                "eligible_paths": len(eligible_paths),
                "accepted_designs": len(
                    {r["design_id"] for r in path_scores}
                ),
                "selected": design_ranking[: args.top],
                "gif_generated": args.gif,
                "unreported_first_violations": sum(
                    r["first_violating"] == "unreported"
                    for r in rejections
                ),
            },
            indent=2,
        )
        + "\n"
    )
    write_readme(
        output / "README.md",
        {
            "campaign": str(campaign),
            "task_envelope": data["manifest"]["task_envelope"],
            "top": args.top,
            "gif": args.gif,
        },
    )

    print(
        json.dumps(
            {
                "status": "post_campaign_visual_review_PASS",
                "output_dir": str(output),
                "campaign": str(campaign),
                "top": args.top,
                "gif": args.gif,
                "eligible_paths": len(eligible_paths),
                "ranked_designs": len(design_ranking),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())