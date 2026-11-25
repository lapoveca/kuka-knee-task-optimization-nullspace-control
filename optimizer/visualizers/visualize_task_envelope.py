#!/usr/bin/env python3
"""Task-envelope visualizer.

Shows the required knee motion, loading cases, and attachment-dependent
distal-force requirements.

This tool runs before any optimizer. It does not run optimization,
inverse kinematics, collision checks, or controller code.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

HERE = Path(__file__).resolve().parent
OPTIMIZER_DIR = HERE.parent
if str(OPTIMIZER_DIR) not in sys.path:
    sys.path.insert(0, str(OPTIMIZER_DIR))

from attachment import make_attachment_catalog
from task_envelope import TaskEnvelope
from transforms import validate_transform

TIBIA_LENGTH_M = 0.31
TIBIA_RADIUS_M = 0.03
WRENCH_LABELS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
COMPONENT_COLORS = ("tab:blue", "tab:orange", "tab:green")


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def matrix(value, name: str) -> np.ndarray:
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise ValueError(f"{name} must be a finite 4x4 transform")
    validate_transform(value)
    return value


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


def set_proportional_limits(ax, points, pad: float = 0.12) -> None:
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


def save_figure(fig, path: Path) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)


def phase_patches(task: TaskEnvelope) -> list:
    handles = [
        Patch(
            facecolor="tab:green",
            alpha=0.25,
            label="Loaded station",
        ),
        Patch(
            facecolor="tab:gray",
            alpha=0.25,
            label="Unloaded transfer",
        ),
    ]
    return handles


def write_readme(path: Path, context: dict) -> None:
    lines = [
        "# Task-envelope visual review",
        "",
        "This directory contains required task references and nominal",
        "loading cases. It runs **before any optimizer**.",
        "",
        "It does **not** contain measured robot forces, measured tracking",
        "error, or clinical loads.",
        "",
        "## Inputs",
        "",
        f"- Task envelope: `{context['task_envelope']}`",
        f"- Attachment: `{context['attachment']}`",
        "",
        "## Figures",
        "",
        "- `task_timeline.png`: knee coordinates, required forces, and",
        "  required moments over time. Loaded stations and transfers are",
        "  shaded.",
        "- `tibia_trajectory_3d.png`: required tibia trajectory in the",
        "  femur-reference frame, with representative tibia frames.",
        "",
        "## Important limitations",
        "",
        "- Knee coordinates and wrenches are required task references.",
        "- They are not measured robot forces or clinical loads.",
        "- The two signed cases are alternatives, not simultaneous loads.",
        "- No feasibility, safety, or controller-performance claim is made.",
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
        "--attachment",
        type=str,
        default="peripheral_05",
        help="Attachment identifier from the catalog",
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=True)

    task = TaskEnvelope(args.task_envelope)
    catalog = {
        item["attachment_id"]: item
        for item in make_attachment_catalog()
    }
    if args.attachment not in catalog:
        raise ValueError(
            f"Unknown attachment {args.attachment!r}; "
            f"available: {sorted(catalog)}"
        )

    attachment = catalog[args.attachment]
    A = attachment["A"]
    X_TE = attachment["X_TE"]

    time = task.time_s
    X_FT = np.asarray(
        [task.pose_at(value) for value in time], dtype=float
    )
    tibia_positions = X_FT[:, :3, 3]

    wrenches = {
        case: task.wrench_about_tibia_origin_for_case(case, A)
        for case in (0, 1)
    }
    active = task.active

    positive_wrench = wrenches[1]
    required_force_magnitude = float(np.linalg.norm(positive_wrench[:3]))
    # Retain the old Mz scalar for generated-JSON compatibility.
    required_moment = float(positive_wrench[5])
    positive_moment_vector = positive_wrench[3:].copy()
    positive_moment_magnitude = float(np.linalg.norm(positive_moment_vector))

    angle_names = task.meta.get("angle_names")
    angles = task.angles_rad
    if angles is not None:
        if angle_names is None:
            if angles.shape[1] == 3:
                angle_names = [
                    "flexion",
                    "varus_valgus",
                    "internal_external_rotation",
                ]
                angle_names_source = "default_order"
            else:
                angle_names = [
                    f"angle_{index}"
                    for index in range(angles.shape[1])
                ]
                angle_names_source = "fallback"
        else:
            angle_names = list(angle_names)
            angle_names_source = "task_envelope"
        if len(angle_names) != angles.shape[1]:
            raise ValueError(
                "angle_names length does not match angles_rad columns"
            )
    else:
        angle_names = []
        angle_names_source = "unavailable"

    # ------------------------------------------------------------------
    # Task timeline
    # ------------------------------------------------------------------
    row_count = 3
    fig, axes = plt.subplots(
        row_count,
        1,
        figsize=(13, 3.6 * row_count),
        sharex=True,
    )
    axes = np.atleast_1d(axes)

    for phase in task.phases:
        color = (
            "tab:green" if phase["kind"] == "station" else "tab:gray"
        )
        for ax in axes:
            ax.axvspan(
                phase["start_time_s"],
                phase["end_time_s"],
                color=color,
                alpha=0.15,
                linewidth=0,
            )

    if angles is not None:
        angle_handles = [
            Line2D(
                [0],
                [0],
                color=color,
                linewidth=1.8,
                label=name,
            )
            for name, color in zip(
                angle_names,
                ("tab:blue", "tab:orange", "tab:green"),
            )
        ]
        for index in range(angles.shape[1]):
            axes[0].plot(
                time,
                np.degrees(angles[:, index]),
                color=("tab:blue", "tab:orange", "tab:green")[index],
                linewidth=1.6,
            )
        axes[0].set_ylabel("Knee angle [deg]")
        axes[0].legend(
            handles=angle_handles + phase_patches(task),
            fontsize=8,
            ncol=5,
            loc="upper center",
            bbox_to_anchor=(0.5, 1.22),
            frameon=False,
        )
        axes[0].set_title("Required knee coordinates")
    else:
        for index, label in enumerate(("X", "Y", "Z")):
            axes[0].plot(
                time,
                tibia_positions[:, index],
                linewidth=1.6,
                label=f"tibia {label}",
            )
        axes[0].set_ylabel("Tibia origin [m]")
        axes[0].legend(
            handles=[
                *[
                    Line2D(
                        [0],
                        [0],
                        color=color,
                        linewidth=1.8,
                        label=f"tibia {label}",
                    )
                    for label, color in zip(
                        ("X", "Y", "Z"),
                        ("tab:blue", "tab:orange", "tab:green"),
                    )
                ],
                *phase_patches(task),
            ],
            fontsize=8,
            ncol=5,
            loc="upper center",
            bbox_to_anchor=(0.5, 1.22),
            frameon=False,
        )
        axes[0].set_title(
            "Required tibia position\n"
            "angles_rad is not available in this task envelope."
        )

    for case in (0, 1):
        signal = np.where(active[:, case], 1.0, 0.0)
        style = "-" if case == 0 else "--"
        case_label = "negative" if case == 0 else "positive"
        for index in range(3):
            axes[1].plot(
                time,
                wrenches[case][index] * signal,
                linestyle=style,
                color=COMPONENT_COLORS[index],
                linewidth=1.4,
                label=(
                    f"{WRENCH_LABELS[index]} ({case_label})"
                    if index == 0
                    else None
                ),
            )
            axes[2].plot(
                time,
                wrenches[case][3 + index] * signal,
                linestyle=style,
                color=COMPONENT_COLORS[index],
                linewidth=1.4,
                label=(
                    f"{WRENCH_LABELS[3 + index]} ({case_label})"
                    if index == 0
                    else None
                ),
            )

    axes[1].set_ylabel("Required force [N]")
    axes[2].set_ylabel("Required moment [Nm]")
    axes[2].set_xlabel("Time [s]")

    force_handles = [
        Line2D(
            [0],
            [0],
            color=color,
            linewidth=1.6,
            label=WRENCH_LABELS[index],
        )
        for index, color in enumerate(COMPONENT_COLORS)
    ]
    force_handles.append(
        Line2D(
            [0],
            [0],
            color="black",
            linewidth=1.6,
            label="negative case",
        )
    )
    force_handles.append(
        Line2D(
            [0],
            [0],
            color="black",
            linewidth=1.6,
            linestyle="--",
            label="positive case",
        )
    )
    axes[1].legend(
        handles=force_handles,
        fontsize=7,
        ncol=3,
        loc="upper left",
        frameon=True,
        framealpha=0.9,
    )
    moment_handles = [
        Line2D(
            [0],
            [0],
            color=color,
            linewidth=1.6,
            label=WRENCH_LABELS[index + 3],
        )
        for index, color in enumerate(COMPONENT_COLORS)
    ]
    axes[2].legend(
        handles=moment_handles + force_handles[3:],
        fontsize=7,
        ncol=3,
        loc="upper left",
        frameon=True,
        framealpha=0.9,
    )
    save_figure(fig, args.output_dir / "task_timeline.png")

    # ------------------------------------------------------------------
    # Tibia trajectory
    # ------------------------------------------------------------------
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")

    scatter = ax.scatter(
        tibia_positions[:, 0],
        tibia_positions[:, 1],
        tibia_positions[:, 2],
        c=time,
        cmap="viridis",
        s=12,
        depthshade=False,
    )
    ax.plot(
        tibia_positions[:, 0],
        tibia_positions[:, 1],
        tibia_positions[:, 2],
        color="black",
        linewidth=1.2,
        alpha=0.6,
    )

    for snapshot_time in (
        float(time[0]),
        float(0.5 * (time[0] + time[-1])),
        float(time[-1]),
    ):
        transform = task.pose_at(snapshot_time)
        draw_frame(ax, transform, 0.05, label=f"t={snapshot_time:.2f} s")

    colorbar = fig.colorbar(scatter, ax=ax, shrink=0.7, pad=0.08)
    colorbar.set_label("Time [s]")

    moment_text = np.array2string(
        positive_moment_vector,
        precision=2,
        suppress_small=True,
    )
    annotation = (
        f"Positive alternative case ({args.attachment}):\n"
        f"T axes; moment about T origin\n"
        f"[Mx, My, Mz] = {moment_text} Nm\n"
        f"|M| = {positive_moment_magnitude:.2f} Nm; "
        f"|F| = {required_force_magnitude:.2f} N"
    )
    ax.text2D(
        0.02,
        0.95,
        annotation,
        transform=ax.transAxes,
        fontsize=8,
        verticalalignment="top",
        bbox=dict(
            boxstyle="round",
            facecolor="white",
            alpha=0.85,
            edgecolor="gray",
        ),
    )

    extent_points = [tibia_positions]
    for snapshot_time in (
        float(time[0]),
        float(0.5 * (time[0] + time[-1])),
        float(time[-1]),
    ):
        snapshot = task.pose_at(snapshot_time)
        origin = snapshot[:3, 3]
        tips = origin + 0.05 * snapshot[:3, :3].T
        extent_points.append(np.vstack((origin, tips)))
    set_proportional_limits(ax, np.vstack(extent_points), pad=0.15)
    ax.set_xlabel("Femur X [m]")
    ax.set_ylabel("Femur Y [m]")
    ax.set_zlabel("Femur Z [m]")
    ax.set_title(
        "Required tibia trajectory in femur frame\n"
        "Pre-optimizer task reference; no EE, robot, or optimizer result "
        "is shown."
    )
    save_figure(fig, args.output_dir / "tibia_trajectory_3d.png")



    # ------------------------------------------------------------------
    # Checks and README
    # ------------------------------------------------------------------
    checks = {
        "status": "task_envelope_visual_review_PASS",
        "runs_before_optimizer": True,
        "task_envelope": str(args.task_envelope.resolve()),
        "task_envelope_sha256": sha256(args.task_envelope / "task.json"),
        "attachment": args.attachment,
        "attachment_catalog_size": len(catalog),
        "task_summary": {
            "samples": int(len(time)),
            "duration_s": float(time[-1] - time[0]),
            "phases": len(task.phases),
            "groups": list(task.groups),
            "wrench_cases": int(task.wrenches.shape[0]),
        },
        "angle_names_source": angle_names_source,
        "angle_names": angle_names,
        "selected_attachment_wrench_about_tibia_origin": {
            "negative_case": wrenches[0].tolist(),
            "positive_case": wrenches[1].tolist(),
        },
        "selected_attachment_requirements": {
            "distal_force_magnitude_N": required_force_magnitude,
            "tibia_origin_moment_Nm": required_moment,
            "legacy_tibia_origin_moment_component": "Mz",
            "tibia_origin_moment_vector_Nm": positive_moment_vector.tolist(),
            "tibia_origin_moment_magnitude_Nm": positive_moment_magnitude,
        },
        "figures": [
            "task_timeline.png",
            "tibia_trajectory_3d.png",
        ],
        "scope": (
            "Required task references and nominal loading cases only. "
            "No measured robot force, tracking error, feasibility, safety, "
            "or controller-performance claim."
        ),
    }
    (args.output_dir / "checks.json").write_text(
        json.dumps(checks, indent=2, allow_nan=False) + "\n"
    )
    write_readme(
        args.output_dir / "README.md",
        {
            "task_envelope": str(args.task_envelope),
            "attachment": args.attachment,
            "angle_names_source": angle_names_source,
        },
    )

    print(
        json.dumps(
            {
                "status": checks["status"],
                "runs_before_optimizer": True,
                "output_dir": str(args.output_dir),
                "task_envelope": str(args.task_envelope),
                "attachment": args.attachment,
                "samples": len(time),
                "phases": len(task.phases),
                "angle_names_source": angle_names_source,
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())