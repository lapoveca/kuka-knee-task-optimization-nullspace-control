#!/usr/bin/env python3
"""Finalize stationary-flexion knee motion into a frame-explicit task envelope.

Verify chosen pure-moment axis along EVERY saved anatomical posture using
OpenSim finite differences. No robot IK, placement search, or force commands.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def active_cases(time_s, phases):
    active = np.zeros((len(time_s), 2), bool)

    for sample_index, time in enumerate(time_s):
        covered = False

        for phase in phases:
            if (
                phase["start_time_s"] - 1e-9
                <= time
                <= phase["end_time_s"] + 1e-9
            ):
                covered = True

                if phase["kind"] == "assessment_envelope":
                    sign = int(phase["coordinate_sign"])

                    if sign not in (-1, 1):
                        raise ValueError("Invalid case sign")

                    case_index = 0 if sign == -1 else 1
                    active[sample_index, case_index] = True

        if not covered:
            raise ValueError("Phase coverage missing")

    return active


def selftest():
    phases = [
        dict(
            start_time_s=0,
            end_time_s=1,
            kind="assessment_envelope",
            coordinate_sign=1,
        ),
        dict(
            start_time_s=1,
            end_time_s=2,
            kind="assessment_envelope",
            coordinate_sign=-1,
        ),
        dict(
            start_time_s=2,
            end_time_s=3,
            kind="flexion_transfer",
            coordinate_sign=0,
        ),
    ]

    observed = active_cases(
        np.array([0, 0.5, 1, 1.5, 2, 2.5, 3]),
        phases,
    )
    expected = np.array(
        [
            [0, 1],
            [0, 1],
            [1, 1],
            [1, 0],
            [1, 0],
            [0, 0],
            [0, 0],
        ],
        bool,
    )

    np.testing.assert_array_equal(observed, expected)

    try:
        active_cases(np.array([4.0]), phases)
    except ValueError:
        pass
    else:
        raise AssertionError("Uncovered time accepted")

    print(
        "Boundary activation/alternative-case self-tests: PASS"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion-dir")
    parser.add_argument("--model")
    parser.add_argument(
        "--moment-axis",
        choices=["x", "y", "z"],
    )
    parser.add_argument("--output-dir")
    parser.add_argument("--legacy-vv-dir")
    parser.add_argument(
        "--self-test",
        action="store_true",
    )

    arguments = parser.parse_args()

    if arguments.self_test:
        selftest()
        return

    if not all(
        [
            arguments.motion_dir,
            arguments.model,
            arguments.moment_axis,
            arguments.output_dir,
        ]
    ):
        parser.error(
            "Require motion-dir,model,moment-axis,output-dir"
        )

    motion_directory = Path(arguments.motion_dir)
    output_directory = Path(arguments.output_dir)

    if output_directory.exists():
        raise FileExistsError(
            "Choose a NEW output directory"
        )

    spec = json.loads(
        (
            motion_directory / "motion_spec_resolved.json"
        ).read_text()
    )
    phases = json.loads(
        (motion_directory / "phases.json").read_text()
    )["phases"]
    motion_report = json.loads(
        (motion_directory / "report.json").read_text()
    )

    if motion_report["status"] != "motion_compilation_PASS":
        raise ValueError(
            "Motion compilation did not pass"
        )

    with np.load(
        motion_directory / "motion_arrays.npz",
        allow_pickle=False,
    ) as motion_arrays:
        arrays = {
            key: np.array(value)
            for key, value in motion_arrays.items()
        }

    time_s = np.asarray(arrays["time_s"], float)
    angles_rad = np.asarray(arrays["angles_rad"], float)
    tibia_in_femur = np.asarray(arrays["X_FT"], float)
    tibia_transforms = np.asarray(arrays["X_GT"], float)
    femur_transforms = np.asarray(arrays["X_GF"], float)

    if (
        time_s.ndim != 1
        or len(time_s) < 2
        or np.any(np.diff(time_s) <= 0)
        or angles_rad.shape != (len(time_s), 3)
        or tibia_in_femur.shape != (len(time_s), 4, 4)
    ):
        raise ValueError("Invalid motion arrays")

    if not all(
        np.isfinite(value).all()
        for value in (
            time_s,
            angles_rad,
            tibia_in_femur,
            tibia_transforms,
            femur_transforms,
        )
    ):
        raise ValueError("Nonfinite arrays")

    model_path = Path(arguments.model).expanduser().resolve()
    model_hash = hashlib.sha256(
        model_path.read_bytes()
    ).hexdigest()

    if (
        model_hash != spec["model_sha256"]
        or model_hash != motion_report["model_sha256"]
    ):
        raise ValueError("Model identity differs")

    axis_index = {"x": 0, "y": 1, "z": 2}[arguments.moment_axis]
    moment_axis = np.eye(3)[axis_index]
    moment_magnitude = float(
        spec["required_peak_moment_Nm"]
    )

    if (
        not np.isfinite(moment_magnitude)
        or moment_magnitude <= 0
    ):
        raise ValueError("Invalid moment magnitude")

    active_coordinate_index = int(
        spec["active_coordinate_index"]
    )

    if active_coordinate_index not in (1, 2):
        raise ValueError(
            "Expected knee assessment coordinate1or2"
        )

    import opensim

    model = opensim.Model(str(model_path))
    state = model.initSystem()

    coordinates = [
        model.getCoordinateSet().get(name)
        for name in spec["coordinate_names"]
    ]
    tibia = model.getBodySet().get(spec["tibia_body"])
    femur = model.getBodySet().get(spec["femur_body"])

    lower_limits = np.array(
        [coordinate.getRangeMin() for coordinate in coordinates]
    )
    upper_limits = np.array(
        [coordinate.getRangeMax() for coordinate in coordinates]
    )

    def pose(coordinate_values):
        if (
            np.any(coordinate_values < lower_limits - 1e-10)
            or np.any(
                coordinate_values > upper_limits + 1e-10
            )
        ):
            raise ValueError(
                "Axis probe would exceed coordinate limits"
            )

        for coordinate, value in zip(
            coordinates,
            coordinate_values,
        ):
            coordinate.setValue(state, float(value), False)

        model.assemble(state)
        model.realizePosition(state)

        actual_values = [
            coordinate.getValue(state)
            for coordinate in coordinates
        ]

        if not np.allclose(
            actual_values,
            coordinate_values,
            atol=1e-8,
            rtol=0,
        ):
            raise ValueError(
                "Coordinate readback differs"
            )

        def transform(body):
            body_transform = body.getTransformInGround(state)
            rotation = body_transform.R().toMat33()
            position = body_transform.p()

            matrix = np.eye(4)
            matrix[:3, :3] = [
                [
                    rotation.get(row, column)
                    for column in range(3)
                ]
                for row in range(3)
            ]
            matrix[:3, 3] = [
                position.get(index) for index in range(3)
            ]

            return matrix

        return transform(tibia), transform(femur)

    perturbation = 1e-5
    angular_axes = []
    linear_derivatives = []
    maximum_norm_error = 0.0
    maximum_pose_error = 0.0

    for sample_index, coordinate_values in enumerate(
        angles_rad
    ):
        state.setTime(float(time_s[sample_index]))

        tibia_transform, femur_transform = pose(
            coordinate_values
        )

        maximum_pose_error = max(
            maximum_pose_error,
            float(
                np.max(
                    np.abs(
                        tibia_transform
                        - tibia_transforms[sample_index]
                    )
                )
            ),
            float(
                np.max(
                    np.abs(
                        femur_transform
                        - femur_transforms[sample_index]
                    )
                )
            ),
        )

        perturbation_vector = np.zeros(3)
        perturbation_vector[active_coordinate_index] = (
            perturbation
        )

        positive_tibia, _ = pose(
            coordinate_values + perturbation_vector
        )
        negative_tibia, _ = pose(
            coordinate_values - perturbation_vector
        )

        angular_axis = (
            tibia_transform[:3, :3].T
            @ Rotation.from_matrix(
                positive_tibia[:3, :3]
                @ negative_tibia[:3, :3].T
            ).as_rotvec()
            / (2 * perturbation)
        )

        linear_derivative = (
            tibia_transform[:3, :3].T
            @ (
                positive_tibia[:3, 3]
                - negative_tibia[:3, 3]
            )
            / (2 * perturbation)
        )

        angular_axes.append(angular_axis)
        linear_derivatives.append(linear_derivative)

        maximum_norm_error = max(
            maximum_norm_error,
            abs(np.linalg.norm(angular_axis) - 1),
        )

    angular_axes = np.array(angular_axes)
    linear_derivatives = np.array(linear_derivatives)

    axis_alignment = (
        angular_axes @ moment_axis
    ) / np.linalg.norm(angular_axes, axis=1)

    axis_deviation_deg = np.rad2deg(
        np.arccos(np.clip(axis_alignment, -1, 1))
    )

    if (
        maximum_pose_error > 1e-8
        or maximum_norm_error > 1e-5
        or axis_deviation_deg.max() > 0.01
    ):
        raise ValueError(
            f"Axis/model validation failed: "
            f"pose={maximum_pose_error},"
            f"norm={maximum_norm_error},"
            f"angle_deg={axis_deviation_deg.max()}"
        )

    active = active_cases(time_s, phases)

    wrench_cases = np.zeros((2, 6))
    wrench_cases[0, 3:] = -moment_magnitude * moment_axis
    wrench_cases[1, 3:] = moment_magnitude * moment_axis

    # Realized pure moment does virtual work approximately magnitude*dq for the
    # active model coordinate. This does not identify anatomical clinical labels.
    maximum_projection_error = float(
        np.max(
            np.abs(
                angular_axes @ moment_axis - 1
            )
        )
    )

    canonical_phases = []
    station_groups = []

    for phase in phases:
        is_assessment = (
            phase["kind"] == "assessment_envelope"
        )
        group_id = phase["station_id"]

        if is_assessment and group_id not in station_groups:
            station_groups.append(group_id)

        if is_assessment:
            active_case_indices = [
                0 if phase["coordinate_sign"] == -1 else 1
            ]
            position_tolerance_m = 0.020
            orientation_tolerance_rad = np.deg2rad(2)
        else:
            active_case_indices = []
            position_tolerance_m = 0.030
            orientation_tolerance_rad = np.deg2rad(3)

        canonical_phases.append(
            dict(
                id=phase["id"],
                kind=(
                    "station" if is_assessment else "transfer"
                ),
                group_id=group_id,
                start_time_s=phase["start_time_s"],
                end_time_s=phase["end_time_s"],
                active_case_indices=active_case_indices,
                position_tolerance_m=position_tolerance_m,
                orientation_tolerance_rad=(
                    orientation_tolerance_rad
                ),
            )
        )

    if (
        not np.allclose(
            femur_transforms,
            femur_transforms[0],
            atol=1e-8,
            rtol=0,
        )
        or not np.allclose(
            femur_transforms[0] @ tibia_in_femur,
            tibia_transforms,
            atol=1e-8,
            rtol=0,
        )
    ):
        raise ValueError(
            "Anatomical reference mismatch"
        )

    legacy_regression = None

    if arguments.legacy_vv_dir:
        legacy_directory = Path(arguments.legacy_vv_dir)

        with np.load(
            legacy_directory / "phased_vv_protocol.npz",
            allow_pickle=False,
        ) as legacy_arrays:
            np.testing.assert_allclose(
                time_s,
                legacy_arrays["time_s"],
                atol=1e-10,
                rtol=0,
            )
            np.testing.assert_allclose(
                angles_rad,
                legacy_arrays["angles_rad"],
                atol=1e-12,
                rtol=0,
            )
            np.testing.assert_allclose(
                wrench_cases,
                legacy_arrays["capability_cases_T"],
                atol=1e-12,
                rtol=0,
            )
            np.testing.assert_array_equal(
                active,
                legacy_arrays["capability_case_active"],
            )
            np.testing.assert_allclose(
                tibia_transforms,
                legacy_arrays["X_GT"],
                atol=1e-8,
                rtol=0,
            )

        legacy_regression = (
            "PASS: saved times, motion, wrench vectors, "
            "and active masks reproduce historical VV"
        )

    output_directory.mkdir(parents=True)

    np.savez_compressed(
        output_directory / "task_arrays.npz",
        time_s=time_s,
        X_FT=tibia_in_femur,
        angles_rad=angles_rad,
        wrench_cases_T=wrench_cases,
        active_cases=active,
        X_GF_reference=femur_transforms[0],
    )

    envelope = dict(
        schema="kinematic_wrench_task_envelope_v1",
        task_id=spec["task_id"],
        arrays_file="task_arrays.npz",
        reference_frame=(
            "F: fixed femur_body "
            + spec["femur_body"]
        ),
        task_frame=(
            "T: tibia_body " + spec["tibia_body"]
        ),
        pose_semantics=(
            "X_FT maps task frame T into "
            "anatomical reference F"
        ),
        placement_semantics=(
            "X_BF constant per trial, supplied "
            "separately by evaluator"
        ),
        wrench_order=[
            "Fx",
            "Fy",
            "Fz",
            "Mx",
            "My",
            "Mz",
        ],
        wrench_frame="T",
        wrench_origin="T origin",
        wrench_action="robot_on_tibia",
        wrench_semantics=(
            "alternative signed peak capacity, "
            "not simultaneous loads or commanded "
            "waveform"
        ),
        motion_interpolation=(
            "linear translation and rotation SLERP "
            "between saved samples"
        ),
        wrench_interpolation=(
            "constant per-case vectors in T"
        ),
        activation_rule=(
            "union of phase active_case_indices on "
            "closed intervals; empty inside transfer; "
            "no summation of alternative cases"
        ),
        tolerance_rule=(
            "minimum applicable phase tolerance at "
            "shared boundaries"
        ),
        phases=canonical_phases,
        groups=station_groups,
        source_spec=spec,
        model_sha256=model_hash,
        motion_source_sha256=hashlib.sha256(
            (
                motion_directory / "motion_arrays.npz"
            ).read_bytes()
        ).hexdigest(),
        task_arrays_sha256=hashlib.sha256(
            (
                output_directory / "task_arrays.npz"
            ).read_bytes()
        ).hexdigest(),
        scope=(
            "Task geometry and nominal capacity "
            "requirements only. Robot reserve5deg, "
            "budget, attachment and placement supplied "
            "by separate evaluation config. No robot "
            "path feasibility, collision or dynamics "
            "claim."
        ),
    )

    (
        output_directory / "task.json"
    ).write_text(
        json.dumps(envelope, indent=2, allow_nan=False)
    )

    report = dict(
        status="envelope_build_PASS",
        task_id=spec["task_id"],
        samples=len(time_s),
        phases=len(phases),
        station_groups=len(station_groups),
        active_samples=int(active.any(axis=1).sum()),
        both_alternative_cases_samples=int(
            active.all(axis=1).sum()
        ),
        axis=arguments.moment_axis,
        moment_Nm=moment_magnitude,
        axis_checked_postures=len(time_s),
        max_axis_deviation_deg=float(
            axis_deviation_deg.max()
        ),
        max_axis_norm_error=float(maximum_norm_error),
        max_pose_reproduction_error=maximum_pose_error,
        max_unit_generalized_moment_projection_error=(
            maximum_projection_error
        ),
        max_tibia_origin_derivative_norm_m_per_rad=float(
            np.linalg.norm(
                linear_derivatives,
                axis=1,
            ).max()
        ),
        legacy_load_regression=legacy_regression,
        robot_path_feasibility_checked=False,
        existing_pilot_directly_compatible=False,
    )

    (
        output_directory / "validation_report.json"
    ).write_text(
        json.dumps(report, indent=2, allow_nan=False)
    )

    with np.load(
        output_directory / "task_arrays.npz",
        allow_pickle=False,
    ) as saved_arrays:
        np.testing.assert_array_equal(
            saved_arrays["active_cases"],
            active,
        )
        np.testing.assert_array_equal(
            saved_arrays["wrench_cases_T"],
            wrench_cases,
        )
        np.testing.assert_allclose(
            saved_arrays["X_FT"],
            tibia_in_femur,
            atol=0,
            rtol=0,
        )

    import matplotlib

    matplotlib.use("Agg")

    import matplotlib.pyplot as plt

    figure, axes = plt.subplots(
        3,
        1,
        figsize=(12, 9),
        sharex=True,
        layout="constrained",
    )

    for coordinate_index, coordinate_name in enumerate(
        ("flexion", "VV", "IE")
    ):
        axes[0].plot(
            time_s,
            np.rad2deg(angles_rad[:, coordinate_index]),
            label=coordinate_name,
        )

    axes[0].set_ylabel("Coordinate [deg]")
    axes[0].legend()

    for case_index, case_label in enumerate(
        ("negative case", "positive case")
    ):
        axes[1].step(
            time_s,
            active[:, case_index].astype(int),
            where="post",
            label=case_label,
        )

    axes[1].set_ylabel("Active case (Boolean)")
    axes[1].legend()
    axes[1].set_title(
        "Alternative requirements, not a commanded "
        "moment waveform"
    )

    axes[2].plot(time_s, axis_deviation_deg)
    axes[2].set(
        xlabel="Development time [s]",
        ylabel="Axis deviation [deg]",
    )

    for axis in axes:
        axis.grid(alpha=0.25)

        for phase in canonical_phases:
            if phase["kind"] == "transfer":
                axis.axvspan(
                    phase["start_time_s"],
                    phase["end_time_s"],
                    color="gray",
                    alpha=0.12,
                )

    figure.suptitle(
        spec["task_id"]
        + ": motion, activation and full-motion "
        "axis validation"
    )

    figure.savefig(
        output_directory / "task_validation.png",
        dpi=160,
    )
    plt.close(figure)

    print(json.dumps(report, indent=2))
    print("No robot optimization was performed.")


if __name__ == "__main__":
    main()