#!/usr/bin/env python3
"""Compile coordinate schedules and OpenSim motion; reproduce legacy VV.

No IK, placement search or wrench-vector assignment. Reports local coordinate
axes to resolve wrench direction BEFORE a complete optimizer envelope is built.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def schedule(spec):
    flexion = np.array(spec["flexion_stations_deg"], float)
    positive = (
        np.array(spec["source_table_positive_deg"], float)
        * spec["angle_multiplier"]
    )
    negative = (
        np.array(spec["source_table_negative_deg"], float)
        * spec["angle_multiplier"]
    )
    active_index = int(spec["active_coordinate_index"])

    if (
        active_index not in (1, 2)
        or len(flexion) == 0
        or positive.shape != flexion.shape
        or negative.shape != flexion.shape
        or not np.isfinite(np.r_[flexion, positive, negative]).all()
        or np.any(np.diff(flexion) <= 0)
        or min(positive.min(), negative.min()) <= 0
    ):
        raise ValueError("Invalid stations/amplitudes")

    phases = []
    times = []
    angles = []
    rates = []
    accelerations = []
    members = []
    clock = 0.0

    def append(phase, start, end, duration, max_dt):
        nonlocal clock

        if (
            not np.isfinite(duration)
            or not np.isfinite(max_dt)
            or min(duration, max_dt) <= 0
        ):
            raise ValueError("Invalid timing")

        sample_count = int(np.ceil(duration / max_dt))
        first_node = len(times) - 1 if times else 0
        phase_index = len(phases)

        for sample_index in range(sample_count + 1):
            fraction = sample_index / sample_count
            smoothstep = (
                10 * fraction**3
                - 15 * fraction**4
                + 6 * fraction**5
            )
            velocity = (
                30 * fraction**2
                - 60 * fraction**3
                + 30 * fraction**4
            ) / duration
            acceleration = (
                60 * fraction
                - 180 * fraction**2
                + 120 * fraction**3
            ) / duration**2

            value = start + (end - start) * smoothstep

            if times and sample_index == 0:
                if (
                    abs(times[-1] - clock) > 1e-10
                    or not np.allclose(
                        angles[-1],
                        value,
                        atol=1e-12,
                        rtol=0,
                    )
                ):
                    raise ValueError("Phase join inconsistent")

                members[-1].append(phase_index)
                continue

            times.append(clock + duration * fraction)
            angles.append(value)
            rates.append((end - start) * velocity)
            accelerations.append((end - start) * acceleration)
            members.append([phase_index])

        phases.append(
            dict(
                **phase,
                start_time_s=clock,
                end_time_s=clock + duration,
                duration_s=duration,
                start_node=first_node,
                end_node=len(times) - 1,
                start_deg=np.rad2deg(start).tolist(),
                end_deg=np.rad2deg(end).tolist(),
            )
        )
        clock += duration

    for station_index, flexion_deg in enumerate(flexion):
        timing = dict(spec["timing_defaults"])
        timing.update(
            spec.get("station_timing_overrides", {}).get(
                str(int(flexion_deg))
                if float(flexion_deg).is_integer()
                else str(flexion_deg),
                {},
            )
        )

        neutral = np.deg2rad([flexion_deg, 0, 0])

        for sign, direction_name, amplitude in (
            (1, "positive", positive[station_index]),
            (-1, "negative", negative[station_index]),
        ):
            peak = neutral.copy()
            peak[active_index] = np.deg2rad(sign * amplitude)

            for direction, start, end in (
                ("out", neutral, peak),
                ("return", peak, neutral),
            ):
                append(
                    dict(
                        id=(
                            f"flex_{flexion_deg:g}_"
                            f"{direction_name}_{direction}"
                        ),
                        kind="assessment_envelope",
                        station_id=f"flexion_{flexion_deg:g}",
                        coordinate_sign=sign,
                    ),
                    start,
                    end,
                    float(timing[f"{direction_name}_{direction}_s"]),
                    float(timing["max_sample_dt_s"]),
                )

        if station_index < len(flexion) - 1:
            next_flexion = flexion[station_index + 1]

            append(
                dict(
                    id=(
                        f"transfer_{flexion_deg:g}_"
                        f"to_{next_flexion:g}"
                    ),
                    kind="flexion_transfer",
                    station_id=None,
                    coordinate_sign=0,
                ),
                neutral,
                np.deg2rad([next_flexion, 0, 0]),
                float(timing["transfer_s"]),
                float(timing["max_sample_dt_s"]),
            )

    return (
        np.array(times),
        np.array(angles),
        np.array(rates),
        np.array(accelerations),
        phases,
        members,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", required=True)
    parser.add_argument("--model", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--legacy-vv-dir")

    arguments = parser.parse_args()

    spec = json.loads(Path(arguments.spec).read_text())
    model_path = Path(arguments.model).expanduser().resolve()
    output_directory = Path(arguments.output_dir)

    if output_directory.exists():
        raise FileExistsError("Choose new output directory")

    model_hash = hashlib.sha256(model_path.read_bytes()).hexdigest()

    if model_hash != spec["model_sha256"]:
        raise ValueError("Model hash differs from spec")

    (
        time_s,
        angles_rad,
        coordinate_rates,
        coordinate_accelerations,
        phases,
        members,
    ) = schedule(spec)

    import opensim
    from scipy.spatial.transform import Rotation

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

    if (
        np.any(angles_rad < lower_limits - 1e-10)
        or np.any(angles_rad > upper_limits + 1e-10)
    ):
        raise ValueError(
            "Schedule exceeds declared coordinate bounds; "
            "no clamping applied"
        )

    def frame(body):
        transform = body.getTransformInGround(state)
        rotation = transform.R().toMat33()
        position = transform.p()

        matrix = np.eye(4)
        matrix[:3, :3] = [
            [rotation.get(row, column) for column in range(3)]
            for row in range(3)
        ]
        matrix[:3, 3] = [
            position.get(index) for index in range(3)
        ]

        return matrix

    def pose(time, coordinate_values):
        if (
            np.any(coordinate_values < lower_limits - 1e-10)
            or np.any(coordinate_values > upper_limits + 1e-10)
        ):
            raise ValueError("Probe outside coordinate bounds")

        state.setTime(float(time))

        for coordinate, value in zip(coordinates, coordinate_values):
            coordinate.setValue(state, float(value), False)

        model.assemble(state)
        model.realizePosition(state)

        actual_values = np.array(
            [coordinate.getValue(state) for coordinate in coordinates]
        )

        if not np.allclose(
            actual_values,
            coordinate_values,
            atol=1e-8,
            rtol=0,
        ):
            raise ValueError("OpenSim coordinate readback differs")

        return frame(tibia), frame(femur)

    tibia_transforms = []
    femur_transforms = []

    for time, coordinate_values in zip(time_s, angles_rad):
        tibia_transform, femur_transform = pose(
            time,
            coordinate_values,
        )
        tibia_transforms.append(tibia_transform)
        femur_transforms.append(femur_transform)

    tibia_transforms = np.array(tibia_transforms)
    femur_transforms = np.array(femur_transforms)

    if not np.allclose(
        femur_transforms,
        femur_transforms[0],
        atol=1e-8,
        rtol=0,
    ):
        raise ValueError("Femur moved intrinsically")

    tibia_in_femur = np.linalg.inv(femur_transforms[0]) @ tibia_transforms

    # Angular derivative in current T axes at neutral station poses. This is a
    # numeric axis observation, not an independently confirmed anatomical label.
    probes = []
    perturbation = 1e-5

    for flexion_deg in spec["flexion_stations_deg"]:
        neutral = np.deg2rad([flexion_deg, 0, 0])
        neutral_tibia, _ = pose(0, neutral)

        for coordinate_index in (1, 2):
            positive_probe = neutral.copy()
            negative_probe = neutral.copy()
            positive_probe[coordinate_index] += perturbation
            negative_probe[coordinate_index] -= perturbation

            positive_tibia, _ = pose(0, positive_probe)
            negative_tibia, _ = pose(0, negative_probe)

            angular_derivative = (
                neutral_tibia[:3, :3].T
                @ Rotation.from_matrix(
                    positive_tibia[:3, :3]
                    @ negative_tibia[:3, :3].T
                ).as_rotvec()
                / (2 * perturbation)
            )

            origin_velocity = (
                neutral_tibia[:3, :3].T
                @ (
                    positive_tibia[:3, 3]
                    - negative_tibia[:3, 3]
                )
                / (2 * perturbation)
            )

            probes.append(
                dict(
                    flexion_deg=flexion_deg,
                    coordinate=spec["coordinate_names"][
                        coordinate_index
                    ],
                    angular_derivative_T=angular_derivative.tolist(),
                    angular_derivative_norm=float(
                        np.linalg.norm(angular_derivative)
                    ),
                    tibia_origin_derivative_T_m_per_rad=(
                        origin_velocity.tolist()
                    ),
                )
            )

    regression = None

    if arguments.legacy_vv_dir:
        if spec["active_coordinate_index"] != 1:
            raise ValueError("VV regression only for VV spec")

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

            tibia_error = float(
                np.max(
                    np.abs(
                        tibia_transforms
                        - legacy_arrays["X_GT"]
                    )
                )
            )
            femur_error = float(
                np.max(
                    np.abs(
                        femur_transforms
                        - legacy_arrays["X_GF"]
                    )
                )
            )

            if max(tibia_error, femur_error) > 1e-8:
                raise ValueError(
                    "Regenerated OpenSim poses differ "
                    "from historical task"
                )

        legacy_metadata = json.loads(
            (
                legacy_directory / "phased_vv_protocol.json"
            ).read_text()
        )

        if len(phases) != len(legacy_metadata["phases"]):
            raise ValueError("Phase count differs")

        for current_phase, legacy_phase in zip(
            phases,
            legacy_metadata["phases"],
        ):
            for key in (
                "start_time_s",
                "end_time_s",
                "start_node",
                "end_node",
            ):
                if current_phase[key] != legacy_phase[key]:
                    raise ValueError(
                        "Legacy phase boundary differs"
                    )

        regression = dict(
            status="PASS",
            max_X_GT_difference=tibia_error,
            max_X_GF_difference=femur_error,
            note=(
                "Motion regression only. Wrench masks/vectors "
                "compiled in next stage, not silently changed here."
            ),
        )

    output_directory.mkdir(parents=True)

    np.savez_compressed(
        output_directory / "motion_arrays.npz",
        time_s=time_s,
        angles_rad=angles_rad,
        coordinate_rates_rad_s=coordinate_rates,
        coordinate_accelerations_rad_s2=coordinate_accelerations,
        X_GT=tibia_transforms,
        X_GF=femur_transforms,
        X_FT=tibia_in_femur,
    )

    (
        output_directory / "motion_spec_resolved.json"
    ).write_text(json.dumps(spec, indent=2))

    (
        output_directory / "phases.json"
    ).write_text(
        json.dumps(
            dict(
                phases=phases,
                node_phase_memberships=members,
            ),
            indent=2,
        )
    )

    (
        output_directory / "coordinate_axis_probe.json"
    ).write_text(json.dumps(probes, indent=2))

    report = dict(
        status="motion_compilation_PASS",
        task_id=spec["task_id"],
        samples=len(time_s),
        duration_s=float(time_s[-1] - time_s[0]),
        phases=len(phases),
        stations=len(spec["flexion_stations_deg"]),
        coordinate_ranges_deg=np.rad2deg(
            np.c_[lower_limits, upper_limits]
        ).tolist(),
        model_sha256=model_hash,
        legacy_motion_regression=regression,
        optimizer_ready=False,
        scope=(
            "OpenSim kinematics/schedule and axis probes only. "
            "No wrench-vector assignment, IK, capability or "
            "new path feasibility claim."
        ),
    )

    (
        output_directory / "report.json"
    ).write_text(
        json.dumps(report, indent=2, allow_nan=False)
    )

    print(json.dumps(report, indent=2))
    print(
        "Coordinate axis probes:",
        output_directory / "coordinate_axis_probe.json",
    )


if __name__ == "__main__":
    main()