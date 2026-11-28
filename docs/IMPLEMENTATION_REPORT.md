# Implementation Report: KUKA Knee Task Optimization and Null-Space Control


## Contents

- [0. Front matter and scope](#0-front-matter-and-scope)
- [1. System architecture and dataflow](#1-system-architecture-and-dataflow)
- [2. Repository, environment and provenance](#2-repository-environment-and-provenance)
- [3. Task definition and envelope](#3-task-definition-and-envelope)
- [4. Geometry, kinematics and mechanics](#4-geometry-kinematics-and-mechanics)
- [5. Placement generation and screening](#5-placement-generation-and-screening)
- [6. Whole-task evaluation and audit](#6-whole-task-evaluation-and-audit)
- [7. Collision, ranking, eligibility and rescoring](#7-collision-ranking-eligibility-and-rescoring)
- [8. Campaign orchestration](#8-campaign-orchestration)
- [9. Review and visualization](#9-review-and-visualization)
- [10. Plan export](#10-plan-export)
- [11. Execution layer](#11-execution-layer)
- [12. Controller package](#12-controller-package)
- [13. Run analysis](#13-run-analysis)
- [14. Design decisions and limitations](#14-design-decisions-and-limitations)
- [Appendices](#appendices)

# 0. Front matter and scope

## 0.1 Purpose

This report explains the implementation of the knee-task optimization and torque-based impedance-control workflow for the KUKA LBR Med 14. It connects the mathematics to the modules that implement it: defining a knee task, searching for a placement and attachment, evaluating and ranking joint paths, exporting a reviewed selection, replaying its Cartesian reference in Gazebo, and analyzing the recorded motion.

The emphasis is on responsibilities, algorithms, data contracts and design choices. Operating commands belong to the [pipeline manual](PIPELINE_MANUAL.md) and [installation guide](INSTALLATION_AND_QUICKSTART.md). Numerical experimental results and their interpretation are outside this report's scope.

## 0.2 Code basis and boundaries

This report describes repository revision `105e01416c69b4d9a371307cf17a77d220e68e6c`. Controller equations, interfaces and settings refer to that code version. Implemented behavior is distinguished throughout from intended use and measured performance.

The offline optimizer and the live controller solve different problems. An optimizer path predicts how a chosen design could perform the task under specified model assumptions. The controller executes a Cartesian reference and can evolve to a different redundant posture. The analyzer then measures what was recorded; optimizer scores do not substitute for those measurements.

The documented integration is a Gazebo baseline, not a patient or hardware-use procedure. The tibia geometry is simplified, capability is nominal and zero-bias, collision checks are sampled, and enabled null-space operation is not fully validated. These qualifications are part of the method, not exceptions to it.

## 0.3 Reading the report

Chapters 1–2 establish the architecture and software boundaries. Chapters 3–8 describe task construction and offline search; Chapters 9–10 describe review and export. Chapters 11–13 explain execution, the controller laws and run analysis. Chapter 14 brings the principal design choices together without introducing experimental conclusions. The appendices provide a compact map of files, artifacts and notation.

*Source basis:* [task reader](../optimizer/task_envelope.py), [controller package](../controller/), [pipeline manual](PIPELINE_MANUAL.md), and the implementation chapters below.

# 1. System architecture and dataflow

## 1.1 Two coupled problems

The project first selects an experimental arrangement and then executes its task. A candidate arrangement, called a design, consists of a fixed femur placement relative to the robot base and a rigid tibia attachment to the end effector. The task envelope describes the required knee motion independently of that choice. Combining the envelope with a design determines the end-effector motion the robot must realize.

The offline stages search for joint paths that realize that motion and evaluate their nominal load capability and joint room. The execution layer does not replay those joints as a prescribed CIC posture: it uses them to initialize and to provide a posture comparison while following the exported Cartesian reference. This boundary is essential when comparing planned and executed behavior.

## 1.2 Artifact flow

```text
Task specifications + OpenSim knee model
  -> compiled motion -> finalized task envelope

Envelope + robot model + physical/search configuration
  -> candidate pool -> pointwise screen -> promoted designs
  -> whole-task paths + independent audits
  -> sampled collision results -> guarded ranking

Ranked campaign -> human-facing review + selection manifest
  -> exported plan + dense Cartesian reference
  -> JIC initialization -> CIC replay + run records
  -> offline analysis
```

The boundaries are implemented as files rather than implicit shared state. JSON records identities, settings and outcomes; compressed NumPy arrays carry motion, poses and joints; CSV files expose time series and ranking quantities. Subsequent stages consume the recorded outputs and verify the identities relevant to their work.

| Boundary | Authoritative artifact | Consumer |
|---|---|---|
| Task definition to optimization | `task.json` and `task_arrays.npz` | Generator, screen and evaluator |
| Screening to evaluation | `promoted.json` | Parallel evaluation coordinator |
| Evaluation to ranking | Audited saved paths and collision report | Guarded ranker |
| Ranking to export | Reviewer-produced `controller_test_manifest.json` | Exporter |
| Export to execution | `plan.json` and `reference.npz` | Selected-plan runner |
| Execution to assessment | Replay CSV and run records | Offline analyzer |

## 1.3 Ownership of a result

The campaign orchestrator owns stage sequencing and the frozen study identity, but delegates each numerical calculation to its stage module. The exporter owns packaging and reference generation, not controller configuration. The runner owns authorization, switching, parameter requests and reference publication; the C++ controllers own the feedback torque laws. The analyzer owns measurements calculated from the logged observations.

Each successful outcome is therefore local to its stage. Reaching the initial pose does not establish a connected task path. Finding a path does not establish controller tracking. A completed replay does not establish acceptable measured performance. The architecture preserves those distinctions rather than combining them into one undifferentiated success flag.

*Source map:* [campaign orchestration](../optimizer/run_task_campaign.py), [export](../scripts/export_selected_knee_plan.py), [execution](../scripts/run_selected_plan.py), [controllers](../controller/src/), [analysis](../scripts/analyze_selected_knee_run.py). Algorithms and evidence boundaries are detailed in Chapters 3–13.

# 2. Repository, environment and provenance

## 2.1 Software layers

The documented platform is Ubuntu 24.04 with ROS 2 Jazzy and Gazebo. The software separates the dependency layers below rather than making every stage depend on the full installation.

| Layer | Principal dependencies | Responsibility |
|---|---|---|
| Task compilation | OpenSim Python bindings, NumPy and SciPy | Anatomical motion and axis validation |
| Offline optimization | NumPy, SciPy, Pinocchio and Coal | Robot kinematics, bounded search, capability and collisions |
| Execution and control | ROS 2, `ros2_control`, KDL and Eigen | Initialization, reference exchange and effort control |
| Offline reports | NumPy, SciPy and Matplotlib; Pillow for GIFs | Visual review and recorded-run analysis |

ROS-free numerical code is not necessarily independent of the workspace filesystem. In particular, collision geometry is resolved from the sourced robot-description package, and the geometry reviewers use those same assets. The run analyzer is less coupled: it has its own minimal URDF-chain implementation and does not import the optimizer's Pinocchio adapter.

*Source map:* [compiler](../optimizer/compilation/compile_knee_motion.py), [robot adapter](../optimizer/robot_model.py), [collision checker](../optimizer/tibia_collision.py), [analyzer](../scripts/analyze_selected_knee_run.py). Platform and workspace paths: [installation guide](INSTALLATION_AND_QUICKSTART.md).

## 2.2 Controller package and external stack

The repository's `controller/` directory is a package snapshot containing `COLCON_IGNORE`. The documented build uses a separate live `lbr_impedance_control` package in the ROS workspace. Editing the snapshot alone therefore does not alter the loaded controller. Its [CMake configuration](../controller/CMakeLists.txt) generates the actions and diagnostic message and builds the plugin library; installation makes the launch files, world and configuration available to ROS.

The [Gazebo integration patch](patches/lbr_stack_gazebo_dab3f756.patch) modifies two external `lbr_ros2_control` files. It registers the JIC and CIC plugins, configures a 200 Hz controller-manager update rate, supplies initial controller parameters and changes the Gazebo joint-command interfaces to effort. The non-Gazebo branch retains a position interface as well. This matches the interface distinction in the controllers; it is not a validation of physical hardware behavior.

Controller parameters have several sources: C++ declarations, external stack configuration and explicit runner requests. They must not be conflated. For example, the patch supplies initial CIC gains, while the baseline runner applies its own replay profile. Chapter 11 describes those requests, and Chapter 12 describes the laws that use them.

## 2.3 Models and versioned inputs

The OpenSim knee model and the robot URDF are separate models with separate identities. Compilation verifies the knee model against its task specification. `RobotModel` checks the robot URDF against its audited hash. The campaign then freezes its stage sources, envelope, model and study configurations; output records preserve which inputs were used.

The included [VV](../optimizer/inputs/task_envelopes/varus_valgus/task.json) and [IE](../optimizer/inputs/task_envelopes/internal_external_rotation/task.json) envelope metadata declare the same pose/wrench conventions and alternative signed load semantics. Neither includes a `loading_model` field, so the reader uses its default direct-case handling. The finalizer described in Chapter 3 constructs the corresponding pure-moment cases; the reader does not infer a distal force merely from the default identifier's name.

The arrays and recorded hashes form an input contract, not a license to replace its contents without rebuilding the relevant study. Likewise, exported plans preserve a reviewed selection rather than updating automatically when a campaign or policy changes.

## 2.4 Import support and documentation

[`optimizer/conftest.py`](../optimizer/conftest.py) makes optimizer modules importable when pytest is started from the repository root. It is import-path support, not a test suite or proof of coverage. Entry-point scripts and visualization modules also resolve their repository-local dependencies; the supported working directories and environment setup remain documented in the [manual](PIPELINE_MANUAL.md).

The implementation report explains why the modules are separated and how their artifacts fit together. The manual specifies how to operate them. Neither document substitutes for the source or for measurements needed to validate a changed study.

# 3. Task definition and envelope

## 3.1 Role in the pipeline

Every later stage of the optimizer needs one precise description of what the robot must do to the knee. This chapter covers the three steps that produce it and the class that reads it back:

1. A **task specification** (JSON) defines the stations, amplitudes, timing and required moment.
2. **Compilation** turns the specification into a sampled motion of the tibia relative to the femur, using the OpenSim knee model.
3. **Finalization** checks the direction of the required moment along the whole motion and writes the **task envelope**: the motion, two alternative signed moment requirements, and the rules saying when each applies.
4. The class `TaskEnvelope` reads the envelope with strict validation and answers the queries the optimizer and the exporter need.

```text
task specification + OpenSim model
        -> compile_knee_motion.py        (sampled motion, phases, axis probes)
        -> finalize_knee_task_envelope.py (axis check, moment cases, activation rules)
        -> task envelope                  (read by TaskEnvelope)
```

No step in this chapter solves robot kinematics, searches placements or checks collisions. The envelope describes the knee task only; robot-specific quantities (reserve, torque budget, attachment, placement) are supplied by later stages.

*Source files:* [`compile_knee_motion.py`](../optimizer/compilation/compile_knee_motion.py), [`finalize_knee_task_envelope.py`](../optimizer/compilation/finalize_knee_task_envelope.py), [`task_envelope.py`](../optimizer/task_envelope.py). Operating instructions: [Manual §4–5](PIPELINE_MANUAL.md#manual-section-4).

## 3.2 Task specification

A specification is a JSON file in [`optimizer/configs/tasks/`](../optimizer/configs/tasks/). Two are provided: [`varus_valgus_motion.json`](../optimizer/configs/tasks/varus_valgus_motion.json) (VV) and [`internal_external_rotation_motion.json`](../optimizer/configs/tasks/internal_external_rotation_motion.json) (IE). The knee is described by three OpenSim coordinates, in this order: flexion–extension, varus–valgus and internal–external rotation. The task drives one of the last two (the *active coordinate*) at a series of fixed flexion angles (*stations*).

| | VV | IE |
|---|---|---|
| Active coordinate | varus–valgus | internal–external rotation |
| Flexion stations | 0°, 15°, 30°, 45°, 60° | 0°, 15°, 30°, 45°, 60° |
| Amplitudes, positive direction | 5, 10, 10, 12, 14° | 10, 17, 20, 21, 19° |
| Amplitudes, negative direction | 5, 10, 10, 12, 14° | 10, 17, 17, 17, 18° |
| Required peak moment | 10 Nm | 5 Nm |
| Phase duration / transfer duration | 10 s / 30 s | 10 s / 30 s |

The amplitudes are the tabulated source values multiplied by `angle_multiplier` (2 for VV, 1 for IE). The doubling of the VV targets was requested for reasons related to the mechanical knee prototype, which belongs to another part of the same research project. The 90° station of the source tables is not used because it lies outside the flexion range of the OpenSim model.

At each station the active coordinate follows the same pattern, then a transfer moves the knee to the next station with no load requirement:

```math
\text{neutral} \rightarrow \text{positive peak} \rightarrow \text{neutral} \rightarrow \text{negative peak} \rightarrow \text{neutral}
```

The positive and negative labels (varus/valgus, internal/external) are interface conventions recorded in the specification. For IE, the specification states that the physical sign mapping was not independently revalidated.

<p align="center">
  <img src="figures/task_timeline.png" width="560" alt="VV task timeline: coordinate excursions and alternative load cases over 320 s">
</p>

*Figure 3.1. Task timeline for the VV example (also used in [Manual §7.1](PIPELINE_MANUAL.md#manual-section-7)).*

## 3.3 Motion compilation

### Time profile

Every phase moves the coordinate vector from $`q_s`$ to $`q_e`$ in time $`T`$ with a quintic profile. With normalized time $`f = (t - t_0)/T \in [0,1]`$:

```math
s(f) = 10f^{3} - 15f^{4} + 6f^{5}, \qquad q(t) = q_s + (q_e - q_s) s(f)
```

```math
\dot q(t) = (q_e - q_s) \frac{s'(f)}{T}, \qquad
\ddot q(t) = (q_e - q_s) \frac{s''(f)}{T^{2}}
```

with $`s'(f) = 30f^{2} - 60f^{3} + 30f^{4}`$ and $`s''(f) = 60f - 180f^{2} + 120f^{3}`$. The profile has $`s(0)=0`$, $`s(1)=1`$ and zero first and second derivatives at both ends, so the coordinate schedule has continuous velocity and acceleration across phase boundaries and reaches each neutral and peak pose with zero velocity and acceleration. No separate dwell interval is inserted. Each phase is sampled at no more than `max_sample_dt_s` (0.5 s), and neighbouring phases share their boundary sample.

For the two shipped tasks this yields 24 phases (4 per station, 4 transfers), a duration of 320 s and 641 samples, matching [Manual §4.2](PIPELINE_MANUAL.md#manual-section-4-topic-2).

### Knee poses

For each sample, OpenSim assembles the model at the scheduled coordinates, and the compiler records the ground-frame poses of the tibia ($`X_{GT}`$) and femur ($`X_{GF}`$). The femur must not move. The motion that matters for the task is the tibia pose in the femur frame:

```math
X_{FT}(t) = X_{GF}(0)^{-1} X_{GT}(t)
```

The compiler rejects, rather than clips, any schedule that leaves the coordinate range of the model, and it checks the model file against the SHA-256 hash stored in the specification.

### Axis probes

To decide in which direction the required moment acts, the compiler estimates, at every neutral station pose, how the tibia rotates per unit change of each of the two non-flexion coordinates. It perturbs the coordinate by $`\pm\varepsilon`$ ($`\varepsilon = 10^{-5}`$ rad) and forms a central difference:

```math
\omega_T = R_T^{\top} \frac{\mathrm{Log} \left(R_{+}R_{-}^{\top}\right)}{2\varepsilon}
```

Here $`R_T`$ is the tibia rotation at the unperturbed pose, $`R_{\pm}`$ the tibia rotations at the perturbed poses, and $`\mathrm{Log}`$ the rotation-vector map. $`\omega_T`$ is the angular velocity per unit coordinate change expressed in the tibia frame. For the shipped specifications it is close to $`(0,1,0)`$ for VV and $`(1,0,0)`$ for IE ([Manual §4.3](PIPELINE_MANUAL.md#manual-section-4-topic-3)). These probes are written to `coordinate_axis_probe.json` and are used by the operator to choose the `--moment-axis` argument of the next step.

*Outputs:* `motion_arrays.npz` (time, coordinates, rates, accelerations, $`X_{GT}`$, $`X_{GF}`$, $`X_{FT}`$), `phases.json`, `coordinate_axis_probe.json`, `motion_spec_resolved.json`, `report.json` (status `motion_compilation_PASS`, `optimizer_ready: false`).

## 3.4 Envelope finalization

### Axis validation

The operator selects the moment axis $`m \in \{e_x, e_y, e_z\}`$ in the tibia frame. The finalizer then repeats the probe of §3.3 at **every** saved sample for the active coordinate and requires the rotation axis $`\omega_{T,k}`$ to coincide with $`m`$:

```math
\theta_k = \arccos \left(\frac{\omega_{T,k}\cdot m}{\lVert\omega_{T,k}\rVert}\right)
```

The build fails unless the largest $`\theta_k`$ is at most $`0.01^{\circ}`$, the norm $`\lVert\omega_{T,k}\rVert`$ is within $`10^{-5}`$ of 1, and the OpenSim poses reproduce the saved ones to $`10^{-8}`$. Because the test is signed, the opposite direction of the axis also fails. The check verifies approximate alignment for virtual work: a moment $`M m`$ gives $`\delta W=M(m\cdot\omega_T) \delta q\approx M \delta q`$ for a small active-coordinate change $`\delta q`$. The approximation is limited by the axis and norm tolerances.

### Moment cases

Two alternative requirements are stored in the order $`[F_x, F_y, F_z, M_x, M_y, M_z]`$, expressed in the tibia frame about its origin, as the action of the robot on the tibia:

```math
w_0 = \begin{bmatrix} \mathbf{0}_{3} \\
 -M m \end{bmatrix}, \qquad
w_1 = \begin{bmatrix} \mathbf{0}_{3} \\
 +M m \end{bmatrix}
```

Case 0 belongs to the negative direction of the active coordinate and case 1 to the positive direction. They are **alternatives**, not simultaneous loads, and they are nominal capacity requirements, not commanded forces. [Manual §3.8](PIPELINE_MANUAL.md#manual-section-3-topic-9)

### Activation and tolerances

Each phase is stored with the cases it activates and with tracking tolerances. An assessment phase activates the case of its sign; transfer phases activate none. Intervals are closed, so at the shared boundary of a positive and a negative phase both cases are active (they are not summed). The finalizer assigns fixed tolerances: 20 mm and 2° for assessment phases, 30 mm and 3° for transfers; at a shared boundary the smaller applies.

### Provenance

`task.json` stores the hashes of the model, of the compiled motion and of `task_arrays.npz`. The reader verifies the last one at load time, so modified arrays are rejected. Outputs: `task.json`, `task_arrays.npz` (time, $`X_{FT}`$, coordinates, wrench cases, activation mask, femur reference), `validation_report.json` (status `envelope_build_PASS`) and `task_validation.png`; see [Manual §5.2](PIPELINE_MANUAL.md#manual-section-5-topic-2).

## 3.5 Envelope reader

[`TaskEnvelope`](../optimizer/task_envelope.py) is a strict reader. At construction it verifies the declared conventions, the arrays hash, the validity of every transform and the consistency of phases (contiguous, covering the whole time range, with activation equal to the stored mask). After that its arrays are read-only. It interpolates but never extrapolates.

| Method | Purpose |
|---|---|
| `pose_at(t)` | tibia pose $`X_{FT}(t)`$: linear interpolation of position, spherical linear interpolation (Slerp) of rotation |
| `required_ee(t, X_BF, A)` | end-effector pose required for a given placement and attachment |
| `case_indices(t)`, `groups_at(t)`, `phases_at(t)` | active load cases, station groups and phases at time $`t`$ |
| `tolerances(t)` | applicable position and orientation tolerances |
| `planning_times(stride)` | sample times for planning: a regular grid plus every phase boundary |
| `wrench_about_tibia_origin_for_case(i, attachment)` | wrench of case $`i`$ about the tibia origin |

The required end-effector pose follows from the robot base pose of the femur frame, $`X_{BF}`$, the task pose, and the attachment transform $`A = X_{ET}`$ (tibia pose in the end-effector frame):

```math
X_{BE}(t) = X_{BF} X_{FT}(t) A^{-1}, \qquad X_{BT}(t) = X_{BF} X_{FT}(t)
```

This is the relation used again by the exporter and the analyzer ([Manual §11.5](PIPELINE_MANUAL.md#manual-section-11-topic-5)).

The reader supports three loading models. The default returns the stored wrench about the tibia origin unchanged. In the supplied envelopes these cases are pure moments, whose reference point can be shifted without changing the moment. The attachment still affects required robot posture and therefore joint-torque demand. The two other models describe a force applied at the attachment origin and convert it to a wrench about the tibia origin through `attachment_origin_wrench_about_tibia` ([Chapter 4](#4-geometry-kinematics-and-mechanics)).

## 3.6 Design rationale

- **The axis is measured, not assumed.** Coordinate names do not guarantee which tibia axis a coordinate rotates about, so the compiler reports it and the finalizer verifies it along the entire motion ([Manual §5.1](PIPELINE_MANUAL.md#manual-section-5-topic-1)).
- **Fail instead of repair.** Out-of-range schedules, wrong model hashes, wrong axes and existing output directories are errors; nothing is clamped or overwritten.
- **Traceability.** Hashes tie the envelope to the model and the arrays, which keeps campaigns reproducible.
- **Separation of concerns.** The envelope contains no robot quantities, so the task description can be evaluated with different placements, attachments and torque budgets; feasibility is determined separately for each design.

## 3.7 Scope and limitations

The envelope is a kinematic and nominal-load description. It does not establish reachability, collision freedom, dynamics or clinical suitability. The varus/valgus and internal/external labels are conventions, and the required moments are nominal requirements rather than measured or commanded loads.

# 4. Geometry, kinematics and mechanics

## 4.1 Role in the pipeline

This chapter covers the geometric and mechanical building blocks that connect the knee task of Chapter 3 to the robot: the frame conventions, the tibia and attachment model, the robot kinematics, the mapping from task wrenches to joint torques, the scalar capability measure, and the collision model. The optimizer stages of Chapters 5–7 are built almost entirely from these pieces.

Four frames are used throughout: the robot base $`B`$ (`lbr_link_0`), the end effector $`E`$ (`lbr_link_ee`), the femur frame $`F`$ (fixed in the base frame for a given design), and the tibia frame $`T`$. A design consists of a placement $`X_{BF}`$ and an attachment $`A = X_{ET}`$. For a task time $`t`$, the robot must satisfy a kinematic loop:

```math
X_{BE}(q) A  =  X_{BF} X_{FT}(t)
```

where $`X_{BE}(q)`$ is the forward kinematics of the robot at joint vector $`q`$ and $`X_{FT}(t)`$ comes from the task envelope. Solving this equation for $`q`$ at selected times is the inverse-kinematics problem that screening and evaluation address later.

<p align="center">
  <img src="figures/frame_loop.png" width="520" alt="Kinematic loop between robot base, end effector, femur frame and tibia frame">
</p>

*Figure 4.1. Frames and transforms of a design. $`X_{BF}`$ and $`A`$ are the design variables; $`X_{BE}(q)`$ is the robot; $`X_{FT}(t)`$ is the task.*

*Source files:* [`transforms.py`](../optimizer/transforms.py), [`attachment.py`](../optimizer/attachment.py), [`robot_model.py`](../optimizer/robot_model.py), [`tibia_task_map.py`](../optimizer/tibia_task_map.py), [`wrench_margin.py`](../optimizer/wrench_margin.py), [`tibia_collision.py`](../optimizer/tibia_collision.py), [`workspace.py`](../optimizer/workspace.py), [`physical_model.json`](../optimizer/configs/physical_model.json).

## 4.2 Transform conventions

[`transforms.py`](../optimizer/transforms.py) fixes the conventions used by all modules. A homogeneous transform $`X_{AC}`$ maps coordinates expressed in frame $`C`$ into frame $`A`$:

```math
\begin{bmatrix}p_A\\
1\end{bmatrix} = X_{AC}\begin{bmatrix}p_C\\
1\end{bmatrix}, \qquad X_{AC}X_{CD} = X_{AD}, \qquad
X_{AC}^{-1} = \begin{bmatrix} R^{\top} & -R^{\top}p \\
 0 & 1 \end{bmatrix}
```

Twists are ordered `[linear; angular]` and wrenches `[force; moment]`. A twist and a wrench are only paired when they refer to the same point and are expressed in the same frame. The module provides validation of rigid transforms (orthogonal rotation, determinant one, last row $`[0,0,0,1]`$), inversion, composition, and helpers that rotate or shift the reference point of twists and wrenches. It contains no robot, OpenSim or optimization code.

## 4.3 Tibia and attachment model

The tibia is modelled as a cylinder of radius 0.03 m and length 0.31 m whose axis is the tibia $`x`$ axis, with its ends at $`x_T = 0`$ (knee end) and $`x_T = 0.31`$ m (distal end). $`+x_T`$ points distally. These dimensions, the attachment offsets and the collision allowance are read from [`physical_model.json`](../optimizer/configs/physical_model.json); [`attachment.py`](../optimizer/attachment.py) falls back to built-in defaults with the same values if that file is missing or is not valid JSON ([Manual §6.2](PIPELINE_MANUAL.md#manual-section-6-topic-2)).

The end-effector frame $`E`$ has $`+z_E`$ as the mounting (approach) direction. Attachments are discrete: nine candidates, indexed deterministically, with no preferred one.

| Attachment | Origin in $`T`$ (m) | $`+z_E`$ direction |
|---|---|---|
| `axial_inline` | $`(0.31,\ 0,\ 0)`$ | toward the knee, along $`-x_T`$ |
| `peripheral_00` … `peripheral_07` | $`(0.28,\ 0.03\cos\theta_k,\ 0.03\sin\theta_k)`$ | radially inward toward the cylinder axis |

with $`\theta_k = 45^{\circ} k`$, $`k = 0,\dots,7`$, measured from $`+y_T`$ toward $`+z_T`$. Since the radial offset equals the cylinder radius, the peripheral origins lie on the cylinder surface, 0.03 m from the distal end; the axial origin lies on the axis at the distal end. In every peripheral mount the $`+x_E`$ and $`+x_T`$ axes are aligned. All nine rotation blocks are proper rotations; the axial $`+z_E`$ is $`180^{\circ}`$ from $`+x_T`$, and the eight peripheral $`+z_E`$ point exactly inward, $`90^{\circ}`$ from $`+x_T`$.

<p align="center">
  <img src="figures/tibia_attachments_3d.png" width="480" alt="Simplified tibia and attachment geometry">
</p>

*Figure 4.2. Tibia cylinder and the nine attachment origins and approach directions ([Manual §7.2](PIPELINE_MANUAL.md#manual-section-7-topic-2)).*

The module stores each attachment as $`A = X_{ET} = X_{TE}^{-1}`$ and offers conversions in both directions (`attachment_to_xte`, `xte_to_attachment`), the catalogue (`make_attachment_catalog`), and the required end-effector pose for a given tibia pose (`required_ee_transform`, $`X_{BE} = X_{BT}X_{TE}`$).

A wrench defined at the attachment origin is referred to the tibia origin by `attachment_origin_wrench_about_tibia`:

```math
F_T = F, \qquad M_T = M_A + p_A \times F
```

where $`p_A`$ is the attachment origin in $`T`$ and $`M_A`$ the moment at the attachment. It follows from equating the power of the wrench at the attachment with its power at the tibia origin, $`F\cdot(v_T + \omega\times p_A) + M_A\cdot\omega = F\cdot v_T + M_T\cdot\omega`$, for any twist. This function is what the envelope reader uses for its attachment-origin loading models (Chapter 3).

## 4.4 Robot kinematics

[`RobotModel`](../optimizer/robot_model.py) is a kinematics-only adapter around the Pinocchio library for the fixed-base LBR Med 14, built from [`models/med14_runtime.urdf`](../optimizer/models/med14_runtime.urdf). It does not use ROS, meshes, dynamics or collision, and it provides:

- joint ordering `lbr_A1`…`lbr_A7`, with position, velocity and effort limits read from the URDF;
- `fk_ee(q)`, the pose $`X_{BE}`$ of `lbr_link_ee` in the base frame, and `frame_poses(q)` for the chain `lbr_link_0`…`lbr_link_7`, `lbr_link_ee`;
- `jacobian_ee(q)`, the $`6\times 7`$ Jacobian of the end-effector origin with rows `[linear; angular]` in base axes;
- `validation_configurations`, a seeded set of interior test configurations.

The joint limits come from the URDF. The URDF itself was generated from the `lbr_ros2_control` description of the Med 14 and also carries Gazebo and `ros2_control` sections, which the optimizer does not use. The fixed chain runs from `lbr_link_0` through seven revolute joints to the fixed end-effector frame `lbr_link_ee`, 0.035 m beyond `lbr_link_7`.

| Joint | Axis in the joint frame | Position limit | Velocity limit | Effort in URDF |
|---|---|---|---|---|
| `lbr_A1` | $`z`$ | ±169° | 85°/s | 200 Nm |
| `lbr_A2` | $`y`$ | ±119° | 85°/s | 200 Nm |
| `lbr_A3` | $`z`$ | ±169° | 100°/s | 200 Nm |
| `lbr_A4` | $`-y`$ | ±119° | 75°/s | 200 Nm |
| `lbr_A5` | $`z`$ | ±169° | 130°/s | 200 Nm |
| `lbr_A6` | $`y`$ | ±119° | 135°/s | 200 Nm |
| `lbr_A7` | $`z`$ | ±174° | 135°/s | 200 Nm |

The constructor verifies the SHA-256 hash of the URDF against an audited value and refuses to run on a different file, with the instruction to review and version the model instead of bypassing the check. It also verifies that the model has seven independent bounded revolute joints in the expected topology. Configurations outside the URDF position limits are rejected. A `RobotModel` owns mutable Pinocchio data and must be used serially.

## 4.5 Task wrenches and joint torques

[`TibiaTaskMap`](../optimizer/tibia_task_map.py) combines the robot with one attachment $`A`$. It evaluates, at any joint vector $`q`$:

- the tibia pose $`X_{BT} = X_{BE}A`$;
- the Jacobian of the tibia origin. With $`r`$ the vector from the end-effector origin to the tibia origin, expressed in the base frame ($`r = R_{BE} p_{ET}`$ with $`p_{ET}`$ the translation of $`A`$), the linear velocity of the tibia origin is $`v_T = v_E + \omega\times r`$, so

```math
J_{v,T} = J_{v,E} - [r]_{\times} J_{\omega}, \qquad J_{\omega,T} = J_{\omega}
```

and, rotated into the tibia axes (`jacobian_tibia`),

```math
J_T =
\begin{bmatrix}
R_{BT}^{\top} & 0 \\
0 & R_{BT}^{\top}
\end{bmatrix}
\begin{bmatrix}
J_{v,T} \\
J_{\omega,T}
\end{bmatrix}.
```
- the joint torques that realize a robot-on-tibia wrench $`w`$ expressed in $`T`$ about the tibia origin:

```math
\tau_{\text{task}}(q) = J_T(q)^{\top} w
```

(`torque_for_wrench`). This is the torque required for the task wrench only; gravity, inertia and friction are excluded, as the source states. A measured environment-on-robot wrench has the opposite sign and must be converted before use.

## 4.6 Capability measure

For a given configuration, the optimizer asks how large a multiple of the required wrench the joints can produce. [`wrench_margin.py`](../optimizer/wrench_margin.py) answers this for a torque vector $`a = J_T^{\top} w_{\text{req}}`$ (torque per unit requirement), lower and upper joint torque bounds $`\ell, u`$, and an optional torque bias $`b`$. It finds the scalar load factor $`\lambda \ge 0`$ such that

```math
\ell  \le  b + \lambda a  \le  u \quad \text{(componentwise)}
```

For each joint with $`a_i \neq 0`$ the admissible $`\lambda`$ is the interval between $`(\ell_i - b_i)/a_i`$ and $`(u_i - b_i)/a_i`$; for $`a_i = 0`$ the bias alone must lie within the bounds. The feasible set is the intersection of these intervals with $`[0,\infty)`$, giving $`\lambda_{\min}`$ and $`\lambda_{\max}`$. With zero bias and a requirement $`w_{\text{req}}`$ equal to the task wrench, $`\lambda_{\max} \ge 1`$ means the nominal requirement lies within the torque bounds. The bounds themselves belong to the configuration of Chapter 6.

`checked_margin` solves the problem twice with independent methods, the closed-form interval intersection above (`interval_margin`) and two linear programs for $`\lambda_{\min}`$ and $`\lambda_{\max}`$ (`lp_margin`, via SciPy), and raises an error if status or endpoints disagree. It returns the status (`finite`, `unbounded`, `infeasible`), the endpoints, flags for bias and requirement feasibility, and the joints and bounds that limit $`\lambda_{\max}`$. If the bias itself is infeasible, the result notes that $`\lambda_{\min}`$ and the direct feasibility flag must be used rather than $`\lambda_{\max}\ge 1`$ alone.

## 4.7 Collision model

[`TibiaCollisionChecker`](../optimizer/tibia_collision.py) tests the robot's collision geometry from the URDF against the tibia cylinder. The cylinder is placed at

```math
X_{BS} = X_{BE}(q) A X_{TS}
```

where $`X_{TS}`$ maps cylinder coordinates into the tibia frame (cylinder axis to $`+x_T`$, centre at $`x_T = 0.31/2`$ m). For every robot geometry the checker computes contact and distance using Coal. For non-interface geometry, contact or distance below the requested clearance is a violation. One geometry named in `physical_model.json` (`lbr_link_7_0`, the collision mesh of the last link, called the interface geometry) is tested against the clearance reduced by an allowance of 0.1 mm, which the manual describes as part of the collision policy rather than a safety clearance ([Manual §6.2](PIPELINE_MANUAL.md#manual-section-6-topic-2)).

`check_path` applies this to a saved joint path. It checks every saved node and, if a maximum joint step is given, additional points obtained by linear interpolation in joint space so that no joint moves more than that step between checked points. It reports whether all samples passed, the minimum distance and the worst and first violating samples. The module can also be run on a saved path file. Its scope statement reads "sampled robot URDF geometry versus attached tibia cylinder only". Importing the module requires the ROS workspace to be sourced, because the mesh package location is resolved from `AMENT_PREFIX_PATH` ([Manual §2](PIPELINE_MANUAL.md#manual-section-2)).

## 4.8 Fixed workspace

[`workspace.py`](../optimizer/workspace.py) defines `FixedWorkspace`, an immutable record of an explicit fixed placement $`X_{BG}`$ of the OpenSim ground in the robot base frame, together with a mandatory description and a provenance label (`synthetic`, `simulation` or `measured`). Its helper `checked_transform` is also used by the task map.

## 4.9 Design rationale

- **One convention everywhere.** All transforms follow $`p_A = X_{AC}p_C`$ and the modules in this chapter state which frame and reference point their vectors use, because twists and wrenches are only meaningful with both.
- **Audited robot model.** The robot kinematics refuse an unreviewed URDF, so results are tied to one model.
- **Two solvers for the capability measure.** The closed-form and LP solutions cross-check each other; a disagreement stops the run instead of producing a plausible but wrong score.
- **Discrete attachments.** Nine fixed candidates replace a continuous orientation search; none is treated as preferred.

## 4.10 Scope and limitations

The tibia is a cylinder and the attachments are simplified mounting points, not patient anatomy. Capability uses a nominal torque budget and the task wrench only; gravity, inertia and friction are excluded. The collision model contains only the robot links and the tibia cylinder, evaluated at sampled configurations. It does not include self-collision, the patient or the environment, and it does not establish continuous collision freedom.

# 5. Placement generation and screening

## 5.1 Role in the pipeline

Given a task envelope (Chapter 3), the optimizer must propose candidate designs, each a robot-base placement $`X_{BF}`$ together with one of the nine attachments of Chapter 4, and decide which of them deserve a full evaluation. The campaign separates candidate construction, geometric screening and validation of the evaluation inputs:

| Script | Question it answers | What it does not establish |
|---|---|---|
| [`generate_global_placements.py`](../optimizer/generate_global_placements.py) | Which placements and attachments are worth testing at all? | any inverse-kinematics solution |
| [`screen_joint_proposals.py`](../optimizer/screen_joint_proposals.py) | Can the robot reach a few representative task poses? | a connected motion between them |
| [`promote_screened_designs.py`](../optimizer/promote_screened_designs.py) | Is the screen complete and consistent, so that evaluation can start from it? | a ranking or a winner |

Whole-task evaluation adds connected-motion and fine-grid checks that the pointwise screen does not perform. In the campaign configuration it plans along the task with a 2 s stride, samples edges every 0.1 s, and uses 12 starting points and up to 5 tracks per design, whereas the screen solves a single pose per attempt, at 19 poses, with 4 starting points and a 15 s budget per design ([Manual §8.3](PIPELINE_MANUAL.md#manual-section-8-topic-3)). Removing designs that already fail at key poses therefore reduces the work of the later stage, and each stage records exactly what it does not establish. All three scripts are run from `optimizer/` and are invoked by the campaign orchestrator ([`run_task_campaign.py`](../optimizer/run_task_campaign.py), Chapter 8).

*Source files:* [`placement_domain.py`](../optimizer/placement_domain.py), [`placement_domain.json`](../optimizer/configs/placement_domain.json), and the three scripts above.

## 5.2 Placement domain

The placement domain restricts where the origin of the femur reference frame $`F`$ may lie in the robot base frame `lbr_link_0`. It is a cross: a central square plate of side 0.30 m around the base, which is excluded, and four rectangular arms, `+X`, `-X`, `+Y` and `-Y`, each 0.30 m wide and extending 0.60 m beyond an edge of the plate. For the shipped configuration the `+X` arm covers $`0.15 < x \le 0.75`$ m and $`|y| \le 0.15`$ m, and the height satisfies $`0 < z \le 1.40`$ m. The shape and dimensions follow the mounting space of the laboratory in which the mechanical knee can be built. Boundaries are half-open, so the arms do not overlap and the plate remains excluded. With 35 placements per arm the pool holds $`4 \times 35 = 140`$ placements and, with nine attachments each, 1260 designs ([Manual §6.4](PIPELINE_MANUAL.md#manual-section-6-topic-4)).

The domain constrains the position of the femur origin only. The orientation of the placement is not constrained, and the domain is not a reachability, collision or connected-path guarantee. `PlacementDomain` validates the configuration, builds the arm rectangles, answers `contains` and `arm_of` queries, and records the SHA-256 of its configuration file together with the full geometry in the metadata written to the proposal pool. A campaign can therefore state exactly which region it searched.

<p align="center">
  <img src="figures/robot_scene.png" width="480" alt="Placement domain around the robot base">
</p>

*Figure 5.1. Placement domain and robot ([Manual §7.2](PIPELINE_MANUAL.md#manual-section-7-topic-2)).*

## 5.3 Robot-informed placement generation

`generate_global_placements.py` does not sample placements directly in the domain. It samples a robot configuration and derives the placement from it. A joint vector $`q_0`$ is drawn inside the joint range reduced by a 5° reserve at each limit, away from the extreme 5% at either end of that reduced range. The reserve expresses that a good placement should not require the arm to approach a joint limit; the same reserve is used in the later stages and is not cumulative ([Manual §16](PIPELINE_MANUAL.md#manual-section-16)). With the axial in-line attachment $`A_{\text{ref}}`$ as a fixed reference, the placement is

```math
X_{BF} = X_{BE}(q_0) A_{\text{ref}} X_{FT}(t_0)^{-1}
```

so that the kinematic loop of Chapter 4 closes exactly at $`q_0`$ for the reference attachment at the initial task time $`t_0`$. Two consequences follow from the code. First, every accepted placement comes with one configuration $`q_0`$ that reaches the first task pose; the generator stores it, and the screener later uses it as one of its starting points. Second, the reference attachment only parameterizes the sampling and has no preferred status. The resulting placements follow from the kinematics of the robot and the domain, not from a uniform grid over the domain.

Because $`X_{BT} = X_{BF}X_{FT}`$ does not depend on the attachment, the nine designs of a placement hold the tibia in exactly the same pose and differ only in where the end effector is attached. This makes the nine designs of one placement directly comparable.

A sampled placement is rejected if

- its origin lies outside the domain or in a disabled arm,
- the quota of its arm is already filled, or
- it fails the outer-reach test below for any of the nine attachments.

Sampling continues until every enabled arm holds `placements_per_arm` placements, or an attempt budget (default 100 000) runs out, in which case the script stops with an error. Equal quotas per arm and nine attachments per placement are not only generator behavior: the campaign orchestrator checks both and refuses a pool in which they do not hold. The sampling is seeded (`--rng-seed`).

**Outer-reach test.** For each task time, the end-effector origin required by a design is the translation of $`X_{BF}X_{FT}(t)X_{TE}`$. It cannot be farther from the base origin than the sum of the link offsets of the robot, plus the position tolerance allowed at that time:

```math
\lVert p^{\star}_{BE}(t)\rVert  \le  r_{\max} + \epsilon_p(t) \quad \forall t, \qquad
r_{\max} = \sum_{i} \lVert o_i \rVert
```

where $`o_i`$ are the translation offsets of the URDF joints on the chain from the base to the end effector (their sum is about 1.34 m for the Med 14 URDF) and $`\epsilon_p(t)`$ is the position tolerance of the envelope (Chapter 3). The bound follows from the triangle inequality, is necessary only, and needs no inverse kinematics; it discards placements that no joint configuration could serve before any solver runs.

The pool is written to `proposals.json` (schema `joint_proposal_pool_v3`) with the placements, the attachment transforms $`A`$ and $`X_{TE}`$, the constructing configuration $`q_0`$, the rejection counts and the hashes of the envelope and the URDF. Each design carries the status `structural_outer_reach_pass_NOT_IK`, which states in the data itself that no inverse kinematics has been solved. Designs are named `placement_<arm>_<nnn>__<attachment_id>`.

## 5.4 Pointwise inverse-kinematics screening

`screen_joint_proposals.py` tests, for every design, whether the robot can reach a small set of representative task poses, each design independently.

**Selected poses.** The poses are those at the start of the task, at every phase boundary, and at the midpoint of every transfer; identical poses are merged and the smaller tolerance is kept. Applied to the shipped schedules this gives 19 distinct poses: the neutral pose and the two peak poses at each of the five stations, and one midpoint per transfer. The number actually used is recorded as `screen_pose_count` in the screening summary. These poses contain the extreme excursions of the task and its transitions between stations, so a design that cannot reach them cannot perform the task.

**Inverse kinematics.** For a pose at time $`t`$ the target is $`X^{\star}_{BE} = X_{BF} X_{FT}(t) X_{TE}`$ with $`X_{TE} = A^{-1}`$. The solver minimizes, with SciPy's bounded least squares, the residual

```math
r(q) = \begin{bmatrix} \bigl(p_{BE}(q) - p^{\star}\bigr)/(0.1\ \text{m}) \\
 \mathrm{Log} \bigl(R^{\star\top} R_{BE}(q)\bigr) \end{bmatrix},
\qquad q \in [\ell + 5^{\circ},  h - 5^{\circ}]
```

where $`\ell, h`$ are the joint limits. Scaling the position error by 0.1 m puts the two parts on a comparable scale. A pose counts as solved when the position error is at most $`\epsilon_p(t)`$ and the rotation angle at most $`\epsilon_R(t)`$, the tracking tolerances stored in the envelope; the screen therefore uses the same tolerances that define acceptable tracking of the task. The 5° bound on the joints keeps every screened solution at least 5° inside the hard limits.

**Starting points and budget.** Each pose is attempted from several starting points: the previous pose solution, which provides a continuity-oriented starting guess but does not enforce continuity, the construction configuration $`q_0`$, and random points in the reduced joint range, up to `--seeds-per-pose` in total. The initial pose is solved first; if it fails, the remaining poses of that design are not attempted, so a design that fails at the start costs one pose instead of 19. A wall-clock budget per design (`--design-seconds`; campaigns use 15 s, [Manual §8.3](PIPELINE_MANUAL.md#manual-section-8-topic-3)) limits the search between solver calls. It does not forcibly interrupt a solver call already in progress.

| Result status | Meaning |
|---|---|
| `pointwise_screen_pass` | every selected pose was solved within tolerance |
| `initial_pose_no_solution` | the initial pose was not solved within the budget |
| `pointwise_no_solution_with_budget` | a later pose was not solved |
| `screen_budget_exhausted` | the time budget ended first |
| `error` | an exception occurred |

A failure is a budgeted search outcome, not a proof that no solution exists, and the status vocabulary keeps software errors apart from infeasibility: the campaign stops on `error` instead of counting it as a failed design. Each design is written to its own checkpoint file, so a screen is resumed by running the same command. A manifest records the hash of the proposal pool, the settings, and the hashes of the source files the screener depends on; a screen in an existing directory is refused if any of them changed, and a file lock prevents two screeners from sharing a directory. Together these ensure that all results in a screening directory come from one pool and one version of the code. The screener processes designs sequentially.

## 5.5 Promotion

`promote_screened_designs.py` verifies the provenance of the screen and writes the list of designs that go on to evaluation. The verification checks matching hashes of the pool, the envelope, the URDF and the screener's dependencies; a screen that covers exactly the designs of the pool; only expected result statuses; checkpoints that equal the summary; and full pose coverage for every pass.

The campaign orchestrator sets `--promote-count` to the total population size, which is at least the number of passing designs. Consequently, every screening pass is promoted. The orchestrator then checks that the promoted set equals the set of passes and, when a campaign is resumed, re-validates the existing promotion against the screen. Promotion is therefore a validation gate and a frozen hand-over: the expensive evaluation starts only from a manifest (`promoted.json`) that passes the implemented completeness and provenance checks, and no design that passed the screen is dropped.

## 5.6 Design decisions and their reasons

The following choices define the search policy; none is a claim of global optimality.

| Decision | What it achieves |
|---|---|
| Cross-shaped domain with a central exclusion plate | Matches the mounting space of the laboratory where the mechanical knee can be built |
| Constrain only the position of the femur origin, in an explicit domain | The searched region is recorded with its hash in every pool, so a result can be tied to the region it covers |
| Generate placements from sampled joint configurations | Each placement has a constructing configuration that reaches the first pose, reused as a solver starting point |
| 5° joint reserve in sampling and screening | A good placement should not need the arm to approach a joint limit; screened solutions stay at least 5° inside the limits |
| Equal quota per arm | All four arms are represented equally; the orchestrator rejects pools that deviate |
| Keep all nine attachments of a placement, or none | The nine designs share one tibia pose and are directly comparable |
| Necessary outer-reach test | Removes placements that no configuration could serve, without any solver |
| Screen 19 key poses, initial pose first | A design that fails at the start costs one pose; passes have solved all extremes and transitions of the task |
| Screen with the envelope's tolerances | The screen asks for the same accuracy the task requires |
| Hash every input and dependency, resume from checkpoints | Results cannot mix pools or code versions; long screens can be interrupted and resumed |
| Promote after provenance validation | Evaluation starts only from a verified, complete screen |

## 5.7 Scope and limitations

A screening pass does not imply a connected path between the screened poses, a feasible load capability, collision freedom or dynamic feasibility. A failure is a budgeted failure. The outer-reach bound is a necessary condition. The placement domain restricts position only, and the sampled placements are not uniformly distributed over it.

# 6. Whole-task evaluation and audit

## 6.1 Role in the pipeline

Screening (Chapter 5) tests a few poses of each design. Evaluation asks the real question: can the robot perform the whole task, as a connected motion, with the joint reserve, within the joint velocity limits, and with which load capability? It produces saved joint paths, and a separate audit re-checks them. The four scripts form a chain, each calling the next as a subprocess:

```text
promoted.json
  -> run_parallel_design_eval.py   (coordinator: up to --workers designs at the same time)
       -> run_joint_design_eval.py    (one design: attempt folder, checkpoint, timeout)
            -> evaluate_task_mounts.py    (the search for connected paths and their capability)
            -> audit_task_mount_run.py    (independent re-check of the saved paths)
```

The only task-specific input is the task envelope. According to its docstring the evaluator has no branches specific to a task name or coordinate, so the same code evaluates VV and IE. The outcome for each design is `audited_path_found` or `no_path_found_with_budget`; anything else (an error or a timeout) is not counted as a result and stops the campaign.

*Source files:* [`evaluate_task_mounts.py`](../optimizer/evaluate_task_mounts.py), [`audit_task_mount_run.py`](../optimizer/audit_task_mount_run.py), [`run_joint_design_eval.py`](../optimizer/run_joint_design_eval.py), [`run_parallel_design_eval.py`](../optimizer/run_parallel_design_eval.py), [`kuka_torque_joint_limits.json`](../optimizer/configs/kuka_torque_joint_limits.json).

## 6.2 Search for a connected path

`evaluate_task_mounts.py` receives one fixed placement $`X_{BF}`$, one or more attachments, the torque budget and the task envelope. For each attachment it searches for a joint path that tracks the required end-effector pose at every task time.

**Time grid.** The search works on the envelope's planning times (Chapter 3): a regular 2 s grid plus every phase boundary. For the shipped tasks this is 161 times. Between two consecutive planning times the joint configuration is interpolated linearly in time,

```math
q(v) = q_0 + (q_1 - q_0) \frac{v - t_0}{t_1 - t_0}, \qquad v \in [t_0, t_1]
```

**Joint bounds.** The joints are restricted to the limits reduced by the reserve $`\rho`$ (5°; the evaluator refuses a smaller value),

```math
\ell' = \ell + \rho, \qquad h' = h - \rho, \qquad m(q) = \min_j \min\bigl(q_j - \ell'_j,  h'_j - q_j\bigr)
```

where $`m(q)`$ is the room of a configuration beyond the reserve.

**Beam search.** The search keeps several candidate tracks at once.

1. At the first planning time, inverse kinematics is solved from 12 starting points (the middle of the reduced range and random points in it), using the same bounded least-squares problem and the same envelope tolerances as in the screen (Chapter 5), with the added requirement $`m(q) \ge 0`$. A solution becomes a new track only if it differs by more than 5° (largest joint difference) from the tracks already kept. This rejects near-duplicate initial postures; it does not prove that the retained configurations belong to disconnected inverse-kinematics branches. At most `max_tracks` (5) are kept, preferring those with the largest $`m`$.
2. For each following planning time, every track is extended: inverse kinematics is solved from the track's last configuration, and the step from the previous planning time is checked on a fine time grid (0.1 s). The step is accepted only if the tracking error stays within the envelope tolerances at every sample and the joint velocities respect the URDF velocity limits,

```math
\nu = \max_j \frac{|q_{1,j} - q_{0,j}|}{(t_1 - t_0) \dot q^{\max}_j}  \le  1
```

3. Each extended track carries the smallest room $`m`$ seen along it. The tracks are sorted by it and the best `max_tracks` are kept. If no track can be extended, the design fails at that time and the failure stage and time are recorded.

The evaluator therefore continues several separated initial solutions instead of committing to one posture. At later layers it attempts one continuation solve per surviving track, without generating new branches or replenishing failed tracks, and prefers the largest retained joint room. It is a bounded search: `no_path_found_with_budget` means that no path was found within these settings, not that none exists.

**Fine check.** A track that reaches the end is checked again on a 0.01 s grid between every pair of planning times; tracks that fail are discarded and counted. The surviving tracks are the saved paths of the design.

## 6.3 Load capability along a path

For every path the evaluator computes how much of the required load the joints can supply, at every task sample at which a load case is active. With $`w_c`$ the wrench of the active case (Chapter 3) about the tibia origin, the joint torques that realize it follow from Chapter 4,

```math
\tau = J_T(q)^{\top} w_c, \qquad
\lambda = \frac{1}{\max_j \left(\lvert \tau_j\rvert / \tau^{\max}_j\right)} = \min_{j: \lvert\tau_j\rvert>0} \frac{\tau^{\max}_j}{\lvert \tau_j\rvert}
```

where $`\tau^{\max}`$ is the torque budget. This $`\lambda`$ is the largest multiple of the required wrench that keeps every joint torque within its limit, which is the load-factor problem of Chapter 4 with symmetric bounds and zero bias. The two forms are equivalent, and the evaluator cross-checks the first capacity sample of each path against the two-solver `checked_margin` of Chapter 4. The budget is the file [`kuka_torque_joint_limits.json`](../optimizer/configs/kuka_torque_joint_limits.json): 200, 200, 176, 176, 110, 40 and 40 Nm for joints A1 to A7. These are nominal modeling limits with zero bias; they exclude gravity, inertia and friction and do not represent verified hardware capacity. The URDF declares 200 Nm for every joint; the budget equals that value for A1 and A2 and is lower for A3 to A7. Because of these omissions $`\lambda`$ is a relative figure of merit, not a physical margin (see [Section 7.7](#77-scope-and-limitations)).

Samples are grouped by station. Each path is summarized by

```math
\lambda_{\min} = \min_{g} \min_{t \in g} \lambda(t), \qquad
\bar\lambda = \frac{1}{|G|}\sum_{g \in G} \min_{t\in g}\lambda(t)
```

where $`g`$ runs over the station groups $`G`$ of the envelope: $`\lambda_{\min}`$ is the worst capability anywhere on the path and $`\bar\lambda`$ is the mean of the per-station worst values. The paths of a design are sorted lexicographically by $`\lambda_{\min}`$, then $`\bar\lambda`$, then the room beyond the reserve, all descending, and the first is the design's best path. This is the evaluator's internal lexicographic ordering, without an additional near-tie rule or a claim of global optimality. The final ranking (Chapter 7) is a separate step that rescores every audited, collision-accepted path with a time-weighted mean instead of $`\bar\lambda`$ and selects the best path of each design again.

Each path folder contains `whole_trajectory_path.npz` (planning times, joint path $`q`$, the attachment $`A`$, the placement $`X_{BF}`$), `report.json` (room beyond the reserve, tracking errors, velocity utilization, per-station capability, $`\lambda_{\min}`$, $`\bar\lambda`$), `capability.json` and `capability_cases.csv` (capability and limiting joint at each sample).

## 6.4 Independent audit

`audit_task_mount_run.py` re-checks every saved path of a design without solving any inverse kinematics. Its docstring says it recomputes tracking, bounds, rates, group capacity and the torque map independently, and that the model and envelope assumptions remain shared. It verifies that

- the saved attachment and placement are those of the design, and the recorded reserve and budget are those of the run;
- the path stays inside the reserved joint range and respects the velocity limits;
- the end-effector pose error stays within the envelope tolerances on a 0.01 s grid, using its own interpolation of the task pose rather than the evaluator's cached targets;
- the torque map $`\tau = J_T^{\top}w`$ agrees with a finite-difference Jacobian of the tibia pose (step $`10^{-6}`$) at the first, middle and last posture, to $`10^{-5}`$;
- the per-station capability recomputed from the saved path equals the stored value to $`10^{-6}`$.

The audit passes only if every path passes and the number of audited paths equals the number the evaluator reported. A design counts as `audited_path_found` only if the audit passes and covers the selected best path.

## 6.5 Per-design workers and the parallel coordinator

`run_joint_design_eval.py` runs the evaluator and the audit for one design inside an attempt folder, applies a time limit to each subprocess, and writes a checkpoint with the result and the best path. A retry creates a new attempt folder and keeps the old one.

`run_parallel_design_eval.py` reads the promotion manifest, writes one manifest per design, and runs up to `--workers` of these workers at the same time, each as a separate process (`--workers` is therefore the number of designs evaluated concurrently). The numerical libraries are limited to one thread per process, so parallelism comes only from the number of worker processes. The coordinator records for each worker whether it is running, finished or interrupted; on interruption it terminates the worker process groups, and on resume it re-validates every completed checkpoint against the current inputs, budget, placement, candidate, ranking and audit before accepting it. Designs whose workers were interrupted are re-run.

Both scripts freeze the hashes of their inputs and of the source files they depend on, together with the options, in a manifest and refuse to continue in the same directory if any of them changed; a lock prevents a second coordinator or worker from using the directory. The subprocess time limit is 1800 s in campaigns ([Manual §8.3](PIPELINE_MANUAL.md#manual-section-8-topic-3)).

## 6.6 Design decisions and their reasons

| Decision | What it achieves |
|---|---|
| Search on a 2 s grid with a fine check between nodes | The search runs over 161 time layers instead of the 641 saved samples, while tracking and velocity are still verified on 0.1 s and again on 0.01 s grids |
| Keep up to five tracks, distinct by 5° | The search is not tied to one inverse-kinematics branch; distinctness is the 5° criterion of [Manual §16](PIPELINE_MANUAL.md#manual-section-16) |
| Sort tracks by room beyond the reserve | Tracks that stay away from the joint limits are kept; room beyond the reserve is also the quantity the ranking guard of Chapter 7 tests |
| Internal ordering by minimum capability, mean station minimum, then room | The worst task sample decides first; this internal ordering is distinct from the final weighted ranking |
| Capability from a symmetric, zero-bias torque budget | Uses explicit nominal actuator bounds without dynamic or gravity bias |
| Separate audit script with its own interpolation and finite-difference check | A fault in the evaluator's targets or torque map can be caught by a second implementation; the shared model and envelope are stated as shared |
| One isolated worker per design | A failing or interrupted design does not affect the others; each has its own checkpoint |
| Single-threaded numerical libraries, parallel processes | Avoids nested numerical-library parallelism within each evaluation worker |
| Frozen hashes and re-validation on resume | Results cannot mix inputs or code versions |

## 6.7 Scope and limitations

The evaluation uses sampled, piecewise-linear joint paths and a zero-bias nominal torque budget. It does not include collisions (Chapter 7), dynamics, gravity or hardware capacity, and it makes no global-optimality claim. The audit shares the robot model and the task envelope with the evaluator. A path that passes the audit is a candidate path, not a validated execution.

# 7. Collision, ranking, eligibility and rescoring

## 7.1 Role in the pipeline

After evaluation, a design has one or more audited joint paths (Chapter 6). Two steps remain before a design can be selected: a collision check of the saved paths, and a ranking. A third use of the same ranking code lets the policy be changed without redoing any search.

```text
audited paths -> collision check (in the campaign orchestrator) -> collision_checks.json
              -> rescore_saved_designs.py (guarded ranking)     -> ranking_guarded/
                                                                  (also used standalone to compare policies)
```

The evaluator does not test collisions. The collision model of Chapter 4 is applied after the saved-path audit.

*Source files:* [`run_task_campaign.py`](../optimizer/run_task_campaign.py) (collision stage), [`tibia_collision.py`](../optimizer/tibia_collision.py), [`rescore_saved_designs.py`](../optimizer/rescore_saved_designs.py), [`scoring_weights.json`](../optimizer/configs/scoring_weights.json).

## 7.2 Collision filtering

For every audited path of every design, the orchestrator calls `check_path` of Chapter 4 with the saved joint path and attachment, a clearance of 0 m and a maximum joint step of 0.01 rad. A path passes only if no sampled configuration violates the check. The results are stored in `collision_checks.json` together with the policy used (checker hash, URDF hash, interface geometry and allowance, clearance, step). Each entry carries the hashes of its path and of its audit report, so a cached result is reused only if both are unchanged, and the stored policy must match the current one. A zero clearance rejects non-interface contact without imposing positive separation; the designated interface retains the allowance described in Chapter 4; [Manual §8.3](PIPELINE_MANUAL.md#manual-section-8-topic-3) states that this is not a safety margin for patient contact. If no path passes, the campaign ends with the status `complete_no_collision_accepted_paths`.

## 7.3 Score of a path

The ranker scores each audited, collision-accepted path from its saved data. It uses three quantities.

**Worst capability.** The smallest load factor $`\lambda`$ (Chapter 6) over the cases assigned to all loaded phases and their sampled endpoints. Both signs are assessed at a shared positive/negative phase boundary, so the global minimum includes the weaker case.

**Time-weighted mean capability.** The trapezoidal time average is formed separately within each loaded phase, using only the cases assigned to that phase. Unloaded transfers do not enter:

```math
\lambda_{\min} = \min_{p\in P}\min_{t\in\mathcal T_p}\lambda_{w,p}(t), \qquad
\bar\lambda = \frac{\sum_{p\in P}\mathrm{Trapz}_{\mathcal T_p} \left[\lambda_{w,p}\right]}{\sum_{p\in P}\lvert p\rvert}, \qquad
\lambda_{w,p}(t) = \min_{c\in C_p}\lambda_c(t)
```

where $`P`$ is the set of loaded phases, $`C_p`$ their assigned case indices, $`\mathcal T_p`$ the task samples within each phase including its endpoints, and $`\lvert p\rvert`$ the phase duration. A shared boundary contributes to each neighboring phase using that phase's cases; it is not replaced by a union-case minimum in both phase integrals. For the shipped tasks the loaded phases total 200 s of the 320 s. This $`\bar\lambda`$ is not the per-station mean that the evaluator stores as `mean_group_min_lambda`; the ranker retains it for comparison but does not use it in the score.

**Joint utility.** With $`e`$ the room to the joint limits beyond the 5° reserve (the smallest distance to a URDF limit over all joints and nodes, minus 5°),

```math
U(e) = 1 - \exp \left(- \ln(S) \frac{\max(0, e)}{c}\right)
```

where $`c`$ = `comfort_extra_room_deg` (10°) and $`S`$ = `utility_saturation` (1000). The utility rises from 0 at $`e = 0`$ to 1 − 1/S = 0.999 at $`e = c`$ and stays below 1; examples are $`U(2^\circ) = 0.749`$ and $`U(5^\circ) = 0.968`$. Beyond the comfort scale, more room adds almost nothing.

The score is a weighted sum with non-negative weights that sum to one,

```math
\text{score} = w_{\min} \frac{\lambda_{\min}}{\lambda_{\text{ref}}} + w_{\text{mean}} \frac{\bar\lambda}{\lambda_{\text{ref}}} + w_{\text{joint}} U(e)
```

with the configured weights $`(w_{\min}, w_{\text{mean}}, w_{\text{joint}}) = (0.6, 0.1, 0.3)`$. The normalization $`\lambda_{\text{ref}}`$ is read per task from the optional `lambda_ref` entry and is 1 when the entry is absent, as in the current configuration. The weights are ranking preferences, not physical properties ([Manual §6.5](PIPELINE_MANUAL.md#manual-section-6-topic-5)), and were set by tuning. Their order expresses a priority: the ability to supply the required load is the purpose of a design, and the weakest point of the task limits it, so the worst capability carries the largest weight and the mean a small one. Room to the joint limits is already protected by a hard rule, the 5° reserve and the 2° eligibility buffer of the next section, so the joint utility does not have to guard against limits. It expresses only a weaker preference, among eligible paths, for designs that stay farther from them. The decomposition of each score into its three weighted components is written to the table.

## 7.4 Eligibility and ranking

A path is eligible only if its extra room is at least the eligibility buffer, $`e \ge 2^\circ`$ by default (`--min-extra-deg`), which is about 7° from the hard joint limits in total. Eligibility is independent of the score: a high capability cannot compensate for too little joint room, and changing the weights cannot make an ineligible path eligible ([Manual §16](PIPELINE_MANUAL.md#manual-section-16)). The 10° comfort scale of the utility is a separate, soft quantity and is not added to the 2° buffer.

For each design the eligible path with the highest score is selected, ties being broken by the path string, and the designs are ordered by descending score and then by design identifier. If no path is eligible, the campaign ends with `complete_no_eligible_winner` and nothing can be exported ([Manual §9.4](PIPELINE_MANUAL.md#manual-section-9-topic-4)).

Before scoring, the ranker verifies that the inputs belong together: the task envelope, arrays and URDF hashes match those recorded by the evaluation; the collision report was produced with the current robot model and the current `tibia_collision.py`; the audit of each design is complete and covers exactly the paths on disk; the reserve is exactly 5° and a single torque budget is used; and the room, the minimum capability and the per-station capability recomputed from the saved files agree with the audited values.

## 7.5 Outputs and rescoring

The ranking directory contains

| File | Content |
|---|---|
| `path_scores.csv` | every scored collision-accepted path, with $`\lambda_{\min}`$, $`\bar\lambda`$, room, extra room, utility, the three weighted components, the score and the eligibility flag |
| `design_ranking.csv` | the best eligible path per design, with its rank |
| `collision_exclusions.csv` | paths rejected by the collision check |
| `ranking_manifest.json` | the weights, the eligibility buffer, the collision policy, the hashes of all inputs and of the ranker source, the counts and the ranking |

The same script is the standalone rescoring tool. It reads only saved results, so a different weight set can be applied to the same audited and collision-accepted paths without a new search, as described in [Manual §10](PIPELINE_MANUAL.md#manual-section-10). A comparison is controlled only if the envelope, the evaluations, the collision report and the eligibility buffer stay unchanged and only the three weights differ. The ranker refuses an existing output directory, so an earlier ranking cannot be overwritten.

## 7.6 Design decisions and their reasons

| Decision | What it achieves |
|---|---|
| Collision check after the audit | The collision model is applied only to paths that already tracked the task and respected the limits; the evaluator itself has no collision test |
| Check interpolated joint steps of at most 0.01 rad | Collisions between saved nodes are sampled, not only at the nodes |
| Cache keyed by path and audit hashes, policy stored | A cached result cannot be reused for a changed path, audit or policy |
| Mean over loaded phases only | Transfers carry no load requirement (Chapter 3), so they do not influence a capability score |
| Worst assigned case within each loaded phase | Capability is evaluated under that phase's loading requirement; both phases contribute at shared boundaries |
| Weights 0.6 / 0.1 / 0.3, set by tuning | Capability, and above all its worst point, has priority; joint room is already enforced by the reserve and the eligibility buffer, so it carries a smaller weight |
| Saturating joint utility | Bounded between 0 and 1, so additional room beyond the comfort scale adds almost nothing |
| Separate eligibility buffer of 2° beyond the 5° reserve | A minimum joint room is required regardless of the score |
| Provenance checks and write-once output | A ranking can always be traced to the exact inputs and policy that produced it |

## 7.7 Scope and limitations

Capability is an idealized, requirement-normalized torque-budget calculation, not a calibrated physical load margin. Large $`\lambda`$ values mean only that the modeled task-wrench torque occupies a small fraction of the selected nominal joint bounds. The calculation contains no gravity, inertia, friction, thermal or actuator-performance model. Those effects can change the available task torque and the identity of the limiting joint; their quantitative effect is not established by this optimizer.

A higher $`\lambda`$ is preferred for comparing designs under the same task and modeling assumptions. It indicates lower normalized task-torque demand, but does not establish a corresponding hardware safety factor or prove that the same ordering holds on the physical robot. Physical interpretation requires an appropriate actuator and bias-torque model or experimental calibration. The componentwise nominal condition $`\lambda\ge1`$ remains meaningful within the stated mathematical model, not as a standalone hardware acceptance criterion.

Eligibility addresses joint room, not load capacity: an eligible path can still have $`\lambda_{\min}<1`$. Collision acceptance is also separate and applies only to the robot/tibia samples checked. Neither the weighted ranking nor any one of these indicators establishes clinical suitability.


# 8. Campaign orchestration

## 8.1 Role in the pipeline

[`run_task_campaign.py`](../optimizer/run_task_campaign.py) runs the optimizer stages of Chapters 5 to 7 in sequence, from a task envelope and a configuration to a ranking, in one resumable process. It starts no simulation and commands no robot. It coordinates those stages under a recorded study identity and checks that its listed source files and inputs remain unchanged. It is run from `optimizer/`.

```text
01 generation   generate_global_placements.py   -> generation/proposals.json
02 screening    screen_joint_proposals.py       -> screening/
03 promotion    promote_screened_designs.py     -> promoted.json
04 evaluation   run_parallel_design_eval.py     -> evaluation/
05 collision    (inside the orchestrator)       -> collision_checks.json
06 ranking      rescore_saved_designs.py        -> ranking_guarded/
                                                -> campaign_summary.json
```

Stages 01 to 04 and 06 run as separate subprocesses; the collision stage runs inside the orchestrator itself. The detailed operation of each stage is in the chapters named above; this chapter covers what the orchestrator adds: the frozen identity of a campaign, the checks between stages, resumption and the final outcome.

*Source files:* [`run_task_campaign.py`](../optimizer/run_task_campaign.py). Operating instructions: [Manual §8](PIPELINE_MANUAL.md#manual-section-8).

## 8.2 Inputs and settings

The command line takes the campaign directory, the task envelope, the placement domain, the torque budget, the scoring weights, the number of placements per arm, the number of evaluation workers, the random seed, the screening starting points and time budget, the worker timeout, an option to retry failed evaluations, and an optional expected task duration as a sanity check. The number of designs follows from the catalogue and the domain:

```math
N_{\text{designs}} = n_{\text{arms}} \times n_{\text{attachments}} \times n_{\text{placements per arm}} = 4 \times 9 \times n
```

so $`n = 35`$ gives 1260 designs and $`n = 1`$ gives 36. The orchestrator's checks assume four arms and the nine-attachment catalogue ([Manual §8.1](PIPELINE_MANUAL.md#manual-section-8-topic-1)).

Several parameters are fixed inside the orchestrator and are not command-line options: the evaluation settings (5° reserve, 2 s planning stride, 0.1 s edge sampling, 0.01 s audit sampling, 12 starting points, 5 tracks, 200 function evaluations), the collision policy (0 m clearance, 0.01 rad joint step), the promotion rule (all screening passes) and the eligibility buffer (2°). They are written into the campaign manifest. The built-in defaults differ from the supplied VV/IE examples, so the manual's commands pass every input explicitly ([Manual §8.1](PIPELINE_MANUAL.md#manual-section-8-topic-1)).

The number of workers applies only to the evaluation stage. Generation and screening each run as a single process.

## 8.3 Stage by stage

**Preparation.** The task envelope is loaded and, if requested, its duration is compared with the expected value.

**Generation.** The generator is run only if `proposals.json` does not exist yet. An incomplete generation directory stops the campaign instead of being deleted. The orchestrator then checks that the pool holds exactly $`36n`$ unique designs, that every placement carries exactly the nine attachments, and that every arm holds exactly $`n`$ placements.

**Screening.** The screener is always invoked; it validates and resumes its own records (Chapter 5). The orchestrator then checks that every design has a result and stops on any software `error`, which must not be counted as infeasibility. If no design passes, the campaign ends with `complete_no_screen_passes`.

**Promotion.** The promotion script is run with a count equal to the number of designs, so every pass is promoted. If `promoted.json` already exists, its provenance is validated against the screen instead. In both cases the promoted set must equal the set of passes.

**Evaluation.** The parallel coordinator is run with the fixed evaluation settings. Afterwards the orchestrator checks that every promoted design has a job and that each job is `audited_path_found` or `no_path_found_with_budget`; any other status stops the campaign.

**Collision.** For every audited path, after verifying that the audit passed and covers exactly the paths on disk, the orchestrator runs the sampled collision check (Chapter 7) unless a cached result with matching path and audit hashes exists, and rewrites `collision_checks.json` after each path.

**Ranking.** If at least one path passed the collision check, the ranker is run; if a ranking already exists, its recorded hashes of the collision report, the weights and the ranker source must match. The campaign is `complete` if at least one design is ranked and `complete_no_eligible_winner` otherwise. If no path passed the collision check the status is `complete_no_collision_accepted_paths`.

## 8.4 Frozen identity, resumption and interruption

At the start the orchestrator hashes 24 files: the explicitly listed optimizer modules, the URDF, the envelope's `task.json` and arrays, the placement domain, the torque budget, the scoring weights, and the orchestrator itself. These hashes, together with all settings, are written to `campaign_manifest.json`. On a later start in the same directory the new configuration must equal the stored one exactly, otherwise the run stops with the instruction to use a new campaign directory. The hashes are also re-checked before and after every stage subprocess and at the end, so a source or input file changed while the campaign runs stops it with a message naming the file. Any change counts, including formatting, because only the bytes are compared ([Manual §8.6](PIPELINE_MANUAL.md#manual-section-8-topic-6)). A directory lock prevents a second campaign in the same directory.

Each subprocess stage writes a record in `stages/` with its exact command and status, and its output goes to a log in `logs/`; the numerical libraries are limited to one thread. The orchestrator writes its own JSON files (manifest, stage records, collision results, summary) to a temporary file and moves them into place, so an interrupted write does not leave a truncated file. A campaign is resumed by running the identical command again. Finished work is recognised from the stage outputs and validated rather than recomputed: generation is skipped when its pool exists, promotion is re-validated, screening and evaluation are invoked again and resume from their own checkpoints, collision results are reused from the cache, and an existing ranking is checked against its recorded hashes. On an interrupt the orchestrator signals the stage's process group (a graceful interrupt first, then a terminate after 30 s), marks the stage and the campaign as interrupted and exits with code 130. Any other exception writes the status `error` with its message and is re-raised.

## 8.5 Outcomes and files

| `campaign_summary.json` status | Meaning |
|---|---|
| `complete` | designs were ranked; proceed to review |
| `complete_no_screen_passes` | no design passed screening; later stages did not run |
| `complete_no_collision_accepted_paths` | no audited path was collision-accepted; this also covers evaluation producing no audited paths |
| `complete_no_eligible_winner` | collision-accepted paths exist but none met the eligibility rule |
| `interrupted` | the process was interrupted and can be resumed |
| `error` | an exception stopped the campaign; it is not evidence of infeasibility |

The summary also records the counts of candidate designs, screening passes, evaluation outcomes, audited paths, collision-accepted paths and ranked designs. The campaign directory holds the manifest, the event log `campaign.log`, the summary, the stage records and logs, and one output per stage as shown in the diagram of Section 8.1; the full listing is in [Manual §8.5](PIPELINE_MANUAL.md#manual-section-8-topic-5).

## 8.6 Design decisions and their reasons

| Decision | What it achieves |
|---|---|
| Hash the listed sources and inputs and record the settings | Checks study identity for the recorded dependency set; the manual forbids changing inputs during a campaign |
| Re-hash before and after each stage | A change during a long run is detected at the next stage boundary, not only at the start |
| One subprocess per stage with recorded command and log | The exact command of every stage can be recovered ([Manual §8.5](PIPELINE_MANUAL.md#manual-section-8-topic-5)) and a stage failure is isolated |
| Evaluation and collision settings fixed in the orchestrator | A campaign cannot be started with a policy that the ranker does not support (it requires exactly the 5° reserve); the manual says not to invent overrides |
| Separate `error` status and stops on software errors | A software fault is never recorded as an infeasible design ([Manual §8.4](PIPELINE_MANUAL.md#manual-section-8-topic-4)) |
| Population checks before screening | Incomplete or malformed pools are caught before the long stages |
| Promotion of all passes with validation | No design that passed screening is dropped, and evaluation starts from a verified manifest |
| Collision check in the orchestrator with a cache keyed by hashes | A resume repeats no collision check whose path, audit and policy are unchanged |
| Directory lock and write-then-move files | Two processes cannot share a campaign, and an interrupted write of the orchestrator's own files cannot be mistaken for a result |
| Incomplete generation directory is not deleted | Partial results are never discarded automatically ([Manual §8.6](PIPELINE_MANUAL.md#manual-section-8-topic-6)) |

## 8.7 Scope and limitations

The campaign establishes only what its stages establish: no connected motion without the evaluation, no collision freedom beyond the sampled check, and no hardware or clinical claim. Hash protection applies to the explicitly recorded dependency set, not to the entire workspace or software environment. The reviewers, exporter and execution scripts are outside the campaign hash set. An `error` or an `interrupted` outcome is an execution status, not a design result. A changed study requires a new campaign directory, and an old directory is kept as it is rather than rewritten.

# 9. Review and visualization

## 9.1 Role in the pipeline

The visualizers support two decisions: whether the configured task and geometry are ready for a search, and which ranked design should proceed to export. They render inputs and saved optimizer results rather than run a new search or measure controller performance. The three scripts share the task reader, attachment catalogue and robot model with the optimizer. The geometry visualizers also use `TibiaCollisionChecker` to load and position the robot meshes, but do not call its path-collision checks.

| Script | Role | Principal output |
|---|---|---|
| `visualize_task_envelope.py` | Inspect the required motion and signed load cases | Task timeline and tibia trajectory |
| `visualize_pre_optimizer_domain.py` | Inspect the search region and mounting geometry | Domain, robot and attachment views |
| `visualize_campaign_results.py` | Compare saved designs and identify a selection for export | Review atlas and `controller_test_manifest.json` |

*Source files:* [`visualize_task_envelope.py`](../optimizer/visualizers/visualize_task_envelope.py), [`visualize_pre_optimizer_domain.py`](../optimizer/visualizers/visualize_pre_optimizer_domain.py), [`visualize_campaign_results.py`](../optimizer/visualizers/visualize_campaign_results.py). Operating instructions: [Manual §7](PIPELINE_MANUAL.md#manual-section-7) and [§9](PIPELINE_MANUAL.md#manual-section-9).

## 9.2 Reviewing the inputs

`visualize_task_envelope.py` reads the task envelope and one attachment. It plots the knee coordinates and the force and moment components with the loaded phases and unloaded transfers distinguished, then draws the tibia-origin trajectory in the femur frame with representative coordinate frames. The attachment is an input because a load applied at the attachment origin must be referred to the tibia origin before plotting; for the supplied pure-moment tasks this conversion does not change the load. If coordinate arrays are unavailable, the first timeline panel displays tibia position instead.

`visualize_pre_optimizer_domain.py` draws the placement domain in three dimensions and in orthogonal projections, the robot collision meshes at a nominal posture, and the attachment catalogue on the simplified tibia. The default posture is the middle of the URDF joint ranges, not an optimized configuration. The domain and attachment views are separate: the script does not solve inverse kinematics to place a knee task in the domain.

Both tools write `checks.json` and a short `README.md` alongside the figures. These records identify the inputs and explain the scope of the views. This makes visual review reproducible without presenting successful rendering as a feasibility test. The existing timeline, attachment and domain figures used in Chapters 3–5 come from this input-review stage.

## 9.3 Reviewing a completed campaign

The campaign reviewer starts in `load_campaign`, which combines proposals, screening outcomes, evaluation outcomes, collision results and ranking tables. It accepts only the campaign status `complete` and checks the task, URDF and collision-report hashes against the ranking manifest. For each of the top-ranked designs requested by `--top`, it verifies the selected trajectory hash and loads its joint path, placement and attachment. Output must be written to a new directory outside the campaign, keeping the evidence being reviewed unchanged.

The atlas brings together three complementary views: search coverage and rejection stages; capability, joint room and score trade-offs; and reconstructed geometry and motion for the selected designs. Design counts and path counts are kept separate, because one design can have several saved paths. `render_scene` positions the robot meshes and tibia using forward kinematics, while the requested poses come independently from the task envelope and placement. Despite labels such as “actual” in the rendering code, these are reconstructed optimizer configurations, not robot measurements. Likewise, the plotted pose errors compare saved-node forward kinematics with the requested task; they are not recorded controller tracking errors.

Optional GIFs interpolate the saved joints linearly and use fixed whole-robot bounds and several camera views. They help inspect the geometry without changing the path or its acceptance. The ranking-sensitivity comparison recomputes scores from the same eligible paths under alternative weights, reselects the best path within each design, and leaves the original campaign ranking unchanged. It is a review calculation, not a replacement ranking for export.

## 9.4 Hand-over to export

After constructing the selected trajectory reviews, the script writes `controller_test_manifest.json` and a CSV equivalent. Each entry identifies a reviewed rank, design, attachment, selected path, trajectory hash and independent audit, together with the saved score, capability and joint-room summaries. Thus the manifest links the human-facing atlas to an exact saved trajectory rather than only to a design name.

Only the reviewed entries are included. The exporter therefore selects a rank from this manifest, not an arbitrary row of the campaign ranking. The field named `controller_ready_ee_reference` points to the optimizer's `whole_trajectory_path.npz`; it is not yet the dense Cartesian reference used for replay. Building that reference is the exporter's job (Chapter 10).

## 9.5 Scope and design rationale

Reusing the optimizer's models avoids a separate set of geometric conventions for display. Separating configuration review from campaign review also separates an input description from evidence that a search found paths. Hash checks preserve the identity of the reviewed selection, while the manifest carries that identity into export.

The visualizers do not establish measured tracking, physical load capacity or clinical suitability. Their reconstructed motions retain the assumptions of the saved paths, and loading collision meshes for rendering is not a new collision certification. The review stage makes a result inspectable; it does not strengthen the guarantees of the underlying evaluation.

# 10. Plan export

## 10.1 Role in the pipeline

[`export_selected_knee_plan.py`](../scripts/export_selected_knee_plan.py) converts one reviewed optimizer selection into a plan bundle for the execution layer. It reads a completed campaign and the reviewer-produced `controller_test_manifest.json`, selects the requested rank, checks the trajectory and campaign inputs, and creates a dense Cartesian reference. It does not run a new path search, modify the campaign or communicate with a controller.

This separates choosing a design from executing it. The optimizer supplies a placement, an attachment and a saved joint path; export packages that selection with the task reference, starting posture and supporting evidence so that the runner receives an explicit plan rather than reconstructing a selection from campaign directories.

*Source file:* [`scripts/export_selected_knee_plan.py`](../scripts/export_selected_knee_plan.py), principally `main`, with `find_inputs_json` locating the evaluation record and `copy_verified` copying bundle evidence. Operating instructions: [Manual §11](PIPELINE_MANUAL.md#manual-section-11).

## 10.2 Selection and consistency checks

The requested rank must exist in the review manifest. The selected directory must contain `whole_trajectory_path.npz`, and the file's SHA-256 must equal the review entry's trajectory hash. The supplied campaign must have status `complete`. Its task metadata and arrays, torque budget, scoring policy and URDF are checked against the hashes stored in `campaign_manifest.json`.

The exporter then locates `inputs.json` above the selected path and finds the candidate matching the reviewed design identifier. The attachment and femur placement in the trajectory must agree with those evaluation inputs, and the joint path must span the envelope's start and end times. These checks preserve the chosen geometry and task instead of silently exporting a similar-looking design from different inputs.

The first saved joint configuration becomes `q_start`. Forward kinematics at that configuration must agree with the required initial end-effector pose within the envelope's start tolerances. The starting posture therefore need not reproduce the required pose exactly: it must meet the same task tolerance used during evaluation. This check is performed before the export directory is created.

## 10.3 Constructing the Cartesian reference

The exporter's main geometric operation is the same frame composition used by the evaluator:

```math
X_{BT}(t)=X_{BF} X_{FT}(t), \qquad
X_{BE}(t)=X_{BF} X_{FT}(t) A^{-1}.
```

Here $`X_{BF}`$ is the selected fixed femur placement, $`X_{FT}(t)`$ is the envelope's interpolated tibia pose, and $`A=X_{ET}`$ is the selected rigid attachment. `TaskEnvelope.pose_at` supplies linear position interpolation and rotation Slerp (Chapter 3); `required_ee` applies the second equation. The exporter samples these poses at `--rate`, 50 Hz by default, and includes the final task time. The result is an absolute reference in `lbr_link_0`, not a motion to be re-anchored to the robot's current pose.

Crucially, the Cartesian reference is generated from the intended knee task, not from forward kinematics along the approximate optimizer joint path. The latter is retained separately for initialization and posture comparison. Its segment velocities are also saved:

```math
\dot q_k=\frac{q_{k+1}-q_k}{t_{k+1}-t_k}.
```

They describe the piecewise-linear optimizer path; computing them does not create a new joint-trajectory command. Likewise, the export rate is the sampling rate of the Cartesian reference, not the controller-loop frequency.

## 10.4 Bundle contents and provenance

The destination must be a new directory outside the campaign. The exporter copies the task envelope, budget, scoring policy, robot URDF and selected-path evidence, records hashes of the copied files, and writes the generated reference and its hash. The selected trajectory copy is additionally checked against its already-verified source hash.

| Item | Role |
|---|---|
| `plan.json` | Selection identity, frame conventions, starting joints, duration, reference rate and recorded hashes |
| `reference.npz` | Dense EE and tibia poses; original joint path and times; attachment and placement transforms; required and FK-derived start poses |
| `task/`, `models/`, `budget.json`, `score_policy.json` | Copies of the task and model assumptions used by the selection |
| `provenance/` | Campaign and reviewer records, evaluation inputs, independent audit and selected-path reports and arrays |
| `validation_report.json` | Export consistency checks and initial FK errors |
| `README.md` | Bundle description and baseline replay instructions |

The copied evidence explains where the plan came from, while `reference.npz` gives the runner the arrays needed for replay without re-running optimization. The original directories remain unchanged. Some provenance fields retain absolute source paths, so a bundle containing copied evidence should not be confused with a complete relocation of all campaign records.

`plan.json` also includes an `execution` block with baseline durations, an NS-off setting and intended primary gains. These are metadata written by the exporter, not commands applied to a live controller. The effective execution profile is a separate responsibility of the runner and controller (Chapters 11–12).

## 10.5 Validation and limits

Successful export writes a lowercase `pass` status after checking the selection hash, campaign-input identities, geometry agreement, duration coverage and initial-pose tolerance. The report also records whether the attachment and its inverse compose to identity and whether the first dense reference equals the required start pose. The required and FK-derived start poses are retained separately, making the remaining initialization error visible.

This is packaging and consistency validation, not another whole-path audit or a controller tracking test. The exporter copies the audit evidence but does not rerun the audit or collision checker, and it does not independently reconstruct the campaign ranking to prove the supplied reviewer selection's rank. The standard workflow therefore keeps the reviewer manifest associated with its original campaign. Exporting the task at a denser sampling rate does not remove the underlying model assumptions or establish dynamic feasibility, continuous collision freedom, physical load capacity or safety.

# 11. Execution layer

## 11.1 Role in the pipeline

The execution layer turns an exported plan into a recorded replay. Joint impedance control (JIC) brings the robot to the selected start posture; Cartesian impedance control (CIC) then follows the absolute end-effector reference. The Python runner coordinates these stages through ROS actions, services and topics. It does not compute the controller's torque law, which belongs to Chapter 12.

```text
exported plan -> verify reference identity -> show target and authorize JIC
              -> initialize and check measured settling
              -> authorize CIC -> apply profile -> check static start
              -> publish pose/twist reference and record feedback
              -> zero twist and final hold -> replay report
```

The main class, `SelectedPlanRunner`, owns the ROS interfaces and visualization state. `load_plan` verifies and loads the reference, `main` sequences the execution, and `integration.initialization.initialize` handles JIC motion and measured settling. This separation keeps initialization evidence distinct from the later Cartesian replay.

*Source files:* [`run_selected_plan.py`](../scripts/run_selected_plan.py), [`initialization.py`](../integration/initialization.py), [`run_recording.py`](../integration/run_recording.py), [`view_homing_target.py`](../scripts/view_homing_target.py). Operating procedure: [Manual §12](PIPELINE_MANUAL.md#manual-section-12).

## 11.2 Preparing and authorizing the run

`load_plan` requires `plan.json` and `reference.npz`, verifies the reference hash recorded by the exporter, and loads the arrays without pickle. The runner reads the selected initial joints, attachment, dense Cartesian poses and original optimizer joint path. It loads the repository's audited robot model for forward kinematics and the copied task envelope for phase labels. A requested replay duration cannot exceed the plan duration; initialization-only can run without a replay duration.

The runner queries the controller manager, deactivates a previously active CIC and activates JIC if necessary, then checks the resulting states. It displays the design, current joints and target joints, clears the previous task markers and shows the target start posture. Operator confirmation is required before JIC motion, and a second confirmation is required before CIC activation and task replay. These prompts separate the two authorizations, but do not imply that no controller-state changes have occurred before the first prompt.

## 11.3 JIC initialization and measured settling

The runner applies its JIC profile through ROS parameter services, then calls `initialize`. The helper switches to JIC, sends a `JointTrajectoryExecution` goal containing the target joint positions and requested per-joint speeds, and waits for the action response. Its action timeout is scaled to the largest requested joint displacement divided by the requested speed, with an additional margin and floor, rather than using one fixed timeout for every starting posture.

An action result alone is not sufficient. After it returns, the helper requires fresh joint-state observations to remain within both position-error and velocity thresholds for a continuous settling interval. It orders joints by name, rejects non-finite observations, skips repeated timestamps, rejects backward time and resets the interval after a large sample gap. Settling is measured over joint-message time, with a separate wall-clock deadline so missing or stalled observations cannot cause an indefinite wait.

Initialization passes only when the action reports success and measured settling passes. The helper writes `initialization.csv` and `initialization_result.json`, including failed attempts. With `--initialize-only`, the runner exits here without activating CIC. This establishes arrival at the start posture under the implemented checks, not Cartesian tracking of the task or clearance during the homing motion.

## 11.4 Execution profiles and static start

The runner explicitly requests controller settings; it does not obtain them by reading the exported plan's `execution` block or by assuming the YAML defaults are the effective values.

| Setting | Runner request |
|---|---|
| JIC stiffness / damping ratio | 300 Nm/rad / 0.7 |
| JIC separate-joint mode / reference speed | Off / 0.05 rad/s |
| CIC translational / rotational stiffness | 3000 N/m / 150 Nm/rad |
| CIC translational / rotational damping ratios | 1.0 / 1.0 |
| Null-space profile | Disabled; objective weights and damping zero |

These are the documented runner's baseline requests, not a statement about every capability of the controller. The null-space implementation is described separately in Chapter 12; enabled-NS tuning and performance are not established by this baseline.

After the second authorization, the runner requests the JIC-to-CIC switch, applies the CIC profile and publishes the first Cartesian pose with zero twist. During a two-second static-start interval, it checks fresh CIC pose feedback against the initial reference (20 mm position and 5° orientation limits). This tests the starting Cartesian alignment after joint-space initialization without shifting the task origin to hide an offset. A full replay, like a short replay, starts again at the plan's initial posture.

## 11.5 Reference publication and time

Task progress is elapsed time on the ROS node's clock. At each iteration the runner selects a dense reference sample using the requested publication rate, rather than searching the exported time array:

```math
t_{\mathrm{task}}=\min(t_{\mathrm{node}}-t_{\mathrm{start}},T_{\mathrm{requested}}), \qquad
k=\mathrm{clip} \left(\mathrm{round}(t_{\mathrm{task}}f), 0, N-1\right).
```

Here $`f`$ is `--rate`, $`N`$ is the number of dense poses and $`k`$ the selected index. Consequently, the publication rate must match the export sampling rate: changing `--rate` alone changes which reference pose is selected at a given task time and is not a supported time-scaling method.

The pose and a finite-difference twist are published in `lbr_link_0`. Using the neighbouring samples $`a=\max(0,k-1)`$ and $`b=\min(N-1,k+1)`$, the twist for a positive interval is

```math
v_k=\frac{p_b-p_a}{t_b-t_a}, \qquad
\omega_k=\frac{\mathrm{Log}(R_bR_a^{\top})}{t_b-t_a}.
```

The rotation difference gives angular velocity in base axes, consistent with the published twist frame. The first sample uses zero twist. The saved optimizer joint path is interpolated only for a posture comparison in the log; CIC is not sent those joint positions as a trajectory command.

Replay uses the node clock through `get_clock()`. The script does not explicitly enable `use_sim_time`, so Gazebo-time operation must not be assumed solely because the simulation clock is published. Message timestamps, the node clock and wall-clock sleeps have distinct roles and must not be treated as interchangeable. Waiting for feedback and writing logs also take time, so the publication loop and CSV need not produce one observation for every exported sample.

## 11.6 Observations, visualization and records

During replay the runner receives the CIC end-effector pose, fresh joint states, commanded joint torques and secondary torques. It reconstructs the tibia pose in the CSV from measured joints:

```math
X_{BT}^{\mathrm{logged}}=\mathrm{FK}(q_{\mathrm{measured}}) A.
```

The RViz tibia, in contrast, is constructed from the received CIC end-effector pose and the same attachment. The two reconstructions need not coincide: their pose sources differ, and each CSV row is assembled sequentially rather than from synchronized telemetry. This distinction matters when interpreting tibia error in Chapter 13.

The live display shows the target start skeleton, required trajectories, measured trails, reference and measured frames, the femur placement and a simplified tibia with rotation indicators. `view_homing_target.py` also provides a standalone read-only target viewer; the runner uses its `load_robot_module` helper but implements its own marker publishing.

Each invocation creates a new folder under `runs/selected_plan/`, containing a run manifest and chronological events, initialization evidence and, for replay attempts, `knee_task_baseline_log.csv` and `baseline_report.json`. The runner creates these records itself. In this workflow `integration/run_recording.py` contributes the JSON-writing helper used by initialization, not the runner's run-directory creation or finalization sequence.

The CSV records task time, phase, published references, feedback poses, joints, optimizer posture comparison, joint room, torque components and diagnostic flags. Its field `reference_age_s` is time since receipt of the CIC pose feedback, not the age of the reference command inside the controller. The recorded controller profiles are declared settings rather than a complete live-parameter snapshot. The run manifest's plan-directory field also does not preserve the actual export directory correctly, so analysis must be supplied with the exact plan used rather than infer it from that field.

## 11.7 Completion, guards and limits

The replay logs flags for excessive position error, stale feedback age and non-finite torque signals. These flags do not all stop execution. Sustained EE position error above 80 mm for two seconds on the node clock raises an exception; the other listed flags are diagnostic. The thresholds are software guards, not clinical acceptance limits, and the optimizer's joint reserve is not enforced as an automatic execution abort in this loop.

On the normal completion path the runner publishes zero twist, waits through a final two-second hold and records replay completion. An ordinary exception records failure; final cleanup destroys the node and shuts ROS down. It does not guarantee controller deactivation or a safe hold after an error or keyboard interruption, and stopping publication is not equivalent to stopping the controller. These procedures describe Gazebo baseline execution, not a hardware stop strategy.

The execution layer deliberately preserves the distinction between reference identity, successful initialization, replay completion and measured tracking quality. None implies the next: the run still requires the offline analysis of Chapter 13 before a performance claim can be made.

# 12. Controller package

## 12.1 Architecture and lifecycle

The ROS package `lbr_impedance_control` provides two torque-commanding `ros2_control` plugins: `JointImpedanceController` for joint-space positioning and `CartesianImpedanceController` for end-effector impedance and null-space objectives. They share a lifecycle: declare parameters in `on_init`, establish parameters and ROS interfaces in `on_configure`, claim interfaces and initialize references in `on_activate`, and compute effort commands in `update`. The headers define the controller state and buffered reference structures; the C++ sources implement the laws and action servers.

Activation initializes the reference from the current measured posture or pose, avoiding a jump to a previously configured target. In simulation the controllers command effort; the non-simulation branch additionally writes measured joint positions to the position-command interfaces. The latter is an implementation provision, not validation of hardware use. CIC obtains forward kinematics and the geometric Jacobian from a KDL chain built from the live `robot_description`, rather than importing the optimizer's Pinocchio adapter.

*Source files:* [`joint_impedance_controller.cpp`](../controller/src/joint_impedance_controller.cpp), [`cartesian_impedance_controller.cpp`](../controller/src/cartesian_impedance_controller.cpp), their [JIC](../controller/include/lbr_impedance_control/joint_impedance_controller.hpp) and [CIC](../controller/include/lbr_impedance_control/cartesian_impedance_controller.hpp) headers, and [`pseudo_inversion.hpp`](../controller/include/lbr_impedance_control/pseudo_inversion.hpp).

## 12.2 Joint impedance and homing

For each joint, JIC applies a spring toward the desired position and damping on measured velocity:

```math
\tau_i=K_i(q_{d,i}-q_i)-D_i\dot q_i,
```

followed by componentwise effort limiting. Stiffness and damping settings can be common to all joints or specified separately. The numerical damping rule is $`D_i=2\zeta_i\sqrt{K_i}`$: no joint inertia enters this gain calculation, so the parameter called a damping ratio should not be read as a verified physical damping ratio of the coupled robot.

The `joint_trajectory` action receives seven target positions and requested speeds. It chooses a common duration from the largest displacement-to-speed ratio and interpolates every desired position linearly over that interval. The joints therefore reach their reference endpoints together. Action completion includes a measured position-tolerance check; the Python initializer adds the separate velocity-and-duration settling check described in Chapter 11. JIC does not implement gravity compensation in the torque expression.

*Source files:* [`JointTrajectoryExecution.action`](../controller/action/JointTrajectoryExecution.action), `JointImpedanceController::update` and `execute_trajectory`.

## 12.3 Cartesian impedance

CIC can accept streamed Cartesian pose and twist references, or generate a point-to-point reference through `cartesian_trajectory`. The selected-plan runner uses streaming. An active action trajectory takes precedence over the streaming reference. Pose and twist callbacks update a `CartesianReference` buffer; services request reference/home changes through flags processed by `update`.

With current position and rotation $`(p,R)`$, reference $`(p_d,R_d)`$, and the rotation-vector map $`\mathrm{Log}`$, the implemented pose error is

```math
e=\begin{bmatrix}p-p_d\\
-R \mathrm{Log}(R^{\top}R_d)\end{bmatrix}.
```

Quaternion signs are aligned before forming the relative rotation. The rotational error is expressed in base axes, like the translational error and geometric Jacobian. Measured Cartesian velocity $`V=J\dot q`$ is first-order low-pass filtered for damping feedback. The task wrench and corresponding joint torque are

```math
F_{\mathrm{task}}=-K e+D(V_d-V_{\mathrm{filtered}}),\qquad
\tau_{\mathrm{task}}=J^{\top}F_{\mathrm{task}}.
```

`K_` and `D_` are diagonal, using common translational/rotational gains or separate gains per axis. Damping coefficients use the same numerical square-root rule as JIC, without operational-space inertia shaping. Thus this is a Cartesian spring-damper torque law, not inverse dynamics.

The actual command includes more than this primary term:

```math
\tau_{\mathrm{cmd}}=\mathrm{clip}_{\tau_{\mathrm{lim}}}
\left(\tau_{\mathrm{task}}+d_{\mathrm{joint}}\dot q+\tau_{\mathrm{assist}}+\tau_{\mathrm{NS}}\right).
```

The positive velocity-dependent term is explicitly intended to offset Gazebo joint damping; it is not gravity compensation. The optional assistance branch maps a configured translational offset through an assistance stiffness and $`J^{\top}`$, optionally latched within a height band. It is separate from the modular null-space controller. Final effort limits are controller parameters, not the optimizer's nominal budget.

*Source:* `CartesianImpedanceController::update`, `update_stiffness_damping`, and [`CartesianTrajectoryExecution.action`](../controller/action/CartesianTrajectoryExecution.action).

## 12.4 Null-space composition and projection

The secondary controller adds weighted cost-reducing directions and joint damping, then maps them through a torque-space operator:

```math
\tau_0=-\sum_k w_k g_k-d_{\mathrm{NS}}\dot q,\qquad
N_\eta=I_7-J^{\top}(J^{\top})^{\dagger}_\eta.
```

Here $`g_k`$ is the implemented gradient or null-direction derivative for objective $`k`$, and $`w_k`$ is its non-negative weight. The superscript $`\dagger`$ with subscript $`\eta`$ denotes the damped inverse defined below, not an undamped Moore–Penrose inverse. A zero weight disables that objective; `ns_enabled=false` makes the secondary torque exactly zero. Enabling NS can also introduce secondary damping even when the objective weights are zero.

`pseudo_inverse` uses an SVD of $`M=J^{\top}`$, replacing each reciprocal singular value with a damped factor:

```math
M^{\dagger}_\eta=V \mathrm{diag}\left(\frac{\sigma_i}{\sigma_i^2+\eta^2}\right)U^{\top},\qquad \eta=0.2.
```

This regularization avoids division by a vanishing singular value, but $`N_\eta`$ is not an exact idempotent null-space projector. It is neither inertia-weighted nor a guarantee of dynamic decoupling. The source explicitly acknowledges possible task-space leakage.

The projected vector is limited by scaling the whole vector rather than clipping its joints independently:

```math
u=N_\eta\tau_0,\qquad
\tau_{\mathrm{NS}}=\begin{cases}
u,&\lVert u\rVert_\infty\le\tau_{\mathrm{NS,max}},\\
\dfrac{\tau_{\mathrm{NS,max}}}{\lVert u\rVert_\infty} u,&\text{otherwise}.
\end{cases}
```

This preserves the projected vector's direction. The subsequent clamp of the total actuator command need not preserve it.

*Source:* `CartesianImpedanceController::update`, `update_ns_optimizer_params`, and [`pseudo_inversion.hpp`](../controller/include/lbr_impedance_control/pseudo_inversion.hpp).

## 12.5 Secondary objectives

The objective helpers separate the quantity being optimized from its contribution to the torque sum. Several objectives use the one-dimensional self-motion direction $`n`$, obtained as the last right singular vector of the $`6\times7`$ Jacobian. For a cost $`c`$, they estimate

```math
g_c\approx\frac{c(q+h n)-c(q-h n)}{2h} n.
```

This computes the cost derivative along the selected null direction without differentiating the Jacobian analytically. Changing the arbitrary sign of $`n`$ changes both finite-difference order and vector sign, leaving the result unchanged. It does not enumerate a larger null space at singular configurations; the directional-objective branch explicitly requires full row rank.

**Joint-range centering.** `ns_joint_limit_cost` is a quadratic about zero,

```math
c_{\mathrm{joint}}=\frac12 q^{\top}Gq,\qquad g_{\mathrm{joint}}=Gq,
```

with fixed diagonal coefficients normalized by nominal symmetric joint half-ranges. The resulting negative gradient attracts joints toward their range centres. These coefficients are compiled constants, not freshly derived from the current URDF; the objective is a soft preference, not a hard limit barrier or the optimizer's 5° reserve.

**Torque minimization.** `ns_torque_cost` penalizes normalized squared task torque:

```math
c_\tau(q;F)=\frac12\sum_i\left(\frac{[J(q)^{\top}F]_i}{\tau_{\mathrm{lim},i}}\right)^2.
```

The current impedance wrench $`F=F_{\mathrm{task}}`$ is held fixed while the Jacobian is evaluated at $`q\pm hn`$. This asks whether another posture can supply that same instantaneous primary wrench with smaller normalized joint effort. It does not optimize the total command, gravity load or measured interaction force. `ns_grad_torque_min` returns zero for a near-zero task wrench.

**Singularity avoidance.** The code scales angular Jacobian rows by a characteristic length $`L`$ so they can be compared numerically with the translational rows, then penalizes low manipulability:

```math
J_L=\mathrm{diag}(I_3,L I_3)J,\qquad
c_{\mathrm{sing}}=-\sum_{i=1}^{6}\log\left(\max(\sigma_i(J_L),\epsilon)\right).
```

The floor is applied separately to each scaled singular value. Away from the floor it equals the negative logarithm of the product of scaled singular values. Minimizing it favors a larger product; a finite-difference derivative along $`n`$ supplies the secondary direction. The length scale and numerical floor are parameters, so cost magnitudes depend on the adopted scaling and units.

**Directional velocity, force and moment capability.** A list of objectives is supplied through `ns_directional_types`, `ns_directional_weights` and flattened `ns_directional_directions_ee`. Each direction is normalized and expressed in end-effector axes. The type chooses the translational or rotational Jacobian block, rotated into those axes as $`B`$. With $`W=\mathrm{diag}(\dot q_{\mathrm{lim}})`$, $`T=\mathrm{diag}(\tau_{\mathrm{lim}})`$ and a unit direction $`d`$, `directional_metrics` computes

```math
r_v(d)=\frac{1}{\sqrt{d^{\top}(BW^2B^{\top})^{-1}d}},\qquad
r_w(d)=\frac{1}{\sqrt{d^{\top}BT^{-2}B^{\top}d}}.
```

The cost is $`-\log r_v`$ for linear/angular velocity and $`-\log r_w`$ for force/moment. Its finite-difference direction again uses $`q\pm hn`$, holding the current frame rotation fixed. Invalid metrics disable that contribution. These are three-dimensional block ellipsoid radii: the other Cartesian block is not constrained to zero for the velocity metric. They use quadratic normalized joint limits, unlike the optimizer's componentwise torque-budget load factor, and are not interchangeable with it.

*Source:* `ns_grad_joint_limit`, `ns_joint_limit_cost`, `ns_torque_cost`, `ns_grad_torque_min`, `ns_singularity_cost`, `ns_grad_singularity`, `directional_metrics` and `ns_grad_directional_objective` in the [CIC source](../controller/src/cartesian_impedance_controller.cpp).

## 12.6 Diagnostics and interpretation

CIC publishes its pose, desired and measured twists, filtered velocity, total commanded torque, secondary torque and objective costs. `fill_diagnostics` supplies [`NullspaceDiagnostics`](../controller/msg/NullspaceDiagnostics.msg), containing joint state, Jacobian-based manipulability measures, scaled singular-value diagnostics and directional radii. These are model-derived quantities, not proofs of available hardware capability.

An equivalent wrench is reconstructed from measured joint effort using $`(J^{\top})^{\dagger}_\eta\tau_{\mathrm{measured}}`$. The same mapping applied to the secondary command provides a static leakage diagnostic. Neither reconstruction identifies an isolated external knee wrench, and the leakage norm is not a stability or dynamic-decoupling test.

## 12.7 Build, interfaces and simulation launch

[`CMakeLists.txt`](../controller/CMakeLists.txt) generates the two actions and diagnostic message, builds both controllers into one shared library, and installs headers, launch files, configuration and worlds. [`lbr_impedance_control.xml`](../controller/lbr_impedance_control.xml) registers the two controller classes for plugin loading; [`package.xml`](../controller/package.xml) declares their ROS dependencies. The repository copy has `COLCON_IGNORE`, so the surrounding workspace does not build it automatically: the documented live package is a separate overlay (Chapter 2).

[`lbr_JIC_CIC_gazebo.launch.py`](../controller/launch/lbr_JIC_CIC_gazebo.launch.py) builds the robot description through the external stack's xacro, starts Gazebo, bridges the simulation clock, spawns the robot, activates the joint-state broadcaster and JIC, loads CIC inactive, and opens RViz with the packaged configuration. The alternative [`lbr_CIC_gazebo.launch.py`](../controller/launch/lbr_CIC_gazebo.launch.py) starts CIC directly. Neither launch executes the selected task.

The default [`empty_no_gravity.sdf`](../controller/worlds/empty_no_gravity.sdf) sets zero gravity and a 0.005 s maximum physics step. This is configured timing, not measured real-time performance. [`lbr_system_config.yaml`](../controller/config/lbr_system_config.yaml) supplies FRI/system settings, not the runner's Cartesian stiffness profile. Controller registration and further defaults also depend on the external `lbr_ros2_control` stack; Chapter 11 describes the parameters explicitly overridden at replay time.

## 12.8 Scope and implementation limits

The secondary laws are intended to improve posture while retaining the primary Cartesian task, but damped projection, final torque saturation and the absence of inertia-based decoupling limit that interpretation. The joint-centering term does not enforce limits, and no gravity compensation is added by the shown torque laws. Reference callbacks retain the most recently received pose and twist without a freshness timeout in this implementation; ending the publisher is not an automatic controller stop.

The code uses reference buffers and a real-time diagnostic publisher, but also performs decompositions, numerical objective evaluations and other publishing in `update`. These constructs alone establish no worst-case execution time. Enabled null-space behavior remains under tuning and testing; this chapter explains the implementation without asserting its stability, tracking performance or clinical suitability.

# 13. Run analysis

## 13.1 Role in the pipeline

[`analyze_selected_knee_run.py`](../scripts/analyze_selected_knee_run.py) evaluates the recorded execution of Chapter 11 against the exact exported plan of Chapter 10. This is distinct from reviewing optimizer paths: the inputs now contain controller feedback and measured joints from a replay, rather than only planned configurations. The script runs entirely offline, with NumPy, SciPy and Matplotlib and no ROS imports or robot commands.

The principal components are `main`, which loads and compares the signals and produces the reports; `interp_pose`, which evaluates the exported reference at logged task times; `stats`, which computes sample-based and time-weighted statistics; and a small local `Model` class for optional URDF-based diagnostics. CSV parsing and output helpers keep the numeric tables separate from plotting.

*Source file:* [`scripts/analyze_selected_knee_run.py`](../scripts/analyze_selected_knee_run.py). Operating instructions and metric interpretation: [Manual §14](PIPELINE_MANUAL.md#manual-section-14).

## 13.2 Inputs and analysis window

The required inputs are the run directory, containing `knee_task_baseline_log.csv`, and an explicitly supplied plan directory, containing `plan.json` and `reference.npz`. The analyzer also reads available run metadata, initialization outcomes and events. A recorded design identifier must match the plan, and the reference hash is checked when supplied; an absent hash produces a provenance warning rather than an inferred match.

Task timestamps must be finite and strictly increasing before any optional crop is applied. Required pose arrays must contain valid positions and nonzero finite quaternions, and the selected window must lie inside the exported reference interval. The script rejects inconsistent inputs instead of deleting rows or extrapolating a reference. Missing optional velocity, torque and posture-comparison signals are represented as unavailable values.

The window can be restricted by task time, but the report retains both the selected time range and the full CSV endpoints. It records sample count and interval statistics so that a short replay or a cropped interval cannot be mistaken for coverage of the full task. These are logging-cadence measurements, not controller-loop timing measurements.

## 13.3 Tracking and reference consistency

The analyzer distinguishes three questions: whether the controller followed the published reference, whether the tibia followed the exported task, and whether the published reference matched that task schedule.

| Comparison | Signals used | Interpretation |
|---|---|---|
| End-effector tracking | CIC pose versus logged published EE reference | Tracking of the reference actually sent |
| Tibia tracking | Logged joint-FK tibia pose versus exported tibia schedule | Task tracking reconstructed from joints |
| Pose-source consistency | Tibia derived from CIC pose and attachment versus logged joint-FK tibia | Difference between the two recorded pose sources |
| Reference consistency | Logged published EE reference versus exported EE schedule | Whether publication followed the intended schedule |

`interp_pose` uses linear position interpolation and rotation Slerp to evaluate the schedule at each logged task time. Position errors are vector differences, reported in millimetres. Orientation errors use relative rotations rather than differences between quaternion entries:

```math
e_p=p_{\mathrm{actual}}-p_{\mathrm{ref}},\qquad
e_R=\mathrm{Log}(R_{\mathrm{actual}}R_{\mathrm{ref}}^{\top}),\qquad
\theta=\lVert e_R\rVert.
```

The rotation vector is expressed in base axes, and its norm is the geodesic orientation error, reported in degrees. Additional task-frame views express position error in fixed femur axes and rotation error in reference-tibia axes; these are geometric diagnostics, not an assumed anatomical Euler-angle sequence.

Separating the comparisons avoids assigning every discrepancy to the controller. The runner samples CIC pose and joint states sequentially, so source inconsistency may include timing differences. Likewise, sample-index publication and continuous interpolation can differ slightly without the controller being responsible.

## 13.4 Attachment error propagation

A rigid attachment converts orientation error into displacement of the tibia origin. For attachment translation $`a`$ expressed in end-effector coordinates, the analyzer evaluates the exact identity

```math
e_{T,\mathrm{controller}}=e_p+(R_{\mathrm{actual}}-R_{\mathrm{ref}})a.
```

Both tibia poses in this identity are derived from the same controller/reference EE sources. It separates an EE translation contribution from a lever-arm orientation contribution, explaining why tibia-origin displacement may exceed EE translation error. The vectors can reinforce or cancel; their norms cannot simply be added. The script also plots the residual of this identity as an internal consistency check, without treating it as a measurement of knee load.

## 13.5 Statistics and phase summaries

`stats` retains both sample RMS and time-weighted RMS. For a scalar error magnitude $`y_i`$ observed at task time $`t_i`$, the latter is

```math
\mathrm{RMS}_t=
\sqrt{\frac{\sum_{i\in\mathcal I}\tfrac12(y_i^2+y_{i+1}^2)(t_{i+1}-t_i)}
{\sum_{i\in\mathcal I}(t_{i+1}-t_i)}}.
```

The set $`\mathcal I`$ contains only adjacent observations with finite values at both ends and a positive time interval. Missing values are therefore not bridged by joining the nearest remaining observations. The denominator is recorded as integration coverage; without a valid adjacent interval there is no time-weighted RMS. A long interval between finite observations still contributes, so interval diagnostics remain important.

Time weighting accounts for unequal spacing between logged observations, whereas sample RMS and percentiles weight every row equally. The reports include maxima and their task times as well as aggregate values. Phase summaries follow contiguous segments of the logged phase identifier, preserving task chronology rather than pooling all similarly named observations. This makes local failures visible when an overall average would hide them.

## 13.6 Joint and model diagnostics

The analyzer reports available joint positions, velocities, logged joint-limit room, commanded and secondary torques, and deviation from the optimizer posture. Posture deviation is not itself Cartesian tracking failure: the reference joints are a comparison trajectory, not CIC position setpoints. Torque utilization uses explicitly supplied controller limits when provided; otherwise it is labelled against nominal URDF effort limits, not verified live clipping thresholds.

For optional model diagnostics, `Model` parses the exported URDF and reconstructs forward kinematics and a geometric Jacobian without importing the optimizer's Pinocchio adapter. At subsampled measured configurations it evaluates a length-scaled Jacobian's smallest singular value and condition number, plus translational manipulability. It can also compare reconstructed EE positions with CIC pose feedback and render representative joint-chain skeletons.

These diagnostics characterize the model along measured joints. They do not recompute the optimizer's required-wrench capability, perform collision checks or demonstrate null-space task decoupling. In particular, logging secondary torque does not provide the controller's projector-leakage diagnostic, which is absent from this CSV.

## 13.7 Outputs and interpretation limits

| Output | Role |
|---|---|
| `report.html` | Self-contained report with embedded figures and metadata |
| `report.md` and `run_summary_v2.json` | Readable summary and machine-readable metrics, conventions, warnings and input hashes |
| `sample_metrics.csv`, `phase_metrics.csv`, `joint_metrics.csv` | Error series and phase/joint summaries |
| `model_metrics.csv` | Optional subsampled kinematic diagnostics |
| PNG figures and optional `motion.gif` | Tracking, consistency, joint, timing and geometric views |

The figures use unsmoothed observations, explicit units and equal metric scaling for geometric views. The GIF samples the recorded trajectories for playback; it does not rerun a simulation. Controller settings absent from the run manifest remain unknown rather than being filled in from current runner constants. The analyzer permits an existing output directory, so separate output locations are needed to preserve different analysis windows or options.

Successful analysis means the report was generated, not that tracking passed an acceptance test. Only recorded replay observations are assessed; homing and holds do not have equivalent full time-series coverage. Commanded torque is not measured external knee load, and the log does not establish synchronized telemetry, continuous clearance, dynamic feasibility or clinical safety. Those boundaries keep post-run measurement separate from the optimizer's predictions and from any later experimental conclusions.

# 14. Design decisions and limitations

## 14.1 Three distinct types of choice

The implementation separates the definition of the experiment, the search policy and the execution policy. Treating these as one set of tuning knobs would make comparisons difficult to interpret.

| Type of choice | Examples | What a change means |
|---|---|---|
| Experimental definition | Task excursions, load requirement, tibia and attachment geometry, laboratory mounting domain | A different task or arrangement; affected inputs and studies must be rebuilt |
| Offline search and selection | Starting points, planning resolution, joint reserve, eligibility and score weights | A different search or selection policy, not a change to the robot's physical properties |
| Execution policy | JIC/CIC gains, reference rate, enabled secondary objectives | A different controller test requiring its own run record and assessment |

The laboratory domain, joint-room preference and capability-first ranking rationale stated in Chapters 5 and 7 are project choices. They are not claimed as generally optimal. Keeping their settings explicit makes those choices reviewable without presenting tuning decisions as physical laws.

## 14.2 What the two optimization layers optimize

Placement search evaluates complete candidate arrangements under the nominal task model. Null-space regulation changes posture locally during Cartesian control. The latter does not repeat the former: it does not search laboratory placements or certify a whole future path, and its instantaneous torque and directional objectives are distinct from the offline load-factor score.

The distinction also matters theoretically. Dietrich, Ott and Albu-Schäffer distinguish static equilibrium consistency from dynamic non-interference during transients in Sections 3.2–3.3 of their [null-space projection survey](https://doi.org/10.1177/0278364914566516). This provides context for the qualification in Chapter 12: the implemented mass-independent damped operator must not be described as dynamically consistent merely because it projects a secondary torque. The paper supplies terminology and comparison, not evidence that the present implementation inherits its theoretical guarantees.

## 14.3 Validity of comparisons

A change should be evaluated at the boundary it affects. Geometry and task changes require compatible envelopes, proposals and evaluations. Weight-only rescoring can reuse saved paths, but only with the same task, budget, collision assumptions and eligibility policy. A new ranking must remain tied to a corresponding reviewed selection before it governs export.

Controller changes require separate attention to the executed motion. Joint room predicted on an optimizer path is not automatically retained under Cartesian control, and reducing an objective cost is not proof that the primary task remains unaffected. Recorded feedback, the effective profile and the analyzer's pose-source and reference-consistency comparisons are needed to interpret a test.

Physical load capacity, continuous clearance, dynamic feasibility and enabled null-space performance require appropriate modeling or experimental evidence; provenance records alone do not establish them. The implementation provides explicit places to preserve evidence for those questions, while keeping its nominal predictions separate from measurements.

*Source map:* [search policy](../optimizer/run_task_campaign.py), [ranking policy](../optimizer/rescore_saved_designs.py), [controller objectives](../controller/src/cartesian_impedance_controller.cpp), [run analysis](../scripts/analyze_selected_knee_run.py). Supporting theory: the linked survey in Section 14.2, Sections 3.2–3.3.

# Appendices

## A. File navigation

Paths are relative to the repository root. The implementation chapters explain the files as collaborating modules rather than as independent command lists.

| Files or group | Role | Chapter |
|---|---|---|
| `optimizer/compilation/compile_knee_motion.py`, `finalize_knee_task_envelope.py` | Task construction and axis checks | 3 |
| `optimizer/task_envelope.py`, `configs/tasks/`, `inputs/compiled_motion/`, `inputs/task_envelopes/` | Task specifications, reader and prepared input artifacts | 3 |
| `optimizer/transforms.py`, `attachment.py`, `configs/physical_model.json` | Rigid geometry and attachment catalogue | 4 |
| `optimizer/robot_model.py`, `models/med14_runtime.urdf`, `workspace.py` | Robot kinematics and placement representation | 4 |
| `optimizer/tibia_task_map.py`, `wrench_margin.py`, `tibia_collision.py` | Wrench/torque mapping, nominal margins and sampled geometry | 4, 7 |
| `optimizer/placement_domain.py`, `configs/placement_domain.json`, `generate_global_placements.py` | Placement restriction and design generation | 5 |
| `optimizer/screen_joint_proposals.py`, `promote_screened_designs.py` | Pointwise screening and validated hand-over | 5 |
| `optimizer/evaluate_task_mounts.py`, `audit_task_mount_run.py`, `configs/kuka_torque_joint_limits.json` | Whole-task path search and independent saved-path checks | 6 |
| `optimizer/run_joint_design_eval.py`, `run_parallel_design_eval.py` | Isolated attempts, checkpoints and concurrent design evaluation | 6 |
| `optimizer/rescore_saved_designs.py`, `configs/scoring_weights.json` | Guarded ranking and rescoring | 7 |
| `optimizer/run_task_campaign.py` | Stage sequencing and campaign identity | 8 |
| `optimizer/visualizers/` | Input and campaign review | 9 |
| `scripts/export_selected_knee_plan.py` | Selected-plan packaging and reference construction | 10 |
| `scripts/run_selected_plan.py`, `integration/` | Authorization, initialization, publication and recording | 11 |
| `scripts/view_homing_target.py` | Model loader and read-only target visualization | 11 |
| `controller/src/`, `controller/include/` | Feedback laws and objective implementations | 12 |
| `controller/action/`, `controller/msg/` | ROS action and diagnostic contracts | 12 |
| `controller/launch/`, `config/`, `worlds/`, plugin XML and build metadata | Simulation and package wiring | 2, 12 |
| `scripts/analyze_selected_knee_run.py` | Post-run metrics and reports | 13 |
| `optimizer/conftest.py` | Test import-path support | 2 |
| `docs/PIPELINE_MANUAL.md`, `INSTALLATION_AND_QUICKSTART.md`, `patches/`, `figures/` | Operation, integration patch and explanatory assets | 2 |

## B. Notation and terminology

| Symbol or term | Meaning |
|---|---|
| $`B`$, $`E`$, $`F`$, $`T`$ | Robot base, end effector, femur reference and tibia frames |
| $`X_{AC}`$ | Homogeneous transform mapping coordinates in $`C`$ into $`A`$ |
| $`X_{BF}`$ | Fixed femur placement for one candidate design |
| $`A=X_{ET}`$ | Tibia frame relative to the end effector; inverse is $`X_{TE}`$ |
| $`q`$ | Seven robot joint coordinates unless explicitly a knee-coordinate schedule in Chapter 3 |
| $`J`$ | Geometric EE Jacobian, ordered linear then angular velocity |
| $`w`$, $`F_{\mathrm{task}}`$ | Force/moment six-vectors; frame, origin and action must be specified |
| $`\lambda`$ | Requirement-normalized load factor under the nominal offline torque budget |
| Reserve / extra room | Joint-limit inset / room beyond that inset; distinct from a soft score utility |
| Design / path | Placement–attachment pair / one joint-motion solution for that pair |
| Audit / run analysis | Re-check of saved optimizer output / assessment of recorded execution |
| JIC / CIC / NS | Joint impedance control / Cartesian impedance control / null-space secondary control |
