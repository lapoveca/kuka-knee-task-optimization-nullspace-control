# BARR KUKA — Optimizer and Executor — Full Pipeline Manual


**Date:** 25 November 2026.  
**Scope:** task definition, motion compilation, task-envelope finalization, physical configuration, pre-optimizer visualization, optimizer campaign, review, rescoring, selected-path export, Gazebo execution, run analysis, and visualization.



This manual explains how to use the current pipeline. It separates operational instructions from theoretical explanation. Theory, algorithms, and per-file implementation details are covered in the companion reports.



<!-- MANUAL-NAV-BEGIN 001 -->
<a id="manual-navigation"></a>

## Navigation

Use the section links below to move through the workflow. Expand a contents list for direct links to individual topics. The original manual text and commands are unchanged.

| Find what you need | Sections |
|---|---|
| Start here | [0. Read this first](#manual-section-0) · [1. System overview](#manual-section-1) · [2. Prerequisites and environment](#manual-section-2) |
| Prepare and inspect a task | [3. Task definition](#manual-section-3) · [4. Compile motion](#manual-section-4) · [5. Finalize the task envelope](#manual-section-5) · [6. Physical and search configuration](#manual-section-6) · [7. Pre-optimizer visualization](#manual-section-7) |
| Search, review and export | [8. Run an optimizer campaign](#manual-section-8) · [9. Review a campaign](#manual-section-9) · [10. Rescore saved results](#manual-section-10) · [11. Select and export a plan](#manual-section-11) |
| Execute and analyze | [12. Gazebo execution](#manual-section-12) · [13. Run outputs and records](#manual-section-13) · [14. Analyze a recorded run](#manual-section-14) |
| Reference and troubleshooting | [15. Essential reference and troubleshooting](#manual-section-15) · [16. Joint reserve and ranking eligibility](#manual-section-16) |

<details>
<summary>Show the complete table of contents, including subsections</summary>

- [0. Read this first](#manual-section-0)
  - [0.1 What this system does](#manual-section-0-topic-1)
  - [0.2 What has been demonstrated](#manual-section-0-topic-2)
  - [0.3 What is not validated](#manual-section-0-topic-3)
  - [0.4 Safety and scope](#manual-section-0-topic-4)
- [1. System overview](#manual-section-1)
  - [1.1 Pipeline dataflow](#manual-section-1-topic-1)
  - [1.2 Directory map](#manual-section-1-topic-2)
  - [1.3 Worked examples](#manual-section-1-topic-3)
- [2. Prerequisites and environment](#manual-section-2)
  - [2.1 Software](#manual-section-2-topic-1)
  - [2.2 Python environment](#manual-section-2-topic-2)
  - [2.3 ROS 2 workspace](#manual-section-2-topic-3)
  - [2.4 Repository layout](#manual-section-2-topic-4)
- [3. Task definition](#manual-section-3)
  - [3.1 Where tasks live](#manual-section-3-topic-1)
  - [3.2 General form](#manual-section-3-topic-2)
  - [3.3 Required fields](#manual-section-3-topic-3)
  - [3.4 Coordinate order](#manual-section-3-topic-4)
  - [3.5 Motion pattern](#manual-section-3-topic-5)
  - [Research source for the example tasks](#manual-section-3-topic-6)
  - [3.6 IE example](#manual-section-3-topic-7)
  - [3.7 VV example](#manual-section-3-topic-8)
  - [3.8 What the task specification is not](#manual-section-3-topic-9)
- [4. Compile motion](#manual-section-4)
  - [4.1 Run compilation](#manual-section-4-topic-1)
  - [4.2 Inspect outputs](#manual-section-4-topic-2)
  - [4.3 Select the moment axis](#manual-section-4-topic-3)
  - [4.4 Missing model geometry warnings](#manual-section-4-topic-4)
- [5. Finalize the task envelope](#manual-section-5)
  - [5.1 Run finalization](#manual-section-5-topic-1)
  - [5.2 Inspect the envelope](#manual-section-5-topic-2)
  - [5.3 What comes next](#manual-section-5-topic-3)
- [6. Physical and search configuration](#manual-section-6)
  - [6.1 Inspect the configuration files](#manual-section-6-topic-1)
  - [6.2 Physical model and attachments](#manual-section-6-topic-2)
  - [6.3 Nominal joint-torque budget](#manual-section-6-topic-3)
  - [6.4 Placement domain](#manual-section-6-topic-4)
  - [6.5 Ranking policy](#manual-section-6-topic-5)
  - [6.6 Configuration checkpoint](#manual-section-6-topic-6)
- [7. Pre-optimizer visualization](#manual-section-7)
  - [7.1 Task-envelope review](#manual-section-7-topic-1)
  - [7.2 Placement-domain and attachment review](#manual-section-7-topic-2)
  - [7.3 Review checkpoint](#manual-section-7-topic-3)
- [8. Run an optimizer campaign](#manual-section-8)
  - [8.1 Choose a campaign directory and settings](#manual-section-8-topic-1)
  - [8.2 Run the smoke campaign](#manual-section-8-topic-2)
  - [8.3 What the campaign runs](#manual-section-8-topic-3)
  - [8.4 Monitor progress and inspect completion](#manual-section-8-topic-4)
  - [8.5 Campaign files](#manual-section-8-topic-5)
  - [8.6 Resume an interrupted campaign](#manual-section-8-topic-6)
  - [8.7 Larger search](#manual-section-8-topic-7)
- [9. Review a campaign](#manual-section-9)
  - [9.1 Check the outcome first](#manual-section-9-topic-1)
  - [9.2 Generate the review atlas for a ranked campaign](#manual-section-9-topic-2)
  - [9.3 Inspect the results](#manual-section-9-topic-3)
  - [9.4 Inspect a campaign with no eligible winner](#manual-section-9-topic-4)
- [10. Rescore saved results](#manual-section-10)
  - [10.1 Keep the comparison controlled](#manual-section-10-topic-1)
  - [10.2 Replay the original policy first](#manual-section-10-topic-2)
  - [10.3 Create an alternative policy without changing the campaign inputs](#manual-section-10-topic-3)
  - [10.4 Run the alternative ranking](#manual-section-10-topic-4)
  - [10.5 Inspect and compare](#manual-section-10-topic-5)
  - [10.6 Keep export tied to the reviewed selection](#manual-section-10-topic-6)
- [11. Select and export a plan](#manual-section-11)
  - [11.1 Select the reviewed entry](#manual-section-11-topic-1)
  - [11.2 Choose a new export directory](#manual-section-11-topic-2)
  - [11.3 Export the selected rank](#manual-section-11-topic-3)
  - [11.4 Inspect the exported plan](#manual-section-11-topic-4)
  - [11.5 Bundle contents](#manual-section-11-topic-5)
  - [11.6 Export checkpoint](#manual-section-11-topic-6)
- [12. Gazebo execution](#manual-section-12)
  - [12.1 Prepare and launch the simulation](#manual-section-12-topic-1)
  - [12.2 Check readiness](#manual-section-12-topic-2)
  - [12.3 Initialize with JIC only](#manual-section-12-topic-3)
  - [Known issue: intermittent JIC settling failure](#manual-section-12-topic-4)
  - [12.4 Execution profile and null-space configuration](#manual-section-12-topic-5)
  - [12.5 Run a short Cartesian replay](#manual-section-12-topic-6)
  - [12.6 Inspect the short run before full replay](#manual-section-12-topic-7)
  - [12.7 Full task replay](#manual-section-12-topic-8)
  - [12.8 Completion, interruption and stopping](#manual-section-12-topic-9)
  - [12.9 Execution checkpoint](#manual-section-12-topic-10)
- [13. Run outputs and records](#manual-section-13)
  - [13.1 Files to retain](#manual-section-13-topic-1)
  - [13.2 Inspect a run](#manual-section-13-topic-2)
  - [13.3 Understand the replay CSV](#manual-section-13-topic-3)
  - [13.4 Check coverage and flags](#manual-section-13-topic-4)
  - [13.5 Keep the evidence needed for analysis](#manual-section-13-topic-5)
- [14. Analyze a recorded run](#manual-section-14)
  - [14.1 Select the run and its plan](#manual-section-14-topic-1)
  - [14.2 Generate the report](#manual-section-14-topic-2)
  - [14.3 Read the output](#manual-section-14-topic-3)
  - [14.4 Inspect in this order](#manual-section-14-topic-4)
  - [14.5 Interpret the principal metrics](#manual-section-14-topic-5)
  - [14.6 Distinguish tracking, source consistency and reference consistency](#manual-section-14-topic-6)
  - [14.7 Optional controls](#manual-section-14-topic-7)
  - [14.8 Record the conclusion](#manual-section-14-topic-8)
- [15. Essential reference and troubleshooting](#manual-section-15)
  - [15.1 Frame and attachment reference](#manual-section-15-topic-1)
  - [15.2 Common problems](#manual-section-15-topic-2)
- [16. Joint reserve and ranking eligibility](#manual-section-16)

</details>

The original workflow remains fully expanded. Only navigation lists are collapsible.

<!-- MANUAL-NAV-END 001 -->
<!-- MANUAL-NAV-BEGIN 002 -->

<a id="manual-section-0"></a>

<!-- MANUAL-NAV-END 002 -->
## 0. Read this first
<!-- MANUAL-NAV-BEGIN 003 -->

[Contents](#manual-navigation) · [Next section](#manual-section-1)

<details>
<summary>Topics in this section</summary>

- [0.1 What this system does](#manual-section-0-topic-1)
- [0.2 What has been demonstrated](#manual-section-0-topic-2)
- [0.3 What is not validated](#manual-section-0-topic-3)
- [0.4 Safety and scope](#manual-section-0-topic-4)

</details>

<!-- MANUAL-NAV-END 003 -->



<!-- MANUAL-NAV-BEGIN 004 -->

<a id="manual-section-0-topic-1"></a>

<!-- MANUAL-NAV-END 004 -->
### 0.1 What this system does



The system selects a robot base placement and a tibia attachment that can perform a prescribed knee-rehabilitation task. It then exports a selected joint-space reference for execution in Gazebo and analyzes the resulting run.



The pipeline has two distinct ownership boundaries:



| Component | Location | Responsibility |
|---|---|---|
| Optimizer | `optimizer/` | Task envelope, placement/attachment generation, screening, evaluation, audit, collision, ranking, review, rescoring |
| Controller / execution | `scripts/`, `controller/`, ROS workspace | Plan export, JIC initialization, CIC replay, logging, visualization, null-space extension |



The optimizer does not control the robot. It produces placements, attachments, task envelopes, joint paths, scores, and exported references. The controller executes a selected Cartesian task.



Do not mix these responsibilities:



- The optimizer must not claim to validate controller tracking.
- The exporter must not claim to configure the controller.
- The runner must be the authority for what is actually executed.
- The CIC configuration must be the authority for live controller gains.
- The post-run analyzer must be the authority for execution performance.



<!-- MANUAL-NAV-BEGIN 005 -->

<a id="manual-section-0-topic-2"></a>

<!-- MANUAL-NAV-END 005 -->
### 0.2 What has been demonstrated



The pipeline has been exercised end to end for one internal-external-rotation task. A smoke campaign was generated, reviewed, exported, initialized in Gazebo, replayed for 70 seconds and then for the full 320-second task, and logged.



This demonstrates that the current workflow can produce a selected plan and execute it in Gazebo. It does not by itself establish that the executed motion tracked the intended task well, that the robot remained within all limits, or that the task is clinically appropriate.



Before relying on a new run, always complete the post-run analysis described later in this manual.



<!-- MANUAL-NAV-BEGIN 006 -->

<a id="manual-section-0-topic-3"></a>

<!-- MANUAL-NAV-END 006 -->
### 0.3 What is not validated



The following are not established by the current evidence:



- Controller tracking quality.
- Dynamic feasibility.
- Collision-free continuous motion.
- Clinical safety.
- Hardware capacity.
- Measured external knee load.
- Null-space control performance.



Do not treat a completed run as a validated result until the post-run analyzer has been run and its output reviewed.



<!-- MANUAL-NAV-BEGIN 007 -->

<a id="manual-section-0-topic-4"></a>

<!-- MANUAL-NAV-END 007 -->
### 0.4 Safety and scope



This software is for offline planning and Gazebo execution. It is not a clinical device. It does not establish patient safety, hardware capacity, or clinical suitability.



The tibia is modeled as a simplified cylinder. The attachments are simplified mounting points. The torque budget is a provisional zero-bias assumption, not verified hardware capacity.



Do not use this system on a patient without separate clinical and hardware validation.



<!-- MANUAL-NAV-BEGIN 008 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 008 -->
<!-- MANUAL-NAV-BEGIN 009 -->

<a id="manual-section-1"></a>

<!-- MANUAL-NAV-END 009 -->
## 1. System overview
<!-- MANUAL-NAV-BEGIN 010 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-0) · [Next section](#manual-section-2)

<details>
<summary>Topics in this section</summary>

- [1.1 Pipeline dataflow](#manual-section-1-topic-1)
- [1.2 Directory map](#manual-section-1-topic-2)
- [1.3 Worked examples](#manual-section-1-topic-3)

</details>

<!-- MANUAL-NAV-END 010 -->



<!-- MANUAL-NAV-BEGIN 011 -->

<a id="manual-section-1-topic-1"></a>

<!-- MANUAL-NAV-END 011 -->
### 1.1 Pipeline dataflow



```text
task definition
  -> motion compilation
  -> task-envelope finalization
  -> physical configuration
  -> pre-optimizer visualization
  -> proposal generation
  -> screening
  -> promotion
  -> whole-task evaluation and audit
  -> collision checking
  -> ranking
  -> campaign review
  -> selected-path export
  -> Gazebo execution
  -> run analysis
```



<!-- MANUAL-NAV-BEGIN 012 -->

<a id="manual-section-1-topic-2"></a>

<!-- MANUAL-NAV-END 012 -->
### 1.2 Directory map



```text
optimizer/
    attachment.py
    audit_task_mount_run.py
    compilation/
        compile_knee_motion.py
        finalize_knee_task_envelope.py
    configs/
        kuka_torque_joint_limits.json
        physical_model.json
        placement_domain.json
        scoring_weights.json
        tasks/
            internal_external_rotation_motion.json
            varus_valgus_motion.json
    conftest.py
    evaluate_task_mounts.py
    generate_global_placements.py
    inputs/
        compiled_motion/
        task_envelopes/
    models/
        med14_runtime.urdf
    output/
    placement_domain.py
    promote_screened_designs.py
    rescore_saved_designs.py
    robot_model.py
    run_joint_design_eval.py
    run_parallel_design_eval.py
    run_task_campaign.py
    screen_joint_proposals.py
    task_envelope.py
    tibia_collision.py
    tibia_task_map.py
    transforms.py
    visualizers/
        __init__.py
        visualize_campaign_results.py
        visualize_pre_optimizer_domain.py
        visualize_task_envelope.py
    workspace.py
    wrench_margin.py
scripts/
    analyze_selected_knee_run.py
    export_selected_knee_plan.py
    run_selected_plan.py
    view_homing_target.py
controller/
    (local snapshot of ROS package)
runs/
    (Gazebo execution outputs)
```



Note: this directory map reflects the current cleaned working copy. It must be updated if the final repository layout changes.



<!-- MANUAL-NAV-BEGIN 013 -->

<a id="manual-section-1-topic-3"></a>

<!-- MANUAL-NAV-END 013 -->
### 1.3 Worked examples



This manual uses two tasks as worked examples:



- Internal-external rotation (IE)
- Varus-valgus (VV)



All commands are also given in general form using placeholders such as `<TASK_ID>` and `<TASK_DIR>`.



For IE:



```text
TASK_ID = internal_external_rotation_motion
TASK_SPEC = optimizer/configs/tasks/internal_external_rotation_motion.json
MOTION_DIR = optimizer/inputs/compiled_motion/internal_external_rotation
ENVELOPE_DIR = optimizer/inputs/task_envelopes/internal_external_rotation
MOMENT_AXIS = x
```



For VV:



```text
TASK_ID = varus_valgus_motion
TASK_SPEC = optimizer/configs/tasks/varus_valgus_motion.json
MOTION_DIR = optimizer/inputs/compiled_motion/varus_valgus
ENVELOPE_DIR = optimizer/inputs/task_envelopes/varus_valgus
MOMENT_AXIS = y
```



These paths are relative to the repository root unless otherwise stated.



<!-- MANUAL-NAV-BEGIN 014 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 014 -->
<!-- MANUAL-NAV-BEGIN 015 -->

<a id="manual-section-2"></a>

<!-- MANUAL-NAV-END 015 -->
## 2. Prerequisites and environment
<!-- MANUAL-NAV-BEGIN 016 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-1) · [Next section](#manual-section-3)

<details>
<summary>Topics in this section</summary>

- [2.1 Software](#manual-section-2-topic-1)
- [2.2 Python environment](#manual-section-2-topic-2)
- [2.3 ROS 2 workspace](#manual-section-2-topic-3)
- [2.4 Repository layout](#manual-section-2-topic-4)

</details>

<!-- MANUAL-NAV-END 016 -->



<!-- MANUAL-NAV-BEGIN 017 -->

<a id="manual-section-2-topic-1"></a>

<!-- MANUAL-NAV-END 017 -->
### 2.1 Software



You need:



- Python 3 with `numpy`, `scipy`, `matplotlib`, and `opensim`.
- ROS 2 with the KUKA impedance-control package built and sourced.
- Gazebo with the KUKA LBR Med 14 model available.
- The repository checked out at:



```bash
~/ros2_ws/src/kuka-knee-task-optimization-nullspace-control
```



<!-- MANUAL-NAV-BEGIN 018 -->

<a id="manual-section-2-topic-2"></a>

<!-- MANUAL-NAV-END 018 -->
### 2.2 Python environment



Use the Python environment that has `opensim` installed. The optimizer compilation steps require it.



Check:



```bash
python3 -c "import numpy, scipy, matplotlib, opensim; print('OK')"
```



If this fails, install or activate the environment that provides those packages before continuing.



<!-- MANUAL-NAV-BEGIN 019 -->

<a id="manual-section-2-topic-3"></a>

<!-- MANUAL-NAV-END 019 -->
### 2.3 ROS 2 workspace



Source the workspace before running Gazebo or the runner:



```bash
source ~/ros2_ws/install/setup.bash
```



This makes the ROS 2 packages and launch files available.



<!-- MANUAL-NAV-BEGIN 020 -->

<a id="manual-section-2-topic-4"></a>

<!-- MANUAL-NAV-END 020 -->
### 2.4 Repository layout



The important directories are:



```text
optimizer/       Offline task optimization, campaign outputs, reviews, exported plans
scripts/         Repository-root exporter, Gazebo runner, and supporting tools
controller/      Local copy/snapshot of the ROS package sources
runs/            Gazebo execution outputs
docs/            Project documentation and history
```



Important: `controller/` is a local copy or snapshot. The live ROS package is:



```bash
~/ros2_ws/src/lbr_impedance_control
```



Do not edit files only in `controller/` and expect Gazebo behavior to change. The live source and installed share directory are authoritative for execution.



<!-- MANUAL-NAV-BEGIN 021 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 021 -->
<!-- MANUAL-NAV-BEGIN 022 -->

<a id="manual-section-3"></a>

<!-- MANUAL-NAV-END 022 -->
## 3. Task definition
<!-- MANUAL-NAV-BEGIN 023 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-2) · [Next section](#manual-section-4)

<details>
<summary>Topics in this section</summary>

- [3.1 Where tasks live](#manual-section-3-topic-1)
- [3.2 General form](#manual-section-3-topic-2)
- [3.3 Required fields](#manual-section-3-topic-3)
- [3.4 Coordinate order](#manual-section-3-topic-4)
- [3.5 Motion pattern](#manual-section-3-topic-5)
- [Research source for the example tasks](#manual-section-3-topic-6)
- [3.6 IE example](#manual-section-3-topic-7)
- [3.7 VV example](#manual-section-3-topic-8)
- [3.8 What the task specification is not](#manual-section-3-topic-9)

</details>

<!-- MANUAL-NAV-END 023 -->



<!-- MANUAL-NAV-BEGIN 024 -->

<a id="manual-section-3-topic-1"></a>

<!-- MANUAL-NAV-END 024 -->
### 3.1 Where tasks live



Task motion specifications live in:



```bash
optimizer/configs/tasks/
```



Each task is a JSON file that defines the knee motion, the required moment, and the timing.



<!-- MANUAL-NAV-BEGIN 025 -->

<a id="manual-section-3-topic-2"></a>

<!-- MANUAL-NAV-END 025 -->
### 3.2 General form



Create a new task by copying an existing specification and editing it:



```bash
cp optimizer/configs/tasks/internal_external_rotation_motion.json \
   optimizer/configs/tasks/<TASK_ID>_motion.json
```



Then edit the new file.



<!-- MANUAL-NAV-BEGIN 026 -->

<a id="manual-section-3-topic-3"></a>

<!-- MANUAL-NAV-END 026 -->
### 3.3 Required fields



| Field | Meaning |
|---|---|
| `schema` | Motion specification schema |
| `task_id` | Unique task identifier |
| `model_sha256` | SHA-256 hash of the OpenSim model |
| `coordinate_names` | Knee coordinate names in model order |
| `tibia_body` | Tibia body name |
| `femur_body` | Femur reference body name |
| `timing_defaults` | Phase and transfer durations |
| `active_coordinate_index` | Index of the task coordinate |
| `source_table_positive_deg` | Positive-direction amplitudes at each station |
| `source_table_negative_deg` | Negative-direction amplitudes at each station |
| `flexion_stations_deg` | Flexion stations |
| `angle_multiplier` | Scale applied to both amplitude tables |
| `required_peak_moment_Nm` | Required peak moment |
| `excluded_stations` | Flexion stations to exclude |



<!-- MANUAL-NAV-BEGIN 027 -->

<a id="manual-section-3-topic-4"></a>

<!-- MANUAL-NAV-END 027 -->
### 3.4 Coordinate order



The coordinate order is:



```text
0: flexion_extension_rz
1: varus_valgus_rz
2: internal_external_rotation_rz
```



The active coordinate index selects which coordinate the task drives:



- `0`: flexion-extension
- `1`: varus-valgus
- `2`: internal-external rotation



<!-- MANUAL-NAV-BEGIN 028 -->

<a id="manual-section-3-topic-5"></a>

<!-- MANUAL-NAV-END 028 -->
### 3.5 Motion pattern



At each station, the motion follows:



```text
neutral -> positive peak -> neutral -> negative peak -> neutral
```



An unloaded transfer then moves the knee to the next station.



<!-- MANUAL-NAV-BEGIN 029 -->

<a id="manual-section-3-topic-6"></a>

<!-- MANUAL-NAV-END 029 -->
### Research source for the example tasks



<img src="figures/vv_ie_tables_example_tasks.png" alt="Research-derived VV and IE target-angle tables" width="460" style="max-width: 100%; height: auto;">



Research-derived example targets for varus–valgus motion under 10 Nm and internal–external rotation under 5 Nm. These tables come from research external to this project. The configured examples omit the 90° station. The VV example additionally doubles the source angular amplitudes; its required moment remains 10 Nm.



The original publication reference and reproduction attribution remain to be added before publication.



<!-- MANUAL-NAV-BEGIN 030 -->

<a id="manual-section-3-topic-7"></a>

<!-- MANUAL-NAV-END 030 -->
### 3.6 IE example



The IE task is:



```text
optimizer/configs/tasks/internal_external_rotation_motion.json
```



Key settings:



```text
active_coordinate_index = 2
required_peak_moment_Nm = 5
angle_multiplier = 1
flexion_stations = [0, 15, 30, 45, 60]
```



The 90-degree station is excluded because it lies outside the flexion range of the OpenSim model used at the time of writing. This is a limitation of the model used for these examples, not a general restriction on knee motion.



<!-- MANUAL-NAV-BEGIN 031 -->

<a id="manual-section-3-topic-8"></a>

<!-- MANUAL-NAV-END 031 -->
### 3.7 VV example



The VV task is:



```text
optimizer/configs/tasks/varus_valgus_motion.json
```



Key settings:



```text
active_coordinate_index = 1
required_peak_moment_Nm = 10
angle_multiplier = 2
flexion_stations = [0, 15, 30, 45, 60]
```



The effective positive and negative amplitudes are:



```text
[5, 10, 10, 12, 14] degrees
```



The negative sign is supplied by the scheduler, not stored in the negative amplitude array.



<!-- MANUAL-NAV-BEGIN 032 -->

<a id="manual-section-3-topic-9"></a>

<!-- MANUAL-NAV-END 032 -->
### 3.8 What the task specification is not



The task specification is a motion/compiler input. It is not a force-controller prescription.



The required peak moment is a nominal capacity requirement used by the finalizer. It is not a measured robot force or a clinical load.



The two signed wrench cases are alternatives, not simultaneous loads.



<!-- MANUAL-NAV-BEGIN 033 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 033 -->
<!-- MANUAL-NAV-BEGIN 034 -->

<a id="manual-section-4"></a>

<!-- MANUAL-NAV-END 034 -->
## 4. Compile motion
<!-- MANUAL-NAV-BEGIN 035 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-3) · [Next section](#manual-section-5)

<details>
<summary>Topics in this section</summary>

- [4.1 Run compilation](#manual-section-4-topic-1)
- [4.2 Inspect outputs](#manual-section-4-topic-2)
- [4.3 Select the moment axis](#manual-section-4-topic-3)
- [4.4 Missing model geometry warnings](#manual-section-4-topic-4)

</details>

<!-- MANUAL-NAV-END 035 -->



Compilation converts the specification into a sampled coordinate schedule and OpenSim-derived tibia/femur poses. It also writes local rotation-axis probes for finalization. It does not solve robot IK or assign wrench vectors.



<!-- MANUAL-NAV-BEGIN 036 -->

<a id="manual-section-4-topic-1"></a>

<!-- MANUAL-NAV-END 036 -->
### 4.1 Run compilation



Run from `optimizer/`. General form:



```bash
python3 compilation/compile_knee_motion.py \
  --spec "<motion-spec.json>" \
  --model "<absolute-path-to-model.osim>" \
  --output-dir "<new-motion-directory>"
```



The model hash must match the specification. The output directory must not already exist. If an attempt fails and leaves partial output, inspect it and choose a different directory rather than deleting it automatically.



VV example:



```bash
python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/varus_valgus_motion.json \
  --model "$HOME/ros2_ws/src/mechanical_knee_testbed_cbl.osim" \
  --output-dir inputs/compiled_motion/varus_valgus
```



IE example:



```bash
python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/internal_external_rotation_motion.json \
  --model "$HOME/ros2_ws/src/mechanical_knee_testbed_cbl.osim" \
  --output-dir inputs/compiled_motion/internal_external_rotation
```



<!-- MANUAL-NAV-BEGIN 037 -->

<a id="manual-section-4-topic-2"></a>

<!-- MANUAL-NAV-END 037 -->
### 4.2 Inspect outputs



Successful compilation prints `motion_compilation_PASS` and creates:



| File | Contents |
|---|---|
| `motion_spec_resolved.json` | Copy of the specification used |
| `motion_arrays.npz` | Time, coordinates, rates, accelerations and anatomical transforms |
| `phases.json` | Phase identities, boundaries and node memberships |
| `coordinate_axis_probe.json` | Local angular and tibia-origin derivatives at neutral stations |
| `report.json` | Status, counts, ranges and model identity |



General inspection:



```bash
python3 -m json.tool "<motion-directory>/report.json"
python3 -m json.tool "<motion-directory>/coordinate_axis_probe.json"
```



VV example:



```bash
python3 -m json.tool inputs/compiled_motion/varus_valgus/report.json
python3 -m json.tool inputs/compiled_motion/varus_valgus/coordinate_axis_probe.json
```



IE example:



```bash
python3 -m json.tool inputs/compiled_motion/internal_external_rotation/report.json
python3 -m json.tool inputs/compiled_motion/internal_external_rotation/coordinate_axis_probe.json
```



For the supplied configurations, check for 320 s, 641 samples, 24 phases and five stations. `optimizer_ready: false` is expected: wrench assignment and envelope construction have not yet occurred. `legacy_motion_regression: null` means the optional historical comparison was not requested, not that a regression comparison passed.



On a coordinate-bound failure, inspect stations, amplitudes and multiplier. The compiler does not clamp an invalid schedule.



<!-- MANUAL-NAV-BEGIN 038 -->

<a id="manual-section-4-topic-3"></a>

<!-- MANUAL-NAV-END 038 -->
### 4.3 Select the moment axis



Read `angular_derivative_T` for the active coordinate at every station. Values near `[1, 0, 0]`, `[0, 1, 0]` or `[0, 0, 1]` suggest positive tibia x, y or z respectively. Opposite direction is not interchangeable: the finalizer checks the chosen positive axis.



Fresh VV compilation on the cleaned working copy produced VV derivatives near `[0, 1, 0]` at all five neutral stations. Its IE probes were near `[1, 0, 0]`. This supports y for VV finalization and agrees with the existing IE x convention. Neutral probes alone do not replace the next stage’s checks at every saved posture.



<!-- MANUAL-NAV-BEGIN 039 -->

<a id="manual-section-4-topic-4"></a>

<!-- MANUAL-NAV-END 039 -->
### 4.4 Missing model geometry warnings



The verified VV compilation reported missing STL paths pointing to an original Windows CAD directory but still completed its kinematic checks with PASS. These warnings remain an unresolved geometry-asset issue; they were not a fatal error for that compilation. Do not edit the hashed model solely to suppress them. This outcome does not establish that geometry-dependent visualization or later collision checks have all required assets.



<!-- MANUAL-NAV-BEGIN 040 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 040 -->
<!-- MANUAL-NAV-BEGIN 041 -->

<a id="manual-section-5"></a>

<!-- MANUAL-NAV-END 041 -->
## 5. Finalize the task envelope
<!-- MANUAL-NAV-BEGIN 042 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-4) · [Next section](#manual-section-6)

<details>
<summary>Topics in this section</summary>

- [5.1 Run finalization](#manual-section-5-topic-1)
- [5.2 Inspect the envelope](#manual-section-5-topic-2)
- [5.3 What comes next](#manual-section-5-topic-3)

</details>

<!-- MANUAL-NAV-END 042 -->



Finalization combines compiled motion with two alternative signed pure-moment requirements. It reproduces saved OpenSim poses and checks the selected axis at every saved posture.



<!-- MANUAL-NAV-BEGIN 043 -->

<a id="manual-section-5-topic-1"></a>

<!-- MANUAL-NAV-END 043 -->
### 5.1 Run finalization



From `optimizer/`, general form:



```bash
python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir "<compiled-motion-directory>" \
  --model "<absolute-path-to-model.osim>" \
  --moment-axis <x-or-y-or-z> \
  --output-dir "<new-envelope-directory>"
```



Use the same model as compilation and a new output directory. Select the positive moment axis from model probes, not from a coordinate-name suffix or a table caption.



VV example, supported by the freshly inspected neutral probes:



```bash
python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/varus_valgus \
  --model "$HOME/ros2_ws/src/mechanical_knee_testbed_cbl.osim" \
  --moment-axis y \
  --output-dir inputs/task_envelopes/varus_valgus
```



IE example, using the existing validated x convention:



```bash
python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/internal_external_rotation \
  --model "$HOME/ros2_ws/src/mechanical_knee_testbed_cbl.osim" \
  --moment-axis x \
  --output-dir inputs/task_envelopes/internal_external_rotation
```



If axis validation fails, stop and inspect the model and coordinate conventions. Do not try axes merely to obtain PASS.



<!-- MANUAL-NAV-BEGIN 044 -->

<a id="manual-section-5-topic-2"></a>

<!-- MANUAL-NAV-END 044 -->
### 5.2 Inspect the envelope



Successful completion prints `envelope_build_PASS` and creates:



| File | Contents |
|---|---|
| `task.json` | Identity, conventions, phase rules, specification and hashes |
| `task_arrays.npz` | Time, tibia poses, coordinates, wrench cases and activation mask |
| `validation_report.json` | Axis/pose checks, counts and scope fields |
| `task_validation.png` | Coordinate schedule, case activations and axis deviation |



General report inspection:



```bash
python3 -m json.tool "<envelope-directory>/validation_report.json"
```



VV and IE examples:



```bash
python3 -m json.tool inputs/task_envelopes/varus_valgus/validation_report.json
```



```bash
python3 -m json.tool inputs/task_envelopes/internal_external_rotation/validation_report.json
```



Check the task ID, axis, moment, sample/phase/group counts and axis-checked posture count. The supplied examples have 641 saved postures, 24 phases and five station groups. VV should report y and 10 Nm; IE should report x and 5 Nm.



The implemented checks require pose reproduction discrepancy no greater than 1e-8, axis-derivative norm error no greater than 1e-5 and positive-axis deviation no greater than 0.01°. These are task-construction checks at saved postures, not robot tracking tolerances or continuous-path guarantees.



Open `task_validation.png` in an image viewer. Check angular excursions and transfer intervals against the specification. A boundary shared by positive and negative assessment phases can activate both alternative cases; they are not summed. Transfer interiors have no active load case.



Ensure the entire process finishes successfully. JSON/NPZ files are written before plotting, so file presence alone does not establish successful completion. Writes are not a multi-file transaction.



<!-- MANUAL-NAV-BEGIN 045 -->

<a id="manual-section-5-topic-3"></a>

<!-- MANUAL-NAV-END 045 -->
### 5.3 What comes next



Preserve the generated outputs. Review physical geometry, attachments, torque budgets, placement domain and scoring in Section 6 before running the pre-optimizer visualizers in Section 7. No campaign or Gazebo run is required to complete this stage.



<!-- Editorial carry-forward: insert original research image and attribution; refresh directory map after final layout; finish full-stage dependency checks. Do not treat this draft as an installation or hardware-use certification. -->




<!-- MANUAL-NAV-BEGIN 046 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 046 -->
<!-- MANUAL-NAV-BEGIN 047 -->

<a id="manual-section-6"></a>

<!-- MANUAL-NAV-END 047 -->
## 6. Physical and search configuration
<!-- MANUAL-NAV-BEGIN 048 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-5) · [Next section](#manual-section-7)

<details>
<summary>Topics in this section</summary>

- [6.1 Inspect the configuration files](#manual-section-6-topic-1)
- [6.2 Physical model and attachments](#manual-section-6-topic-2)
- [6.3 Nominal joint-torque budget](#manual-section-6-topic-3)
- [6.4 Placement domain](#manual-section-6-topic-4)
- [6.5 Ranking policy](#manual-section-6-topic-5)
- [6.6 Configuration checkpoint](#manual-section-6-topic-6)

</details>

<!-- MANUAL-NAV-END 048 -->



Review these settings after creating the task envelope and before running the task and placement-domain visualizers. A valid motion envelope does not confirm that these settings represent the intended experimental setup.



For a visual explanation of these settings, see Section 7. Its example figures show the placement domain, simplified tibia and attachment geometry, helping relate the configuration values below to the resulting setup.



Run the inspection commands in this section from `optimizer/`.



<!-- MANUAL-NAV-BEGIN 049 -->

<a id="manual-section-6-topic-1"></a>

<!-- MANUAL-NAV-END 049 -->
### 6.1 Inspect the configuration files



General form:



```bash
python3 -m json.tool "<configuration-file.json>"
```



The same configuration files apply to the IE and VV examples unless a deliberately separate study configuration is selected:



```bash
python3 -m json.tool configs/physical_model.json
python3 -m json.tool configs/kuka_torque_joint_limits.json
python3 -m json.tool configs/placement_domain.json
python3 -m json.tool configs/scoring_weights.json
```



The values below describe the reviewed repository snapshot. Compare them with the working-copy output before proceeding. Do not change them simply to make the example succeed.



<!-- MANUAL-NAV-BEGIN 050 -->

<a id="manual-section-6-topic-2"></a>

<!-- MANUAL-NAV-END 050 -->
### 6.2 Physical model and attachments



`configs/physical_model.json` defines the simplified tibia cylinder, attachment dimensions and collision-interface allowance.



| Setting | Reviewed value |
|---|---|
| Tibia radius | 0.03 m |
| Tibia length | 0.31 m |
| Axial attachment offset | 0.31 m |
| Peripheral axial offset | 0.28 m |
| Peripheral radial offset | 0.03 m |
| Peripheral mount count | 8 |
| Peripheral azimuth spacing | 45° |
| Interface geometry name | `lbr_link_7_0` |
| Interface allowance | 0.0001 m |



The interface allowance belongs to the collision policy; it is not a patient-safety clearance or a general allowance for robot intersections.



The catalog in `attachment.py` is generated from the attachment settings: one `axial_inline` mount and `peripheral_00` through `peripheral_07`. The axial mount lies along the tibia axis; the peripheral origins form a ring. The cylinder is a simplified stand-in, not patient anatomy.



Inspect the loaded catalog without editing it:



```bash
python3 - <<'PY'
from attachment import make_attachment_catalog



catalog = make_attachment_catalog()
print('Attachment count:', len(catalog))
for attachment in catalog:
    print(
        attachment['attachment_id'],
        'axial_m=', attachment['axial_offset_m'],
        'radial_m=', attachment['radial_offset_m'],
        'azimuth_deg=', attachment['azimuth_deg'],
    )
PY
```



For the reviewed settings, expect nine entries. The next section’s task visualizer will show their geometry for the selected attachment. Keep the physical configuration file valid and present: `attachment.py` can fall back to defaults if that file is missing or invalid, so an import succeeding is not proof that the intended file was loaded.



<!-- MANUAL-NAV-BEGIN 051 -->

<a id="manual-section-6-topic-3"></a>

<!-- MANUAL-NAV-END 051 -->
### 6.3 Nominal joint-torque budget



`configs/kuka_torque_joint_limits.json` contains the reviewed budget:



```text
Joint:       A1   A2   A3   A4   A5  A6  A7
Limit [Nm]: 200  200  176  176  110  40  40
```



Its identifier is `historical_screening_zero_bias_v1`. Despite the historical identifier, this is a nominal capability-evaluation budget, not evidence that the pointwise IK screening stage checks torque feasibility.



These values explicitly exclude gravity, inertia and friction and are not verified hardware capacity. Editing this file does not set live controller torque limits. Keep offline budget assumptions separate from controller effort limits and recorded commanded torques.



<!-- MANUAL-NAV-BEGIN 052 -->

<a id="manual-section-6-topic-4"></a>

<!-- MANUAL-NAV-END 052 -->
### 6.4 Placement domain



`configs/placement_domain.json` defines where the femur-reference origin may be placed relative to `lbr_link_0`.



| Setting | Reviewed value |
|---|---|
| Shape | Cross-shaped region |
| Central exclusion plate side | 0.30 m |
| Arm extension | 0.60 m |
| Enabled arms | `+X`, `-X`, `+Y`, `-Y` |
| Height range | Greater than 0 m, up to 1.40 m |
| Placements per arm | 35 |



The domain constrains the femur-reference origin, not the entire robot, attachment or tibia volume. Being inside it does not prove reachability or clearance.



With four enabled arms and nine attachments, 35 placements per arm correspond to a requested pool of 1260 designs; a smoke setting of one placement per arm corresponds to 36. Inspect the generator/campaign report for the actual generated count rather than treating these arithmetic counts as a feasibility result. Campaign commands and overrides are introduced in Section 8.



<!-- MANUAL-NAV-BEGIN 053 -->

<a id="manual-section-6-topic-5"></a>

<!-- MANUAL-NAV-END 053 -->
### 6.5 Ranking policy



The reviewed `configs/scoring_weights.json` contains:



```json
{
  "schema": "scoring_weights_v1",
  "w_min": 0.6,
  "w_mean": 0.1,
  "w_joint": 0.3,
  "comfort_extra_room_deg": 10.0,
  "utility_saturation": 1000.0
}
```



The three weights balance minimum capability, active-time mean capability and joint comfort. These are ranking preferences, not physical properties or controller gains. `comfort_extra_room_deg` is a utility scale, not an additional hard reserve. Eligibility and reserve rules are explained in Section 16; changing weights alone does not remove those rules.



<!-- MANUAL-NAV-BEGIN 054 -->

<a id="manual-section-6-topic-6"></a>

<!-- MANUAL-NAV-END 054 -->
### 6.6 Configuration checkpoint



Before moving to visual review, confirm:



- The geometry and attachment dimensions represent the intended setup.
- The torque budget is understood as a nominal offline assumption.
- The placement domain and planned search size are intentional.
- The ranking policy is the one intended for this study.



Use fresh output directories when configuration changes require a new campaign. Do not mix old proposals or evaluations with changed task, model, attachment, budget or collision assumptions. Do not edit inputs or source during a running campaign.



<!-- MANUAL-NAV-BEGIN 055 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 055 -->
<!-- MANUAL-NAV-BEGIN 056 -->

<a id="manual-section-7"></a>

<!-- MANUAL-NAV-END 056 -->
## 7. Pre-optimizer visualization
<!-- MANUAL-NAV-BEGIN 057 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-6) · [Next section](#manual-section-8)

<details>
<summary>Topics in this section</summary>

- [7.1 Task-envelope review](#manual-section-7-topic-1)
- [7.2 Placement-domain and attachment review](#manual-section-7-topic-2)
- [7.3 Review checkpoint](#manual-section-7-topic-3)

</details>

<!-- MANUAL-NAV-END 057 -->


Run the task and geometry visualizers after reviewing Section 6 and before starting a campaign. Together they show the required motion, the placement region and the attachment geometry. They do not generate proposals, solve robot inverse kinematics or establish feasibility.


All commands in this section are run from `optimizer/`. Replace angle-bracket placeholders before running a command. Keep separate output directories for each task and review attempt.


<!-- MANUAL-NAV-BEGIN 058 -->

<a id="manual-section-7-topic-1"></a>

<!-- MANUAL-NAV-END 058 -->
### 7.1 Task-envelope review


General form:


```bash
python3 visualizers/visualize_task_envelope.py \
  --task-envelope "<task-envelope-directory>" \
  --attachment "<attachment-id>" \
  --output-dir "<task-visual-review-directory>"
```


VV example:


```bash
python3 visualizers/visualize_task_envelope.py \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --attachment peripheral_05 \
  --output-dir output/vv_task_visual_review
```


IE example, after preparing the IE envelope:


```bash
python3 visualizers/visualize_task_envelope.py \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --attachment peripheral_05 \
  --output-dir output/ie_task_visual_review
```


`peripheral_05` selects an attachment from the catalog for this review. It is not an optimizer recommendation.


Successful completion prints `task_envelope_visual_review_PASS`. Inspect the saved report using the general form:


```bash
python3 -m json.tool "<task-visual-review-directory>/checks.json"
```


For VV:


```bash
python3 -m json.tool output/vv_task_visual_review/checks.json
```


For IE:


```bash
python3 -m json.tool output/ie_task_visual_review/checks.json
```


Check the task identity, duration, phase count, attachment and signed wrench vectors. The supplied examples have 641 samples, 24 phases, five station groups and two alternative wrench cases over 320 s.


| Output | Use |
|---|---|
| `task_timeline.png` | Inspect coordinate excursions, timing and signed load-case components |
| `tibia_trajectory_3d.png` | Inspect the required tibia-origin path in the femur-reference frame |
| `checks.json` | Check input identity, selected attachment, counts and wrench vectors |
| `README.md` | Read the output descriptions and scope |


<img src="figures/task_timeline.png" alt="VV example task timeline" width="640" style="max-width: 100%; height: auto;">


VV task timeline. Use this view to compare the required coordinate excursions and load-case intervals with the task specification. The loading curves describe alternative nominal requirements, not measured loads or controller force commands.


For the current pure-moment VV example, the signed vectors contain ±10 Nm in `My` and zero force. For IE, the requirement is ±5 Nm in `Mx`. A shared phase boundary can activate both alternative cases without summing them.


In the current checks report, `tibia_origin_moment_Nm` is retained as a legacy `Mz` component, identified by `legacy_tibia_origin_moment_component`. It is therefore zero for this VV task. Use `tibia_origin_moment_vector_Nm` and `tibia_origin_moment_magnitude_Nm` to read the full positive-case requirement: `[0, 10, 0]` Nm and 10 Nm respectively. This is not a missing VV load.


If `angle_names_source` is `default_order`, the labels come from the assumed three-column order rather than explicit `angle_names` metadata. Compare them with the coordinate order in Section 3 before using the figure in a report.


<!-- MANUAL-NAV-BEGIN 059 -->

<a id="manual-section-7-topic-2"></a>

<!-- MANUAL-NAV-END 059 -->
### 7.2 Placement-domain and attachment review


General form:


```bash
python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope "<task-envelope-directory>" \
  --placement-domain "<placement-domain.json>" \
  --output-dir "<geometry-review-directory>"
```


VV example:


```bash
python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --output-dir output/vv_pre_optimizer_review
```


IE example:


```bash
python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --output-dir output/ie_pre_optimizer_review
```


Successful completion prints `pre_optimizer_geometry_review_PASS`. `mode: config_only` means the figures are based on input configuration, not a proposal pool. The default robot posture is the mid-range URDF posture, not an optimized posture.


The tool writes `checks.json`, `README.md` and the following figures:


| Figure | Use |
|---|---|
| `placement_domain_3d.png` | Inspect the permitted region for the femur-reference origin |
| `placement_domain_projections.png` | Read the XY, XZ and YZ limits and the excluded central region |
| `robot_scene.png` | See the placement domain in the context of the robot geometry |
| `tibia_attachments_3d.png` | Inspect attachment origins and EE approach directions on the simplified tibia |
| `tibia_attachment_cross_section.png` | Identify peripheral mounts around the ring |


<img src="figures/robot_scene.png" alt="Robot and placement-domain example" width="520" style="max-width: 100%; height: auto;">


Robot and placement-domain context. The shaded domain represents allowed femur-origin positions from `placement_domain.json`; it is not a reachability map. The displayed robot posture is illustrative and does not place or execute the task.


<img src="figures/tibia_attachments_3d.png" alt="Simplified tibia and attachment geometry" width="520" style="max-width: 100%; height: auto;">


Simplified tibia and attachment geometry. Compare this view (`tibia_attachments_3d.png`) with the cylinder dimensions and axial/peripheral offsets in Section 6. 


Check that the domain arms and height range match the intended setup. Inspect the cylinder size, mount positions and approach directions. Neither picture establishes robot clearance, reachability or torque capacity.


<!-- MANUAL-NAV-BEGIN 060 -->

<a id="manual-section-7-topic-3"></a>

<!-- MANUAL-NAV-END 060 -->
### 7.3 Review checkpoint


Before starting a campaign:


- Confirm both visualizers completed successfully and their reports identify the intended task and inputs.
- Inspect the timeline against the configured amplitudes, timing and moment axis.
- Inspect the placement region and attachment geometry against Section 6.
- Preserve the reports and figures with the study record.


A visualizer PASS indicates successful completion of its implemented checks. It does not replace inspection of the figures or establish robot feasibility. If a label, vector or dimension appears inconsistent, retain the output and resolve the discrepancy before proceeding to Section 8.


<!-- MANUAL-NAV-BEGIN 061 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 061 -->
<!-- MANUAL-NAV-BEGIN 062 -->

<a id="manual-section-8"></a>

<!-- MANUAL-NAV-END 062 -->
## 8. Run an optimizer campaign
<!-- MANUAL-NAV-BEGIN 063 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-7) · [Next section](#manual-section-9)

<details>
<summary>Topics in this section</summary>

- [8.1 Choose a campaign directory and settings](#manual-section-8-topic-1)
- [8.2 Run the smoke campaign](#manual-section-8-topic-2)
- [8.3 What the campaign runs](#manual-section-8-topic-3)
- [8.4 Monitor progress and inspect completion](#manual-section-8-topic-4)
- [8.5 Campaign files](#manual-section-8-topic-5)
- [8.6 Resume an interrupted campaign](#manual-section-8-topic-6)
- [8.7 Larger search](#manual-section-8-topic-7)

</details>

<!-- MANUAL-NAV-END 063 -->

A campaign runs proposal generation, pointwise screening, promotion, whole-task evaluation and independent audit, sampled collision checking, and guarded ranking. It does not launch Gazebo or command the robot.

Run all commands in this section from `optimizer/`. Use the finalized envelope and the configuration reviewed in Sections 6–7. Start with a smoke campaign before considering a larger search.

<!-- MANUAL-NAV-BEGIN 064 -->

<a id="manual-section-8-topic-1"></a>

<!-- MANUAL-NAV-END 064 -->
### 8.1 Choose a campaign directory and settings

Use a new, descriptive directory for each new campaign. Keep the directory name unchanged when resuming an interrupted campaign.

Pass the task envelope, placement domain, torque budget, weights and search size explicitly. The campaign’s built-in defaults are not all the same as the examples in this manual: in particular, its default envelope names an older task and its default placement count is 17 per arm. The commands below avoid those implicit choices.

General smoke-campaign form:

```bash
python3 run_task_campaign.py \
  --campaign-dir "<new-campaign-directory>" \
  --task-envelope "<finalized-task-envelope-directory>" \
  --placement-domain "<placement-domain.json>" \
  --budget "<torque-budget.json>" \
  --weights "<scoring-weights.json>" \
  --placements-per-arm 1 \
  --workers 2 \
  --rng-seed 42
```

| Option | Operational meaning |
|---|---|
| `--campaign-dir` | Campaign output directory; reuse this exact directory for resume |
| `--task-envelope` | Finalized task input, not the motion-specification file |
| `--placement-domain` | Placement-domain configuration |
| `--budget` | Nominal joint-torque budget used in evaluation |
| `--weights` | Ranking policy |
| `--placements-per-arm` | Placement quota per arm; explicitly overrides the domain configuration’s count |
| `--workers` | Number of parallel evaluation workers, not a global concurrency setting for every stage |
| `--rng-seed` | Recorded seed for the search; not a guarantee of identical results under runtime budgets |
| `--expected-duration-s` | Optional sanity check against the loaded task duration |

The current campaign checks require four arms and the nine-mount catalog, even though the underlying configuration modules are more general. Do not assume that disabling an arm or changing the attachment count is supported by this orchestrator without corresponding implementation changes.

<!-- MANUAL-NAV-BEGIN 065 -->

<a id="manual-section-8-topic-2"></a>

<!-- MANUAL-NAV-END 065 -->
### 8.2 Run the smoke campaign

The supplied configuration with one placement per arm produces four placements and 36 placement–attachment designs. This is a workflow check and a small search, not evidence of the best possible design.

VV example:

```bash
python3 run_task_campaign.py \
  --campaign-dir output/vv_smoke_01 \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 1 \
  --workers 2 \
  --rng-seed 42 \
  --expected-duration-s 320
```

IE example, after preparing and reviewing its envelope:

```bash
python3 run_task_campaign.py \
  --campaign-dir output/ie_smoke_01 \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 1 \
  --workers 2 \
  --rng-seed 42 \
  --expected-duration-s 320
```

The folder names are examples. If a name already belongs to a different attempt, choose a new name before starting. The 320-second check applies to these examples only; change or omit it for a task with different timing.

Approximate runtime: the VV smoke example on the development machine, with two evaluation workers and the settings above, completed in 3 min 8 s. As a practical starting allowance on a comparable setup, reserve about 5–10 minutes; this is not a timeout or guarantee. Harder evaluation jobs can take much longer. Most of this observed run was evaluation (2 min 28 s), with 36 s in screening. The time excludes compilation, visual review, export and simulation.

<!-- MANUAL-NAV-BEGIN 066 -->

<a id="manual-section-8-topic-3"></a>

<!-- MANUAL-NAV-END 066 -->
### 8.3 What the campaign runs

| Stage | What happens | What it does not establish |
|---|---|---|
| Generation | Constructs placements and attachment proposals and checks the expected population | A feasible robot path |
| Screening | Searches for IK solutions at selected task poses under a budget | Connected motion between those poses |
| Promotion | Validates screening provenance and promotes all screen-passing designs | A final ranking or winning design |
| Evaluation and audit | Searches for connected task paths and independently checks the saved results | Controller tracking or dynamic feasibility |
| Collision | Checks audited saved paths under the configured sampled policy | Continuous collision freedom or complete scene safety |
| Ranking | Scores eligible saved paths and ranks designs | Hardware or clinical suitability |

This campaign promotes all screening passes. Do not confuse that behavior with the standalone promotion script’s default subset size.

The reviewed campaign uses these settings unless exposed options are deliberately changed:

| Setting | Value / scope |
|---|---|
| Screening seeds per pose | 4 (`--screen-seeds`) |
| Screening time budget per design | 15 s (`--screen-seconds`); budget checks are not a strict interrupt of an individual solver call |
| Evaluation worker timeout | 1800 s (`--timeout-s`); not a total campaign timeout |
| Evaluation reserve | 5° |
| Evaluation stride | 2 s |
| Edge / audit sampling | 0.1 s / 0.01 s |
| Evaluation seeds / maximum tracks / maximum function evaluations | 12 / 5 / 200 |
| Collision clearance / maximum interpolated joint step | 0 m / 0.01 rad |
| Ranking minimum extra room beyond reserve | 2° |

The last six rows are configured inside the orchestrator rather than offered as separate campaign CLI flags. Do not invent command-line overrides for them. A zero collision clearance is not a safety margin for patient contact.

<!-- MANUAL-NAV-BEGIN 067 -->

<a id="manual-section-8-topic-4"></a>

<!-- MANUAL-NAV-END 067 -->
### 8.4 Monitor progress and inspect completion

The terminal reports stage starts and finishes. Subprocess output is written into `logs/` rather than streamed in full to the terminal.

From another terminal in `optimizer/`, use the general form:

```bash
tail -n 40 -f "<campaign-directory>/campaign.log"
```

For the VV smoke example:

```bash
tail -n 40 -f output/vv_smoke_01/campaign.log
```

Stopping this separate `tail` command does not stop the campaign. After the campaign process finishes, inspect:

```bash
python3 -m json.tool "<campaign-directory>/campaign_summary.json"
```

VV and IE examples:

```bash
python3 -m json.tool output/vv_smoke_01/campaign_summary.json
```

```bash
python3 -m json.tool output/ie_smoke_01/campaign_summary.json
```

| Summary status | Interpretation / next action |
|---|---|
| `complete` | Ranked designs exist; proceed to campaign review, not directly to execution |
| `complete_no_screen_passes` | No design passed this budgeted pointwise search; later stages were not run |
| `complete_no_collision_accepted_paths` | No audited path was accepted by the sampled collision stage |
| `complete_no_eligible_winner` | Collision-accepted paths exist but none passed the ranking eligibility rules |
| `interrupted` | Process was interrupted; inspect the record and resume using the original command |
| `error` | Inspect the recorded error and stage logs; do not count software errors as design infeasibility |

An empty successful search outcome is not proof that the task is impossible. Do not relax tolerances or change geometry merely to obtain a winner.

<!-- MANUAL-NAV-BEGIN 068 -->

<a id="manual-section-8-topic-5"></a>

<!-- MANUAL-NAV-END 068 -->
### 8.5 Campaign files

| Output | Purpose |
|---|---|
| `campaign_manifest.json` | Frozen campaign settings and recorded file hashes |
| `campaign.log` | Stage events and final outcome |
| `campaign_summary.json` | Final status and counts, or interruption/error record |
| `stages/` | Subprocess commands and stage execution states |
| `logs/` | Per-stage subprocess output |
| `generation/proposals.json` | Candidate population |
| `screening/summary.json` | Pointwise search results |
| `promoted.json` | Validated screen-passing designs for evaluation |
| `evaluation/summary.json` | Evaluation job outcomes |
| `collision_checks.json` | Collision checks for audited paths, when available |
| `ranking_guarded/` | Ranking outputs, when reached |

Later-stage files may be absent when the campaign stops early. File presence alone is not proof that the campaign completed. For subprocess stages, inspect the relevant `stages/*.json` record to recover the exact command; collision checking runs inside the campaign process and is recorded in its log/report instead.

<!-- MANUAL-NAV-BEGIN 069 -->

<a id="manual-section-8-topic-6"></a>

<!-- MANUAL-NAV-END 069 -->
### 8.6 Resume an interrupted campaign

Rerun the original command with the same campaign directory, input paths and settings. Do not generate a fresh timestamp or substitute new inputs for a resume. For the VV example, rerun the command in Section 8.2 unchanged.

Do not edit task files, robot models, configurations or source during a campaign. Even formatting changes can alter recorded file hashes. The orchestrator refuses incompatible recorded inputs/source and uses a directory lock to prevent a second campaign process using the same output directory.

Resume is stage-specific: it does not guarantee that every failed or partial artifact will be repaired automatically. The `--retry-failed` flag is forwarded to the evaluation coordinator; it is not a general reset or a retry of every screening checkpoint. Inspect the failure before using it. An incomplete generation directory is deliberately not deleted automatically.

If a changed study is required, start a new campaign directory. Preserve the old manifest and logs rather than rewriting their identities.

<!-- MANUAL-NAV-BEGIN 070 -->

<a id="manual-section-8-topic-7"></a>

<!-- MANUAL-NAV-END 070 -->
### 8.7 Larger search

After the smoke campaign has been inspected and reviewed, a larger search can use 35 placements per arm: 140 placements and 1260 designs with the current catalog. A larger search is not required to continue testing the smoke workflow through export and simulation.

General form:

```bash
python3 run_task_campaign.py \
  --campaign-dir "<new-larger-campaign-directory>" \
  --task-envelope "<finalized-task-envelope-directory>" \
  --placement-domain "<placement-domain.json>" \
  --budget "<torque-budget.json>" \
  --weights "<scoring-weights.json>" \
  --placements-per-arm 35 \
  --workers 2 \
  --rng-seed 42
```

VV example:

```bash
python3 run_task_campaign.py \
  --campaign-dir output/vv_campaign_01 \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 35 \
  --workers 2 \
  --rng-seed 42 \
  --expected-duration-s 320
```

IE example:

```bash
python3 run_task_campaign.py \
  --campaign-dir output/ie_campaign_01 \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 35 \
  --workers 2 \
  --rng-seed 42 \
  --expected-duration-s 320
```

Treat this as a separate campaign, not an expansion resumed into the smoke directory. Review the resulting design/path evidence in Section 9 before selecting anything for export.

Approximate runtime: a 35-placement-per-arm campaign has 35 times the smoke population. Scaling the observed 3 min 8 s smoke time by population alone gives roughly 1 h 50 min on the same setup. This is an extrapolation, not a measured full-campaign duration. For initial scheduling, allow roughly 2–4 hours and keep the session available longer if needed: a different screening-pass rate, difficult evaluation jobs or many saved paths can make the run take substantially longer. The 1800 s timeout applies to individual evaluation workers, not the entire campaign. Use the stage log and completed-job progress to update the estimate once the run starts.


<!-- MANUAL-NAV-BEGIN 071 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 071 -->
<!-- MANUAL-NAV-BEGIN 072 -->

<a id="manual-section-9"></a>

<!-- MANUAL-NAV-END 072 -->
## 9. Review a campaign
<!-- MANUAL-NAV-BEGIN 073 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-8) · [Next section](#manual-section-10)

<details>
<summary>Topics in this section</summary>

- [9.1 Check the outcome first](#manual-section-9-topic-1)
- [9.2 Generate the review atlas for a ranked campaign](#manual-section-9-topic-2)
- [9.3 Inspect the results](#manual-section-9-topic-3)
- [9.4 Inspect a campaign with no eligible winner](#manual-section-9-topic-4)

</details>

<!-- MANUAL-NAV-END 073 -->

Review the campaign outcome before selecting a design. There are two different cases: a ranked campaign with selectable designs, and a completed search with no eligible winner. The review atlas is intended for the first case; use the saved numerical reports to investigate the second.

Run all commands in this section from `optimizer/`. The IE and VV examples below use the larger-campaign directory names introduced in Section 8. These are documentation examples, not a claim that those campaigns have been run. Substitute an existing smoke directory for read-only inspection when appropriate.

<!-- MANUAL-NAV-BEGIN 074 -->

<a id="manual-section-9-topic-1"></a>

<!-- MANUAL-NAV-END 074 -->
### 9.1 Check the outcome first

General form:

```bash
python3 -m json.tool "<campaign-directory>/campaign_summary.json"
```

VV example:

```bash
python3 -m json.tool output/vv_campaign_01/campaign_summary.json
```

IE example:

```bash
python3 -m json.tool output/ie_campaign_01/campaign_summary.json
```

Distinguish design counts from path counts: one evaluated design can have several saved paths. Check how many designs passed screening, how many evaluation jobs produced audited paths, how many paths passed sampled collision checks, and how many designs were ranked.

| Outcome | Next step |
|---|---|
| `complete` with ranked designs | Generate and inspect the review atlas |
| `complete_no_eligible_winner` | Inspect ranking eligibility; there is no ranked selection to export |
| `complete_no_screen_passes` | Inspect screening outcomes and budgets; ranking/review inputs may not exist |
| `complete_no_collision_accepted_paths` | Inspect evaluation/audit and collision reports |
| `error` or `interrupted` | Resolve the recorded execution issue before treating the search as completed |

The current reviewer requires the exact campaign status `complete`. Do not run it on `complete_no_eligible_winner` expecting an empty atlas, and do not edit the status to bypass its input checks.

<!-- MANUAL-NAV-BEGIN 075 -->

<a id="manual-section-9-topic-2"></a>

<!-- MANUAL-NAV-END 075 -->
### 9.2 Generate the review atlas for a ranked campaign

General form:

```bash
python3 visualizers/visualize_campaign_results.py \
  "<completed-ranked-campaign-directory>" \
  "<review-output-directory>" \
  --top 5
```

VV example:

```bash
python3 visualizers/visualize_campaign_results.py \
  output/vv_campaign_01 \
  output/vv_campaign_01_review \
  --top 5
```

IE example:

```bash
python3 visualizers/visualize_campaign_results.py \
  output/ie_campaign_01 \
  output/ie_campaign_01_review \
  --top 5
```

Use a separate review directory for each campaign or review attempt. The two positional arguments are the campaign directory and review-output directory; they are not `--campaign-dir` and `--output-dir` options for this tool.

Start with static figures. To add motion GIFs, append `--gif` to the same command, choosing a separate review directory if preserving an earlier review. `--frames` and `--fps` control the GIF frame count and playback rate. Rendering GIFs adds work; it does not rerun optimization or validate dynamic execution.

<!-- MANUAL-NAV-BEGIN 076 -->

<a id="manual-section-9-topic-3"></a>

<!-- MANUAL-NAV-END 076 -->
### 9.3 Inspect the results

Use the figures to answer practical questions, not simply to select the largest score:

| Review topic | What to check |
|---|---|
| Stage yield | Where designs and paths were rejected; do not mix the two counts |
| Ranking and score components | Which saved path represents each design and how the policy affected its score |
| Joint room | Worst joint-limit room over the path, including the eligibility buffer |
| Nominal capability | Minimum and active-time behavior under the stated torque budget |
| Placement and attachment | Whether the selected geometry and transform conventions are understood |
| Saved path profiles | Limiting instants, joints and changes across phases |
| Collision results | Acceptance/rejection under the sampled policy, not continuous safety |
| Motion scenes/GIFs | Gross geometry and motion consistency; not measured tracking |

Capability is a prediction under an offline actuator budget. A rank or eligibility flag alone does not establish that the entire nominal task requirement is met. In particular, inspect the reported capability values rather than assuming that an eligible path necessarily has a minimum capacity factor of at least one.

For a ranked campaign, the reviewer writes `controller_test_manifest.json` in the review-output directory. Preserve that manifest and its campaign together; the exporter uses the reviewed identities in the later export step. Producing this file is not permission to execute a robot motion.

<!-- MANUAL-NAV-BEGIN 077 -->

<a id="manual-section-9-topic-4"></a>

<!-- MANUAL-NAV-END 077 -->
### 9.4 Inspect a campaign with no eligible winner

A completed search can produce audited, collision-accepted paths without any ranked design. Under the current guarded policy, eligibility requires at least 2° of extra room beyond the 5° base reserve: approximately 7° minimum room to the model’s hard joint limits over the saved path.

Inspect these files without reranking or editing thresholds:

- `ranking_guarded/ranking_manifest.json`: actual eligibility threshold and counts.
- `ranking_guarded/path_scores.csv`: every scored collision-accepted path, including ineligible paths.
- `ranking_guarded/design_ranking.csv`: eligible best paths per design; this may be an empty file when no design qualifies.

The relevant CSV fields are `minimum_hard_room_deg`, `extra_room_deg`, `eligible`, `min_lambda` and `score`. Changing score weights alone cannot make a path with insufficient extra room eligible under the unchanged guard.

General read-only inspection:

```bash
python3 - "<campaign-directory>" <<'PY'
import csv
import json
import sys
from pathlib import Path

ranking = Path(sys.argv[1]) / 'ranking_guarded'
manifest = json.loads((ranking / 'ranking_manifest.json').read_text())
for key in ('min_extra_deg', 'paths_scored', 'eligible_paths', 'ranked_designs'):
    print(f'{key}: {manifest.get(key)}')

columns = (
    'design_id', 'path', 'minimum_hard_room_deg',
    'extra_room_deg', 'eligible', 'min_lambda', 'score',
)
with (ranking / 'path_scores.csv').open(newline='') as stream:
    for row in csv.DictReader(stream):
        print(json.dumps({key: row.get(key) for key in columns}, indent=2))
PY
```

Use `output/vv_campaign_01` or `output/ie_campaign_01` for the larger-campaign examples. For the current local VV smoke result, substitute `output/vv_smoke_01`.

Do not lower the eligibility threshold merely to continue to export. First establish why each path was excluded. If no eligible winner remains, review and documentation can continue, but selected-plan export and execution are blocked for that campaign under its current policy.


<!-- MANUAL-NAV-BEGIN 078 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 078 -->
<!-- MANUAL-NAV-BEGIN 079 -->

<a id="manual-section-10"></a>

<!-- MANUAL-NAV-END 079 -->
## 10. Rescore saved results
<!-- MANUAL-NAV-BEGIN 080 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-9) · [Next section](#manual-section-11)

<details>
<summary>Topics in this section</summary>

- [10.1 Keep the comparison controlled](#manual-section-10-topic-1)
- [10.2 Replay the original policy first](#manual-section-10-topic-2)
- [10.3 Create an alternative policy without changing the campaign inputs](#manual-section-10-topic-3)
- [10.4 Run the alternative ranking](#manual-section-10-topic-4)
- [10.5 Inspect and compare](#manual-section-10-topic-5)
- [10.6 Keep export tied to the reviewed selection](#manual-section-10-topic-6)

</details>

<!-- MANUAL-NAV-END 080 -->

Rescoring is optional, this section can be skipped and go directly to Section 11. Use it to compare ranking policies on the same audited, collision-accepted saved paths. It does not generate new designs, solve new paths or repeat collision checks. Skip this section if the original ranking policy is the one you intend to use for export.

Run commands from `optimizer/`. General commands use placeholders; the VV and IE examples use the larger-campaign names introduced earlier. Substitute the actual existing campaign when testing these instructions.

<!-- MANUAL-NAV-BEGIN 081 -->

<a id="manual-section-10-topic-1"></a>

<!-- MANUAL-NAV-END 081 -->
### 10.1 Keep the comparison controlled

For a weights-only comparison, keep the task envelope, robot model, saved evaluations, collision report, eligibility threshold, normalization and joint-utility settings unchanged. Change only the three score weights. A change to the torque budget, task loading, geometry or collision policy is not a weights-only comparison and cannot be validated by simply rescoring the old files.

Keep the original campaign directory at its original absolute location. Saved reports refer to paths inside that location. Do not rename or move it to match a documentation example, and do not replace its original `ranking_guarded` directory with an alternative ranking.

Use a new output directory for every rescore. The rescorer refuses an existing output directory. Keep `--min-extra-deg` equal to the original ranking manifest’s value; the campaigns in Section 8 use 2°. Lowering this value changes eligibility rather than just ranking preferences.

<!-- MANUAL-NAV-BEGIN 082 -->

<a id="manual-section-10-topic-2"></a>

<!-- MANUAL-NAV-END 082 -->
### 10.2 Replay the original policy first

Replaying the original policy into a separate directory provides a baseline before experimenting. Use the original policy file and unchanged inputs. The general command is:

```bash
python3 rescore_saved_designs.py \
  --eval-dir "<campaign-directory>/evaluation" \
  --task-envelope "<original-task-envelope-directory>" \
  --collision-report "<campaign-directory>/collision_checks.json" \
  --weights "<original-scoring-policy.json>" \
  --output-dir "<new-baseline-ranking-directory>" \
  --min-extra-deg 2
```

VV example, provided `configs/scoring_weights.json` is still the original campaign policy:

```bash
python3 rescore_saved_designs.py \
  --eval-dir output/vv_campaign_01/evaluation \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --collision-report output/vv_campaign_01/collision_checks.json \
  --weights configs/scoring_weights.json \
  --output-dir output/vv_rescore_baseline_01 \
  --min-extra-deg 2
```

IE example, under the same condition:

```bash
python3 rescore_saved_designs.py \
  --eval-dir output/ie_campaign_01/evaluation \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --collision-report output/ie_campaign_01/collision_checks.json \
  --weights configs/scoring_weights.json \
  --output-dir output/ie_rescore_baseline_01 \
  --min-extra-deg 2
```

The rescorer reports scored paths, eligible paths and ranked designs. Compare these counts and the path-level results with the original `ranking_guarded` outputs. Matching counts alone do not prove that the scores and selected paths match. Stop and investigate unexplained baseline differences before comparing alternative policies.

<!-- MANUAL-NAV-BEGIN 083 -->

<a id="manual-section-10-topic-3"></a>

<!-- MANUAL-NAV-END 083 -->
### 10.3 Create an alternative policy without changing the campaign inputs

Create a separate study folder and copy the original policy into it. The example below changes only `w_min`, `w_mean` and `w_joint` to 0.8, 0.1 and 0.1; it preserves any other fields, including task-specific normalization if present.

General form:

```bash
python3 - "<original-scoring-policy.json>" "<new-policy-study-directory>" <<'PY'
import json
import sys
from pathlib import Path

source = Path(sys.argv[1])
study = Path(sys.argv[2])
policy = json.loads(source.read_text())
policy.update(w_min=0.8, w_mean=0.1, w_joint=0.1)

study.mkdir(parents=True, exist_ok=False)
(study / 'scoring_weights.json').write_text(
    json.dumps(policy, indent=2, allow_nan=False) + '\n'
)
print('Policy:', study / 'scoring_weights.json')
PY
```

For a VV study, use `configs/scoring_weights.json` as the source only if it matches the original policy, and choose `output/vv_rescore_80_10_10_01` as the new study directory. For IE, choose `output/ie_rescore_80_10_10_01`. Use a new directory name if an earlier attempt already exists.

This policy is an illustrative comparison, not a recommended universal optimum. Nonnegative weights must sum to one. Giving less weight to joint comfort does not remove the separate eligibility buffer.

<!-- MANUAL-NAV-BEGIN 084 -->

<a id="manual-section-10-topic-4"></a>

<!-- MANUAL-NAV-END 084 -->
### 10.4 Run the alternative ranking

General form:

```bash
python3 rescore_saved_designs.py \
  --eval-dir "<campaign-directory>/evaluation" \
  --task-envelope "<original-task-envelope-directory>" \
  --collision-report "<campaign-directory>/collision_checks.json" \
  --weights "<policy-study-directory>/scoring_weights.json" \
  --output-dir "<policy-study-directory>/ranking_guarded" \
  --min-extra-deg 2
```

VV example:

```bash
python3 rescore_saved_designs.py \
  --eval-dir output/vv_campaign_01/evaluation \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --collision-report output/vv_campaign_01/collision_checks.json \
  --weights output/vv_rescore_80_10_10_01/scoring_weights.json \
  --output-dir output/vv_rescore_80_10_10_01/ranking_guarded \
  --min-extra-deg 2
```

IE example:

```bash
python3 rescore_saved_designs.py \
  --eval-dir output/ie_campaign_01/evaluation \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --collision-report output/ie_campaign_01/collision_checks.json \
  --weights output/ie_rescore_80_10_10_01/scoring_weights.json \
  --output-dir output/ie_rescore_80_10_10_01/ranking_guarded \
  --min-extra-deg 2
```

The study folder containing the weights already exists; the `ranking_guarded` subdirectory must not exist before the rescorer runs.

<!-- MANUAL-NAV-BEGIN 085 -->

<a id="manual-section-10-topic-5"></a>

<!-- MANUAL-NAV-END 085 -->
### 10.5 Inspect and compare

Each ranking directory contains:

| File | Use |
|---|---|
| `ranking_manifest.json` | Actual policy, eligibility threshold, provenance and counts |
| `path_scores.csv` | Scores and eligibility for every scored collision-accepted path |
| `design_ranking.csv` | Best eligible saved path per ranked design |
| `collision_exclusions.csv` | Paths excluded by the supplied collision results, if any |

An empty exclusion or design-ranking table can be an empty file. Consult the manifest rather than assuming that every CSV contains a header and rows.

General manifest inspection:

```bash
python3 -m json.tool "<new-ranking-directory>/ranking_manifest.json"
```

When comparing the baseline and alternative policy:

1. Match paths by design ID, full saved path and trajectory hash, not CSV row number.
2. Confirm the same paths were scored, with unchanged eligibility and joint room.
3. Confirm `min_lambda`, `time_mean_active_lambda` and `joint_utility` are unchanged for the same path in a weights-only comparison.
4. Compare the three weighted components and their sum, `score`.
5. Compare the selected path per design as well as the design order. A design can keep its rank while switching to another saved path.

A larger numerical score under different weights is not evidence of a physically better path. Scores belong to the policy that produced them; unchanged rank also does not mean that rescoring had no effect.

<!-- MANUAL-NAV-BEGIN 086 -->

<a id="manual-section-10-topic-6"></a>

<!-- MANUAL-NAV-END 086 -->
### 10.6 Keep export tied to the reviewed selection

A standalone rescore creates a separate ranking. It does not update the campaign’s original ranking, campaign summary or existing reviewer-produced controller manifest. Rerunning the Section 9 reviewer on the original campaign must not be assumed to visualize an external ranking directory.

For the standard export workflow in this manual, retain the original campaign ranking and its reviewed selection. If an alternative ranking is to govern export, first verify the reviewer/exporter support for that exact selection and provenance chain. Do not copy alternative ranking files over the campaign’s original results or reuse a controller manifest that refers to a different policy or path.


<!-- MANUAL-NAV-BEGIN 087 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 087 -->
<!-- MANUAL-NAV-BEGIN 088 -->

<a id="manual-section-11"></a>

<!-- MANUAL-NAV-END 088 -->
## 11. Select and export a plan
<!-- MANUAL-NAV-BEGIN 089 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-10) · [Next section](#manual-section-12)

<details>
<summary>Topics in this section</summary>

- [11.1 Select the reviewed entry](#manual-section-11-topic-1)
- [11.2 Choose a new export directory](#manual-section-11-topic-2)
- [11.3 Export the selected rank](#manual-section-11-topic-3)
- [11.4 Inspect the exported plan](#manual-section-11-topic-4)
- [11.5 Bundle contents](#manual-section-11-topic-5)
- [11.6 Export checkpoint](#manual-section-11-topic-6)

</details>

<!-- MANUAL-NAV-END 089 -->

Export packages a reviewed optimizer selection into a plan bundle containing the Cartesian reference, starting posture, task inputs and supporting evidence. It does not launch ROS, configure the controller or command robot motion.

Use the original campaign ranking and its corresponding reviewer-produced manifest for the standard workflow below. Completing a standalone rescore does not update that manifest or automatically make the alternative policy the export policy.

<!-- MANUAL-NAV-BEGIN 090 -->

<a id="manual-section-11-topic-1"></a>

<!-- MANUAL-NAV-END 090 -->
### 11.1 Select the reviewed entry

The exporter requires both:

- A campaign with `campaign_summary.json` status `complete`.
- Its review-output file `controller_test_manifest.json`.

The review directory and the campaign directory are separate. The manifest is a list of reviewed entries; `--rank` selects a rank present in that list. A review generated with `--top 5` does not provide entries for every possible campaign rank.

Before exporting, inspect the manifest and confirm the rank, design, selected path and attachment. General form:

```bash
python3 -m json.tool "<review-output-directory>/controller_test_manifest.json"
```

VV example:

```bash
python3 -m json.tool optimizer/output/vv_campaign_01_review/controller_test_manifest.json
```

IE example:

```bash
python3 -m json.tool optimizer/output/ie_campaign_01_review/controller_test_manifest.json
```

The examples in this section are run from the repository root, not `optimizer/`. If your campaign or review has another name, use its actual path; do not rename it to match these examples. Keep the campaign and original task/configuration files at their recorded locations while exporting.

<!-- MANUAL-NAV-BEGIN 091 -->

<a id="manual-section-11-topic-2"></a>

<!-- MANUAL-NAV-END 091 -->
### 11.2 Choose a new export directory

The export directory must not already exist and must be outside the campaign directory. Use an explicit `--output-dir`, for example a new folder under `optimizer/output/selected_plans/`. Do not rely on the exporter's implicit output location.

Use a descriptive name identifying the task and selection. Keep existing plan bundles unchanged when creating a different selection or reference rate.

<!-- MANUAL-NAV-BEGIN 092 -->

<a id="manual-section-11-topic-3"></a>

<!-- MANUAL-NAV-END 092 -->
### 11.3 Export the selected rank

General form, from the repository root:

```bash
python3 scripts/export_selected_knee_plan.py \
  --campaign-dir "<campaign-directory>" \
  --manifest "<review-output-directory>/controller_test_manifest.json" \
  --rank <reviewed-rank> \
  --rate 50 \
  --output-dir "<new-plan-directory-outside-campaign>"
```

VV example:

```bash
python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/vv_campaign_01 \
  --manifest optimizer/output/vv_campaign_01_review/controller_test_manifest.json \
  --rank 1 \
  --rate 50 \
  --output-dir optimizer/output/selected_plans/vv_rank1_01
```

IE example:

```bash
python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/ie_campaign_01 \
  --manifest optimizer/output/ie_campaign_01_review/controller_test_manifest.json \
  --rank 1 \
  --rate 50 \
  --output-dir optimizer/output/selected_plans/ie_rank1_01
```

`--rate 50` specifies the dense Cartesian reference sampling rate in Hz. It is not a controller-loop frequency and does not resample the optimizer’s saved joint path into a new commanded joint trajectory.

The exporter checks the selected trajectory hash, campaign input hashes, attachment and placement consistency, task-duration coverage and starting-pose agreement with robot forward kinematics. If a check fails, inspect the error instead of editing hashes or loosening tolerances. A failed attempt can leave a partial export directory; do not overwrite it or mistake it for a validated bundle.

<!-- MANUAL-NAV-BEGIN 093 -->

<a id="manual-section-11-topic-4"></a>

<!-- MANUAL-NAV-END 093 -->
### 11.4 Inspect the exported plan

A successful process prints the output directory, design/path identity, task duration, reference sample count and starting-pose errors. Inspect both the plan and its validation report.

General form:

```bash
python3 -m json.tool "<plan-directory>/validation_report.json"
python3 -m json.tool "<plan-directory>/plan.json"
```

VV example:

```bash
python3 -m json.tool optimizer/output/selected_plans/vv_rank1_01/validation_report.json
python3 -m json.tool optimizer/output/selected_plans/vv_rank1_01/plan.json
```

IE example:

```bash
python3 -m json.tool optimizer/output/selected_plans/ie_rank1_01/validation_report.json
python3 -m json.tool optimizer/output/selected_plans/ie_rank1_01/plan.json
```

Confirm:

- The validation status is lowercase `pass`, and the Boolean checks are true.
- The task ID, rank, design, attachment and selected saved path match the reviewed entry.
- The duration and reference rate match the intended task and export settings.
- The recorded starting-pose errors are within the task start tolerances; they need not be exactly zero.
- The selected trajectory and generated reference hashes are recorded.

Export validation concerns packaging, input consistency and the implemented geometric checks. It is not a new whole-path audit, a controller tracking test, dynamic validation or permission for hardware use.

<!-- MANUAL-NAV-BEGIN 094 -->

<a id="manual-section-11-topic-5"></a>

<!-- MANUAL-NAV-END 094 -->
### 11.5 Bundle contents

```text
plan.json
reference.npz
validation_report.json
budget.json
score_policy.json
README.md
task/
  task.json
  task_arrays.npz
models/
  med14_runtime.urdf
provenance/
  (campaign, reviewer, evaluation, audit and selected-path evidence)
```

| Item | Operational role |
|---|---|
| `plan.json` | Selection identity, starting posture, frames, reference rate and recorded hashes |
| `reference.npz` | Dense EE/tibia references, saved optimizer joint path, attachment/placement transforms and start-pose data |
| `task/` | Copied task envelope |
| `budget.json`, `score_policy.json` | Copied offline evaluation/ranking assumptions |
| `models/` | Copied robot URDF |
| `provenance/` | Evidence linking the plan to the reviewed optimizer result |

The EE reference follows `X_BE = X_BF @ X_FT @ inverse(A)`; the required tibia pose in the robot base is `X_BT = X_BF @ X_FT`. The saved joint path supports initialization/posture comparison; replay uses the Cartesian reference.

The plan’s `execution` block records intended execution metadata. Export does not apply those settings to a live controller. Confirm runner behavior and effective settings, including null-space options, in Section 12.

The current exporter-generated README can contain older runner names or abbreviated frame statements. For execution, use the current `scripts/run_selected_plan.py` instructions in Section 12 and the frame relationships stated above; do not substitute a legacy command merely because it appears in generated text.

<!-- MANUAL-NAV-BEGIN 095 -->

<a id="manual-section-11-topic-6"></a>

<!-- MANUAL-NAV-END 095 -->
### 11.6 Export checkpoint

Preserve the bundle unchanged after inspection. Keep the source campaign, review and configuration evidence as well; copied evidence does not imply that every absolute provenance path is portable after relocation. Proceed to Gazebo initialization only after export completes and the selection/validation report have been checked.


<!-- MANUAL-NAV-BEGIN 096 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 096 -->
<!-- MANUAL-NAV-BEGIN 097 -->

<a id="manual-section-12"></a>

<!-- MANUAL-NAV-END 097 -->
## 12. Gazebo execution
<!-- MANUAL-NAV-BEGIN 098 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-11) · [Next section](#manual-section-13)

<details>
<summary>Topics in this section</summary>

- [12.1 Prepare and launch the simulation](#manual-section-12-topic-1)
- [12.2 Check readiness](#manual-section-12-topic-2)
- [12.3 Initialize with JIC only](#manual-section-12-topic-3)
- [Known issue: intermittent JIC settling failure](#manual-section-12-topic-4)
- [12.4 Execution profile and null-space configuration](#manual-section-12-topic-5)
- [12.5 Run a short Cartesian replay](#manual-section-12-topic-6)
- [12.6 Inspect the short run before full replay](#manual-section-12-topic-7)
- [12.7 Full task replay](#manual-section-12-topic-8)
- [12.8 Completion, interruption and stopping](#manual-section-12-topic-9)
- [12.9 Execution checkpoint](#manual-section-12-topic-10)

</details>

<!-- MANUAL-NAV-END 098 -->

This section uses the exported plan in Gazebo with the KUKA LBR Med 14. It is not a hardware-execution procedure. Start with initialization only, then a short replay, then the full task after inspecting the preceding results.

All runner commands are issued from the repository root. Each invocation creates a separate run record; a full replay is a new run from the task start, not a continuation of the short replay.

<!-- MANUAL-NAV-BEGIN 099 -->

<a id="manual-section-12-topic-1"></a>

<!-- MANUAL-NAV-END 099 -->
### 12.1 Prepare and launch the simulation

Use the built ROS workspace that provides the live `lbr_impedance_control` package. Source it in every terminal used for the launch, runner or ROS inspection:

```bash
source ~/ros2_ws/install/setup.bash
```

Launch the supported example configuration:

```bash
ros2 launch lbr_impedance_control lbr_JIC_CIC_gazebo.launch.py \
  model:=med14 robot_name:=lbr gravity:=false
```

The same launch serves both IE and VV; the exported plan selects the task. This configuration uses the no-gravity world. A gravity-enabled run is a different test condition and is not validated by this baseline procedure.

The launch starts Gazebo, the simulation clock bridge, robot-state publication, controller spawning and RViz. Its intended initial state is joint-state broadcaster active, JIC active and CIC loaded but inactive. It does not execute a knee task.

Do not start a second copy of the same simulation or an additional reference publisher alongside the runner. Confirm the installed launch/configuration is the intended version; editing only the repository’s `controller/` copy does not update the installed package.

<!-- MANUAL-NAV-BEGIN 100 -->

<a id="manual-section-12-topic-2"></a>

<!-- MANUAL-NAV-END 100 -->
### 12.2 Check readiness

In a second sourced terminal, inspect the controller states:

```bash
ros2 control list_controllers -c /lbr/controller_manager
```

Check that these controllers are present:

```text
joint_state_broadcaster
joint_impedance_controller
cartesian_impedance_controller
```

Before the first run, expect JIC and the broadcaster active and CIC inactive. The runner can switch from a previous CIC run back to JIC, but a missing controller or failed spawner is not solved by repeatedly launching the runner.

Check that the simulation is running rather than paused and that joint-state messages arrive:

```bash
ros2 topic echo /clock --once
ros2 topic echo /lbr/joint_states --once
```

A clock sample confirms publication, not that every node uses the same time source. If timing is inconsistent or progress stalls, inspect node time configuration and preserve the error rather than modifying time settings during an active replay.

Review the selected plan and ensure its export validation passed. Keep its `reference.npz` unchanged. Before authorizing motion, ensure this ROS session is connected to the intended Gazebo instance and not physical hardware.

<!-- MANUAL-NAV-BEGIN 101 -->

<a id="manual-section-12-topic-3"></a>

<!-- MANUAL-NAV-END 101 -->
### 12.3 Initialize with JIC only

General form:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir "<exported-plan-directory>" \
  --initialize-only
```

VV example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/vv_rank1_01 \
  --initialize-only
```

IE example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/ie_rank1_01 \
  --initialize-only
```

Use the actual export directory when its name differs from these examples. The runner validates the recorded reference hash, loads the starting posture, checks controller state and displays a homing target before asking for JIC-motion authorization. It can deactivate a previously active CIC and activate JIC before the motion prompt; the prompt is not a guarantee that no controller-state changes have already occurred.

Read the printed task, selected path, target joints and current joints. At the confirmation prompt, press Enter only when you intend to authorize this simulated motion. The current implementation also accepts `y` or `yes`; another response aborts that stage.

Successful initialization reaches the target and passes the initializer’s settling checks. With `--initialize-only`, the runner then exits before CIC activation. Look for:

```text
Initialization-only complete: CIC was not activated.
```

Retain the initialization run record and any diagnostics. If initialization fails, stop and inspect its report, controller states and measured joints; do not increase tolerances merely to proceed.

<!-- MANUAL-NAV-BEGIN 102 -->

<a id="manual-section-12-topic-4"></a>

<!-- MANUAL-NAV-END 102 -->
### Known issue: intermittent JIC settling failure

JIC initialization can occasionally fail when running one task after another, with a message such as:

```text
Measured settling did not pass within the wall-clock timeout
```

If this occurs, stop the current run, shut down the existing Gazebo launch, and restart the launch command in Section 12.1 before retrying initialization. Do not start a second launch alongside the existing instance. This is a known intermittent issue; restarting the launch is the current workaround, not a permanent fix.

<!-- MANUAL-NAV-BEGIN 103 -->

<a id="manual-section-12-topic-5"></a>

<!-- MANUAL-NAV-END 103 -->
### 12.4 Execution profile and null-space configuration

The current runner applies a baseline profile through ROS parameter services; it does not simply inherit every YAML default or read arbitrary settings from the plan’s `execution` block.

| Profile setting | Reviewed runner value |
|---|---|
| JIC stiffness | 300 Nm/rad |
| JIC damping ratio | 0.7 |
| JIC separate-joint mode | Off |
| JIC reference speed | 0.05 rad/s |
| CIC translational stiffness | 3000 |
| CIC rotational stiffness | 150 |
| CIC translational/rotational damping ratios | 1.0 / 1.0 |

The runner sets the following null-space parameters when applying its CIC profile:

| ROS parameter | Runner source setting | Baseline value |
|---|---|---|
| `ns_enabled` | `NULLSPACE_ENABLED` | `False` |
| `ns_weight_joint_limit` | `NULLSPACE_JOINT_LIMIT_WEIGHT` | 0.0 |
| `ns_weight_torque_min` | `NULLSPACE_TORQUE_MIN_WEIGHT` | 0.0 |
| `ns_weight_singularity` | `NULLSPACE_SINGULARITY_WEIGHT` | 0.0 |
| `ns_damping` | `NULLSPACE_DAMPING` | 0.0 |
| `ns_max_torque` | `NULLSPACE_MAX_TORQUE` | 10.0 |
| `ns_headroom_scaling` | Fixed value in the profile request | `False` |

These names identify the baseline configuration interface, not validated tuning recommendations. In this runner, null-space control is disabled. The 10 Nm setting is a secondary-control parameter, not the knee-task moment requirement or the offline seven-joint torque budget.

A reproducible enabled-NS procedure, including complete controller settings, run metadata and acceptance checks, remains to be finalized. Until then, this manual’s execution commands describe the NS-off baseline only; do not change live weights during its replay to turn it into an undocumented tuning test.

After the runner has applied its profile, reported parameters can be inspected from another terminal without changing them:

```bash
ros2 param get /lbr/cartesian_impedance_controller translational_stiffness
ros2 param get /lbr/cartesian_impedance_controller rotational_stiffness
ros2 param get /lbr/cartesian_impedance_controller ns_enabled
ros2 param get /lbr/cartesian_impedance_controller ns_weight_joint_limit
ros2 param get /lbr/cartesian_impedance_controller ns_weight_torque_min
ros2 param get /lbr/cartesian_impedance_controller ns_weight_singularity
```

Record relevant effective settings and compare them with the run manifest. A successful parameter query is not a tracking or controller-performance test. A query before the profile is applied may show different configuration defaults.

<!-- MANUAL-NAV-BEGIN 104 -->

<a id="manual-section-12-topic-6"></a>

<!-- MANUAL-NAV-END 104 -->
### 12.5 Run a short Cartesian replay

General form:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir "<exported-plan-directory>" \
  --duration <short-duration-seconds> \
  --rate 50
```

VV example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/vv_rank1_01 \
  --duration 70 \
  --rate 50
```

IE example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/ie_rank1_01 \
  --duration 70 \
  --rate 50
```

The short duration must be positive and no longer than the task. Seventy seconds is an example, not a universal phase boundary or minimum validation duration.

The runner initializes again with JIC. After successful initialization it asks separately for authorization to activate CIC and replay the selected task. Read this second prompt before proceeding. The task remains anchored to the exported absolute reference; the current pose is not used as a new task origin.

CIC activation is followed by the runner’s baseline parameter request, a static-start hold and replay if the start checks pass. During replay it publishes the Cartesian pose/twist reference, logs feedback and updates RViz visualization. The saved optimizer joint path is a comparison/reference posture, not the CIC’s commanded joint-position trajectory.

Keep `--rate 50` aligned with the 50 Hz reference exported in Section 11. The reviewed runner uses the requested rate in reference-index selection; changing that option alone is not a supported method for slowing down or resampling the task. If another rate is needed, export and verify a matching reference and review the rate/index behavior first.

<!-- MANUAL-NAV-BEGIN 105 -->

<a id="manual-section-12-topic-7"></a>

<!-- MANUAL-NAV-END 105 -->
### 12.6 Inspect the short run before full replay

Locate the new run under `runs/selected_plan/` and retain its directory name. Examine the terminal outcome, `events.jsonl`, `initialization_result.json` and, for replay attempts, `baseline_report.json` and `knee_task_baseline_log.csv`.

Successful replay writes `status: completed` to the baseline report. Initialization-only returns earlier and should not be expected to create the replay CSV or a completed replay report. A run manifest initially saying `created` is not proof that replay completed.

Check the intended design/task, requested duration, recorded controller profile and any failure/fault information. A completed short run is not validation of the remaining task; quantitative tracking assessment is covered in Section 14.

The reviewed baseline uses a 2 s static hold, checks start position/orientation against 0.02 m and 5°, and raises on position error exceeding 0.08 m for 2 s of its clock during replay. These are software checks, not clinical acceptance limits. Fault flags do not all cause an automatic abort; do not treat an empty exception log as proof that every monitored signal was valid.

Do not re-anchor the task or relax these checks to hide a start-pose mismatch. Preserve the failed run for diagnosis.

<!-- MANUAL-NAV-BEGIN 106 -->

<a id="manual-section-12-topic-8"></a>

<!-- MANUAL-NAV-END 106 -->
### 12.7 Full task replay

Only proceed after inspecting the short run. General form:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir "<exported-plan-directory>" \
  --duration <full-task-duration-seconds> \
  --rate 50
```

VV example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/vv_rank1_01 \
  --duration 320 \
  --rate 50
```

IE example:

```bash
python3 scripts/run_selected_plan.py \
  --plan-dir optimizer/output/selected_plans/ie_rank1_01 \
  --duration 320 \
  --rate 50
```

Read the full duration from the exported plan; 320 s applies to these examples. Each invocation starts at the plan’s initial posture and requests authorization again. Allow additional time for initialization, operator prompts and holds; task duration is not a wall-clock completion estimate.

After replay, inspect the full run record and perform the analysis in Section 14. Completion alone does not establish tracking quality.

<!-- MANUAL-NAV-BEGIN 107 -->

<a id="manual-section-12-topic-9"></a>

<!-- MANUAL-NAV-END 107 -->
### 12.8 Completion, interruption and stopping

On the normal path the reviewed runner publishes zero twist and performs a final hold before exiting. Do not assume that the controller is deactivated or the simulation is reset when the Python process ends.

The reviewed error/interruption paths are not a verified emergency-stop mechanism and do not establish automatic controller deactivation or a guaranteed safe hold. Stopping the reference publisher is not equivalent to stopping the controller. Before execution, know how to pause/stop this Gazebo instance and inspect controller state; after an error, inspect that state before issuing another command. This procedure must not be transferred to hardware as a stop strategy.

<!-- MANUAL-NAV-BEGIN 108 -->

<a id="manual-section-12-topic-10"></a>

<!-- MANUAL-NAV-END 108 -->
### 12.9 Execution checkpoint

Preserve separate records for initialization, short replay and full replay. Record the actual plan directory and effective profile alongside the run results. Proceed to final performance claims only after reviewing the logged signals and analysis; the plan’s offline joint room and capability scores are not measurements of the executed motion.


<!-- MANUAL-NAV-BEGIN 109 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 109 -->
<!-- MANUAL-NAV-BEGIN 110 -->

<a id="manual-section-13"></a>

<!-- MANUAL-NAV-END 110 -->
## 13. Run outputs and records
<!-- MANUAL-NAV-BEGIN 111 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-12) · [Next section](#manual-section-14)

<details>
<summary>Topics in this section</summary>

- [13.1 Files to retain](#manual-section-13-topic-1)
- [13.2 Inspect a run](#manual-section-13-topic-2)
- [13.3 Understand the replay CSV](#manual-section-13-topic-3)
- [13.4 Check coverage and flags](#manual-section-13-topic-4)
- [13.5 Keep the evidence needed for analysis](#manual-section-13-topic-5)

</details>

<!-- MANUAL-NAV-END 111 -->

Each runner invocation creates its own directory under `runs/selected_plan/`. Keep initialization-only, short-replay, full-replay and failed attempts separate. The directory name contains a UTC timestamp and requested duration; use the printed run directory to identify the actual attempt rather than relying on which folder sorts last.

All inspection commands in this section are run from the repository root. They read existing output and do not command motion.

<!-- MANUAL-NAV-BEGIN 112 -->

<a id="manual-section-13-topic-1"></a>

<!-- MANUAL-NAV-END 112 -->
### 13.1 Files to retain

| File | Contents and use |
|---|---|
| `manifest.json` | Recorded task/design identity, requested duration, initial posture and declared runner profiles |
| `events.jsonl` | One JSON object per recorded event, including authorizations, initialization and replay outcome |
| `initialization_result.json` | JIC initialization outcome and settling evidence |
| `initialization.csv` | Initialization observations written by the initialization helper |
| `baseline_report.json` | Replay completion or reported failure |
| `knee_task_baseline_log.csv` | Replay time series for the analyzer |

Files depend on how far the attempt progressed. An initialization-only success exits before replay and need not have a replay CSV or completed baseline report. A failed attempt can have only partial output. Do not treat the existence of a run directory, a `created` manifest or a CSV file as proof of successful completion.

The exported plan remains in its separate plan directory. Retain the exact plan path with the run record; do not substitute a later export with a similar name.

<!-- MANUAL-NAV-BEGIN 113 -->

<a id="manual-section-13-topic-2"></a>

<!-- MANUAL-NAV-END 113 -->
### 13.2 Inspect a run

General form:

```bash
python3 -m json.tool "<run-directory>/manifest.json"
python3 -m json.tool "<run-directory>/initialization_result.json"
```

For a replay attempt, also inspect:

```bash
python3 -m json.tool "<run-directory>/baseline_report.json"
```

These commands apply to both IE and VV. Substitute the directory printed by the relevant invocation. Read `events.jsonl` chronologically; it is JSON Lines, not a single JSON document to pass unchanged to `python3 -m json.tool`.

For a successful replay, look for initialization success, static-hold success and `baseline_replay_completed`, together with `baseline_report.json` status `completed`. For a failed attempt, retain its error and the available logs even if a later retry succeeds.

A run manifest’s recorded profile describes the runner’s declared settings, not a complete dump of every effective controller parameter. If settings were queried during the test, retain those observations with their execution stage. Values queried after initialization-only are before the runner applies its CIC replay profile and can legitimately differ from the replay settings.

<!-- MANUAL-NAV-BEGIN 114 -->

<a id="manual-section-13-topic-3"></a>

<!-- MANUAL-NAV-END 114 -->
### 13.3 Understand the replay CSV

| Column group | Interpretation |
|---|---|
| `simulation_time_s`, `task_time_s` | Logged clock value and progress along the requested task |
| `phase_id`, `phase_name` | Phase identity and phase kind associated with the sampled task time |
| `reference_ee_position_*`, `reference_ee_quaternion_*` | Published EE reference in the robot base frame |
| `reference_twist_linear_*`, `reference_twist_angular_*` | Published reference twist components |
| `actual_ee_position_*`, `actual_ee_quaternion_*` | EE pose received from the Cartesian controller |
| `actual_tibia_position_*`, `actual_tibia_quaternion_*` | Tibia pose reconstructed from measured joints using robot FK and the attachment transform |
| `lbr_A1` through `lbr_A7` | Recorded joint positions in radians |
| `lbr_A*_velocity`, `lbr_A*_reference`, `lbr_A*_room_rad` | Recorded velocity, interpolated optimizer posture and signed room to the nearest model joint limit |
| `limiting_joint` | Zero-based index of the joint with the smallest recorded room |
| `commanded_torque_1` through `commanded_torque_7` | Commanded controller torque components, not measured knee loads |
| `secondary_torque_1` through `secondary_torque_7` | Recorded secondary/null-space torque components |
| `reference_age_s`, `fault_flags` | Runner diagnostic age field and semicolon-separated flags |

Positions use metres, quaternions use x/y/z/w component order, and joint positions use radians. Read torque and velocity units as Nm and rad/s respectively.

The controller EE pose and joint-derived tibia pose are different recorded sources. Rows are assembled sequentially and do not guarantee that pose, joint and torque samples are simultaneous. A discrepancy between controller-derived and joint-FK-derived tibia positions is therefore a consistency diagnostic, not automatically a physical tracking error.

The field named `reference_age_s` is computed from the receipt time of measured CIC pose feedback in the reviewed runner. It is not a direct measurement of how old the controller’s reference command is. Interpret it only with the runner’s timestamp convention and clock configuration understood.

The optimizer joint reference is a posture comparison, not a joint-position command issued by CIC. Recorded joint room must not be assumed to equal the optimizer path’s room once Cartesian control is active.

<!-- MANUAL-NAV-BEGIN 115 -->

<a id="manual-section-13-topic-4"></a>

<!-- MANUAL-NAV-END 115 -->
### 13.4 Check coverage and flags

Before analyzing performance, check:

- The run refers to the intended task, design and requested duration.
- The baseline report records completion, or clearly identifies failure.
- Task timestamps are finite and strictly increasing, with no resets or duplicates.
- A completed run reaches the requested task time. A 70 s replay does not cover the 320 s task.
- Required pose data are finite and torque/secondary-torque signals are available where expected.
- Any fault flags are understood rather than ignored.

The reviewed runner can record `position_error`, `stale_reference`, `invalid_commanded_torque` and `invalid_secondary_torque`. Their presence needs inspection; not every flag causes an automatic abort. A completed report does not mean every flag was absent.

Do not infer controller-loop frequency from CSV row count. Reference sampling, publication and sequential logging are distinct. An exported 50 Hz reference does not require exactly one CSV row per reference sample. The analyzer reports observed logging intervals and uses actual task timestamps for its time-weighted statistics.

<!-- MANUAL-NAV-BEGIN 116 -->

<a id="manual-section-13-topic-5"></a>

<!-- MANUAL-NAV-END 116 -->
### 13.5 Keep the evidence needed for analysis

For each run, retain:

1. The whole run directory, including failed-attempt records where relevant.
2. The exact exported plan directory used.
3. The simulation/launch condition and any separately observed effective controller settings.
4. The later analyzer output in a separate analysis directory.

When running the analyzer, supply the run directory and plan directory explicitly. Do not rely solely on the current run manifest’s `plan_dir`: the reviewed writer can record a campaign-parent location rather than the actual exported bundle path. Section 14 gives the analyzer commands and interpretation checks.


<!-- MANUAL-NAV-BEGIN 117 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 117 -->
<!-- MANUAL-NAV-BEGIN 118 -->

<a id="manual-section-14"></a>

<!-- MANUAL-NAV-END 118 -->
## 14. Analyze a recorded run
<!-- MANUAL-NAV-BEGIN 119 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-13) · [Next section](#manual-section-15)

<details>
<summary>Topics in this section</summary>

- [14.1 Select the run and its plan](#manual-section-14-topic-1)
- [14.2 Generate the report](#manual-section-14-topic-2)
- [14.3 Read the output](#manual-section-14-topic-3)
- [14.4 Inspect in this order](#manual-section-14-topic-4)
- [14.5 Interpret the principal metrics](#manual-section-14-topic-5)
- [14.6 Distinguish tracking, source consistency and reference consistency](#manual-section-14-topic-6)
- [14.7 Optional controls](#manual-section-14-topic-7)
- [14.8 Record the conclusion](#manual-section-14-topic-8)

</details>

<!-- MANUAL-NAV-END 119 -->

Use `scripts/analyze_selected_knee_run.py` to evaluate a replay from its recorded CSV and the exported plan actually used. It is an offline tool: ROS and Gazebo do not need to be running, and the analyzer issues no robot commands.

Analyze short and full runs separately. A successful 70 s analysis describes only those 70 s, not the complete 320 s task.

<!-- MANUAL-NAV-BEGIN 120 -->

<a id="manual-section-14-topic-1"></a>

<!-- MANUAL-NAV-END 120 -->
### 14.1 Select the run and its plan

The required inputs are:

- A run directory containing `knee_task_baseline_log.csv` and the available runner reports/metadata.
- The exact exported plan directory containing `plan.json` and `reference.npz`.

Always pass `--plan-dir` explicitly. Do not infer the plan from the latest export or rely on the run manifest’s recorded plan location alone.

The analyzer checks design identity when recorded and verifies the reference hash when supplied by the plan. It rejects invalid required poses, non-increasing task timestamps and times outside the reference bounds. If an input check fails, investigate the recorded data rather than deleting rows, renormalizing timestamps or editing provenance to make the command pass.

<!-- MANUAL-NAV-BEGIN 121 -->

<a id="manual-section-14-topic-2"></a>

<!-- MANUAL-NAV-END 121 -->
### 14.2 Generate the report

Run from the repository root. General form:

```bash
python3 scripts/analyze_selected_knee_run.py \
  --run-dir "<recorded-run-directory>" \
  --plan-dir "<exported-plan-directory>" \
  --out "<new-analysis-output-directory>"
```

VV example:

```bash
python3 scripts/analyze_selected_knee_run.py \
  --run-dir "runs/selected_plan/<VV_RUN_DIRECTORY>" \
  --plan-dir optimizer/output/selected_plans/vv_rank1_01 \
  --out "runs/selected_plan/<VV_RUN_DIRECTORY>/analysis_01"
```

IE example:

```bash
python3 scripts/analyze_selected_knee_run.py \
  --run-dir "runs/selected_plan/<IE_RUN_DIRECTORY>" \
  --plan-dir optimizer/output/selected_plans/ie_rank1_01 \
  --out "runs/selected_plan/<IE_RUN_DIRECTORY>/analysis_01"
```

Replace the run-directory placeholders and example plan names with the actual pair. Do not rename existing artifacts to match the commands.

If `--out` is omitted, the default is `<run-directory>/analysis_v2`. The analyzer permits an existing output directory and can overwrite its files. Specify a fresh output directory when preserving a previous analysis or changing options.

The analyzer uses NumPy, SciPy and Matplotlib, with no pandas requirement. Start with static plots. GIF output is optional and additionally requires Pillow; append `--gif` if needed. `--fps` and `--animation-seconds` control playback, not task timing or statistical calculations.

<!-- MANUAL-NAV-BEGIN 122 -->

<a id="manual-section-14-topic-3"></a>

<!-- MANUAL-NAV-END 122 -->
### 14.3 Read the output

On successful completion, the console prints the output location, principal tracking metrics, figure count and warning count. Open `report.html` in a browser for the report with embedded figures; it can be read without a running simulation.

| Output | Purpose |
|---|---|
| `report.html` | Self-contained report with figures and numeric metadata |
| `report.md` | Text summary, recorded settings and limitations |
| `run_summary_v2.json` | Machine-readable metrics, input hashes, time coverage and warnings |
| `sample_metrics.csv` | Error series at logged task times |
| `phase_metrics.csv` | Tracking metrics by contiguous logged phase |
| `joint_metrics.csv` | Per-joint statistics for available signals |
| `model_metrics.csv` | Subsampled model-derived diagnostics, when available |
| PNG figures | Tracking, phase, joint, consistency, geometry and diagnostic plots |
| `motion.gif` | Optional replay animation |

The number of generated figures depends on the available inputs and optional diagnostics; do not require a fixed figure count to accept process completion. Optional plots can be unavailable even when tracking metrics are produced. Read the warnings to understand what was omitted.

General summary inspection:

```bash
python3 -m json.tool "<analysis-output-directory>/run_summary_v2.json"
```

<!-- MANUAL-NAV-BEGIN 123 -->

<a id="manual-section-14-topic-4"></a>

<!-- MANUAL-NAV-END 123 -->
### 14.4 Inspect in this order

1. Confirm task, design, plan identity and runner outcome.
2. Confirm analyzed start/end times and duration. Inspect logging intervals and any data-validity warnings.
3. Inspect EE position and orientation tracking, including peaks and their task times.
4. Inspect tibia-origin tracking and the controller-versus-FK pose-source consistency plots.
5. Inspect phase comparisons and worst-error windows rather than relying on one overall RMS value.
6. Inspect joint positions, margins, velocity, commanded torque and secondary torque where recorded.
7. Read all limitations before making performance claims or comparing another run.

A completed analysis is not an automatic tracking PASS. The tool does not supply clinical acceptance thresholds or certify safety.

<!-- MANUAL-NAV-BEGIN 124 -->

<a id="manual-section-14-topic-5"></a>

<!-- MANUAL-NAV-END 124 -->
### 14.5 Interpret the principal metrics

| Metric | Meaning |
|---|---|
| `ee_position_mm` | Magnitude of controller EE position minus the logged EE reference, in mm |
| `ee_orientation_deg` | Geodesic orientation difference between controller EE pose and logged reference, in degrees |
| `tibia_fk_position_mm` | Joint-FK-derived tibia origin versus the exported task reference interpolated at logged task time |
| `tibia_fk_orientation_deg` | Corresponding tibia orientation difference |
| `controller_vs_fk_tibia_mm` | Consistency difference between tibia positions derived from the two pose sources |
| `published_vs_scheduled_ee_mm` | Logged published EE reference versus the interpolated exported schedule |
| `published_vs_scheduled_orientation_deg` | Corresponding reference-orientation discrepancy |

The main report presents sample RMS, time-weighted RMS and maximum error. Use time-weighted RMS as the primary aggregate when sampling is uneven. It integrates squared error over adjacent finite observations using the recorded task times. `integration_coverage_s` reports the contributing interval duration; missing observations are not bridged. A long interval with finite values at both ends still contributes through trapezoidal interpolation, so inspect logging gaps as well.

`sample_p95` and empirical error distributions are sample-weighted, not time-weighted. Maximum error and `max_at_task_s` identify the worst recorded observation; they cannot describe unobserved behavior between samples.

Orientation errors use rotation differences, not differences between quaternion components or an assumed anatomical Euler sequence. Their plotted components are frame-specific diagnostics, not validated clinical joint angles.

<!-- MANUAL-NAV-BEGIN 125 -->

<a id="manual-section-14-topic-6"></a>

<!-- MANUAL-NAV-END 125 -->
### 14.6 Distinguish tracking, source consistency and reference consistency

The controller-reported EE pose and joint-FK tibia pose are not guaranteed to come from simultaneous observations. Inspect the pose-source consistency figures before assigning all tibia error to physical task tracking.

A rigid attachment also makes tibia-origin displacement sensitive to EE orientation error. The attachment-error figure separates the translation and lever-arm orientation contributions for the same pose source. Their vector contributions can reinforce or cancel; their norms should not be added as independent scalar errors.

The logged published reference and continuously interpolated exported schedule can differ slightly because publication uses reference indices. Large discrepancies need investigation of plan identity, timestamps and rate/index mapping, not automatic blame on the controller.

<!-- MANUAL-NAV-BEGIN 126 -->

<a id="manual-section-14-topic-7"></a>

<!-- MANUAL-NAV-END 126 -->
### 14.7 Optional controls

| Option | Use and limitation |
|---|---|
| `--start`, `--end` | Inclusive task-time crop; excludes data from the reported window, not a repair for invalid full-log timestamps |
| `--urdf` | Explicit URDF for model diagnostics; otherwise the exported model is used if available |
| `--base-frame`, `--ee-frame` | Model diagnostic frames; use conventions matching the run |
| `--model-step` | Diagnostics every N logged samples; default 10, not full-resolution model evaluation |
| `--length-scale` | Angular Jacobian scaling length; default 0.35 m, needed to interpret the scaled singular values/condition number |
| `--effort-limits` | Seven verified controller effort limits, A1–A7, for the utilization comparison |
| `--gif`, `--fps`, `--animation-seconds` | Optional animation generation and playback settings |

If verified controller effort limits are unavailable, do not substitute the optimizer’s provisional torque budget and label it measured controller headroom. Without supplied limits, available URDF nominal effort values are labeled accordingly; they are not proof of effective controller clipping.

Model-derived FK, Jacobian, condition and manipulability diagnostics are not controller telemetry, force-capacity validation or collision checks. The analyzer does not recompute the optimizer’s task-wrench capacity along the executed trajectory.

Use a fresh analysis output for each crop or option change, and retain the full-window analysis. A cropped interval cannot establish full-task performance.

<!-- MANUAL-NAV-BEGIN 127 -->

<a id="manual-section-14-topic-8"></a>

<!-- MANUAL-NAV-END 127 -->
### 14.8 Record the conclusion

For a reported result, state the task/design and plan identity, run duration actually analyzed, relevant controller profile, time-weighted tracking errors, maxima and important warnings. Keep short-run and full-run conclusions separate.

The log does not provide measured external knee wrench, contact force, continuous clearance, projector leakage or patient-safety evidence. Commanded joint torque is not a measured knee moment. Do not infer these quantities from tracking plots or use an absence of warnings as a safety certificate.

Preserve the input run, exported plan and analysis together. Resolve input/coverage issues before performance comparisons; retain unsuccessful attempts rather than discarding them from the test record.


<!-- MANUAL-NAV-BEGIN 128 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 128 -->
<!-- MANUAL-NAV-BEGIN 129 -->

<a id="manual-section-15"></a>

<!-- MANUAL-NAV-END 129 -->
## 15. Essential reference and troubleshooting
<!-- MANUAL-NAV-BEGIN 130 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-14) · [Next section](#manual-section-16)

<details>
<summary>Topics in this section</summary>

- [15.1 Frame and attachment reference](#manual-section-15-topic-1)
- [15.2 Common problems](#manual-section-15-topic-2)

</details>

<!-- MANUAL-NAV-END 130 -->

The operational workflow ends with the run analysis in Section 14. The following references are for checking conventions and resolving common problems; they do not add further pipeline stages.

<!-- MANUAL-NAV-BEGIN 131 -->

<a id="manual-section-15-topic-1"></a>

<!-- MANUAL-NAV-END 131 -->
### 15.1 Frame and attachment reference

`X_AB` maps coordinates expressed in frame B into frame A. Distinguish the direction of the mapping from the physical location of the two frames.

| Symbol | Meaning |
|---|---|
| B | Robot base, `lbr_link_0` |
| E | Robot end effector, `lbr_link_ee` |
| F | Fixed femur-reference frame for the task |
| T | Tibia frame; its +x axis runs along the simplified tibia |
| `X_BF` | Femur-reference placement relative to the robot base |
| `X_FT(t)` | Required tibia pose relative to the femur reference |
| `A = X_ET` | Attachment transform mapping tibia coordinates into EE coordinates |
| `X_TE = inverse(A)` | Inverse attachment transform |

The compositions used by this workflow are:

```text
Required tibia:       X_BT(t) = X_BF @ X_FT(t)
Required EE:          X_BE(t) = X_BF @ X_FT(t) @ X_TE
Joint-FK tibia:       X_BT_actual(t) = FK(q_measured(t)) @ A
```

The task wrenches are ordered `[Fx, Fy, Fz, Mx, My, Mz]`, expressed in T and referred to the T origin, with action `robot_on_tibia`. Keep both the expression frame and moment origin explicit when interpreting a vector. The examples use alternative signed pure moments, not measured contact forces.

<!-- MANUAL-NAV-BEGIN 132 -->

<a id="manual-section-15-topic-2"></a>

<!-- MANUAL-NAV-END 132 -->
### 15.2 Common problems

| Symptom | Action |
|---|---|
| New-output-directory refusal | Preserve the existing attempt and choose a new output name; use the same directory only where the tool explicitly supports resume. |
| Campaign source/input hash mismatch | Restore the original inputs for a legitimate resume, or start a separate campaign for changed inputs. Do not rewrite recorded hashes. |
| Reviewer reports a selected trajectory outside the campaign after a rename | Restore the campaign’s original absolute location. Check the destination first; do not merge or overwrite another directory. |
| `complete_no_eligible_winner` | Inspect `ranking_guarded/path_scores.csv` and the recorded extra-room threshold. Collision acceptance alone does not imply ranking eligibility. |
| Intermittent JIC measured-settling timeout on successive runs | Stop the run, shut down the existing Gazebo launch and relaunch before retrying, as described in Section 12. |
| CIC gains queried after initialization-only differ from the replay profile | The CIC profile has not yet been applied by that invocation. Check reported settings after the runner configures CIC, without changing them during the test. |
| Analyzer reports invalid timestamps, reference identity or required poses | Check that the run and plan are the correct pair, and retain the error/data. Do not edit the log to manufacture a valid result. |

For any failed stage, retain its output and exact error before retrying. Repeated failures should be investigated rather than bypassed by progressively relaxing the task or acceptance settings.

<!-- MANUAL-NAV-BEGIN 133 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 133 -->
<!-- MANUAL-NAV-BEGIN 134 -->

<a id="manual-section-16"></a>

<!-- MANUAL-NAV-END 134 -->
## 16. Joint reserve and ranking eligibility
<!-- MANUAL-NAV-BEGIN 135 -->

[Contents](#manual-navigation) · [Previous section](#manual-section-15)

<!-- MANUAL-NAV-END 135 -->

These terms describe different mechanisms. Read the values for an existing result from its reports and ranking manifest rather than assuming that every run used the same policy.

| Term | Operational meaning in the reviewed workflow |
|---|---|
| Hard-limit room | Smallest distance to a model joint-position limit over all joints and saved path nodes |
| Base reserve | The 5° inset used by the current guarded workflow; repeating the same restriction across stages does not add more reserves |
| Extra room | Hard-limit room minus the base reserve |
| Ranking eligibility | Requires at least 2° extra room in the campaign examples: approximately 7° total hard-limit room |
| `comfort_extra_room_deg` | Soft score-shaping scale; the configured 10° is not an additional hard requirement |
| Random-seed inset | Sampling inside the reserved interval; it does not guarantee that the solved path retains the same additional room |
| Initial-solution distinctness | A separate 5° criterion for distinguishing IK branches; not clearance from joint limits |

For the 5° reserve and 2° eligibility buffer:

```text
Saved-path hard-limit room = 5.2° -> extra room = 0.2° -> not eligible
Saved-path hard-limit room = 7.0° -> extra room = 2.0° -> meets the room guard
```

Other prerequisites, including audit and sampled collision acceptance, still apply. A large capability score cannot bypass the eligibility filter, and the 10° comfort scale must not be added to the 7° threshold.

The current guarded ranker requires an evaluation reserve of exactly 5°. Do not assume that a larger reserve accepted by an evaluator option is automatically supported by this ranking policy.

These are checks on the saved optimizer path, not automatic guarantees for the executed Cartesian-control trajectory. Assess executed joint room from the recorded joints using the same model limits. Model margins and nominal capacity are not hardware protection or a clinical safety certificate.
<!-- MANUAL-NAV-BEGIN 136 -->

[Back to contents](#manual-navigation)

<!-- MANUAL-NAV-END 136 -->
