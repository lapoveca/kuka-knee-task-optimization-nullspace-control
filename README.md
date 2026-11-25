# KUKA Knee Task Optimization and Null-Space Control

Personal contribution to the BARR research project on robot-assisted knee
assessment and rehabilitation, developed within the Honours Master’s Programme
(HPM) at TU Delft.

The project combines offline placement and attachment search with joint and
Cartesian impedance control for the KUKA LBR Med 14. The documented execution
workflow uses ROS 2 Jazzy and Gazebo.

## Start here

**[Read the full pipeline manual](docs/PIPELINE_MANUAL.md)**

The manual covers task preparation, configuration, visual review, optimizer
campaigns, ranking and rescoring, selected-plan export, Gazebo replay and run
analysis. It includes general commands and internal–external rotation (IE) and
varus–valgus (VV) examples.

## Workflow

```text
Motion specification + OpenSim model
  -> compiled motion and finalized task envelope
  -> physical/search configuration and visual review
  -> proposal generation and pointwise IK screening
  -> whole-task path evaluation and independent audit
  -> sampled collision checking and guarded ranking
  -> campaign review and selected-plan export
  -> JIC initialization and Cartesian reference replay in Gazebo
  -> offline run analysis
```

The optimizer produces model-based results; it does not command the robot.
The selected-plan runner initializes the robot with joint impedance control
(JIC), then publishes an absolute end-effector reference for Cartesian
impedance control (CIC). The documented runner baseline disables null-space
secondary control; controller capabilities and the baseline execution profile
must not be treated as the same configuration.

## Repository layout

| Path | Contents |
|---|---|
| `docs/PIPELINE_MANUAL.md` | Practical end-to-end instructions |
| `docs/figures/` | Figures used by the manual |
| `optimizer/` | Placement/attachment generation, IK screening, path evaluation, audit, collision and ranking |
| `optimizer/compilation/` | Coordinate-schedule compilation and task-envelope finalization |
| `optimizer/configs/` | Task specifications, physical geometry, placement domain, nominal torque budget and scoring policy |
| `optimizer/inputs/task_envelopes/` | Included finalized task inputs |
| `optimizer/models/` | Robot model used by the offline workflow |
| `optimizer/visualizers/` | Task, placement-domain and campaign visualizers |
| `scripts/` | Selected-plan exporter, runner, analyzer and homing visualization |
| `integration/` | Shared initialization and recording helpers |
| `controller/` | Repository copy of the impedance-control ROS package, including null-space extensions |

Campaign outputs, exported plans, execution logs, analysis outputs and compiled
motion intermediates are excluded from the intended publication tree. Figures
supporting the manual and the included finalized task envelope are retained.

## Main entry points

Run offline compilation, campaign and visualization commands from `optimizer/`.
Run the following integration tools from the repository root:

- `scripts/export_selected_knee_plan.py` — package a reviewed selection.
- `scripts/run_selected_plan.py` — initialize and replay an exported plan.
- `scripts/analyze_selected_knee_run.py` — analyze a recorded replay offline.

Follow the manual for prerequisites, input paths, controller state and operator
confirmations. A fresh checkout does not include an already optimized or
exported plan.

The repository’s `controller/` copy contains `COLCON_IGNORE`. It is not built
automatically as part of the surrounding workspace. The documented local setup
uses a separate live `lbr_impedance_control` package; editing the repository
copy alone does not update the installed controller.

## Scope and limitations

The documented execution procedure is for Gazebo, not a hardware or clinical
use procedure. The tibia geometry is simplified, capability estimates use a
nominal torque budget, and collision acceptance uses sampled checks. Results
do not establish continuous collision freedom, dynamic feasibility, verified
hardware capacity, clinical safety or global optimality.

Offline path quality and executed tracking performance are evaluated separately.
A completed replay is not, by itself, a validated tracking result.

This repository does not contain the complete BARR project, clinical datasets,
private supervisor material or the complete work of other project members.

## Attribution

The controller work builds on
[`lbr_impedance_control`](https://github.com/sklevering/lbr_impedance_control)
by S. Klevering. The project contribution focuses on null-space control,
offline task/placement evaluation and integration of optimizer-selected plans
with the execution and analysis workflow.

Retain the licensing and attribution notices supplied with the controller code.
