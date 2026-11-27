# BARR KUKA — Installation and Quickstart

**Platform:** Ubuntu 24.04 · ROS 2 Jazzy · KUKA LBR Med 14 · Gazebo simulation only · gravity off · null-space (NS) baseline off.

This is the executive summary of [PIPELINE_MANUAL.md](PIPELINE_MANUAL.md) (keep both files in `docs/`). It gets you from a fresh machine to a first analyzed Gazebo run, then shows how to launch the full-size search. It tells you *what to type and why*. The full manual explains the theory, every output file and every option.

**Software or documentation, not clinical.** Everything here is offline planning and Gazebo simulation. A completed run is not a validated result, a safety claim or permission to use hardware ([Manual §0 — Read this first](PIPELINE_MANUAL.md#manual-section-0)).

> **Note on manual links:** the full manual uses collapsible sections. If clicking a link opens the manual but does not scroll to the section, use the section number and title in the link text to find it (e.g. search for “4.3 Select the moment axis”).

## Contents

- [1. How to use this guide](#1-how-to-use-this-guide)
- [2. Install on a new machine](#2-install-on-a-new-machine)
- [3. Verify the environment](#3-verify-the-environment)
- [4. Choose and prepare a task](#4-choose-and-prepare-a-task)
- [5. Configure and visualize](#5-configure-and-visualize)
- [6. Run the quick campaign](#6-run-the-quick-campaign)
- [7. Review and export a plan](#7-review-and-export-a-plan)
- [8. Replay in Gazebo](#8-replay-in-gazebo)
- [9. Analyze each run](#9-analyze-each-run)
- [10. Run the full campaign](#10-run-the-full-campaign)
- [11. Quick troubleshooting](#11-quick-troubleshooting)
- [12. Record what you ran](#12-record-what-you-ran)

## 1. How to use this guide

**Run each block on its own, read its output, and stop at the first error.** The blocks are not one unattended script. Each block starts with its own `cd`, so you can paste it into a fresh terminal without remembering variables.

### Paths used throughout

| Name | Location |
|---|---|
| Workspace | `~/ros2_ws` |
| Project repository | `~/ros2_ws/src/kuka-knee-task-optimization-nullspace-control` |
| Optimizer (most commands run here) | `<repository>/optimizer` |
| Live controller package | `~/ros2_ws/src/lbr_impedance_control` |
| OpenSim model (only for recompiling a task) | `~/ros2_ws/src/mechanical_knee_testbed_cbl.osim` |

**If `~/ros2_ws` already holds a working installation, do not overwrite or rename it.** A built colcon workspace contains absolute paths, so moving it can break it. Choose a different folder name for the new workspace and replace `ros2_ws` with it in every command of this guide (find-and-replace works). All commands here use the same name consistently, so one replacement is enough. The mesh check in Step 3 is workspace-name independent.

### Two terminals, two Python rules

- **Optimizer, visualizers, export and runner:** use `/usr/bin/python3` in a terminal where `/opt/ros/jazzy` and the workspace are sourced. Do not activate Conda in these terminals.
- **Task recompilation (Step 4C only):** the same `/usr/bin/python3` works if it can `import opensim`. Step 4C checks this first.

### Task shorthand used in this guide

| Shorthand | VV (varus–valgus) | IE (internal–external rotation) |
|---|---|---|
| Task ID | `varus_valgus_motion` | `internal_external_rotation_motion` |
| Envelope directory | `inputs/task_envelopes/varus_valgus` | `inputs/task_envelopes/internal_external_rotation` |
| Moment axis | `y` | `x` |
| Required peak moment | 10 Nm | 5 Nm |
| Campaign directory | `output/vv_quick_01` | `output/ie_quick_01` |
| Review directory | `output/vv_quick_01_review` | `output/ie_quick_01_review` |
| Exported plan | `optimizer/output/selected_plans/vv_quick_01_rank1` | `optimizer/output/selected_plans/ie_quick_01_rank1` |
| Quick-campaign settings | `--placements-per-arm 2 --rng-seed 43` | `--placements-per-arm 1 --rng-seed 42` |
| Task duration | 320 s | 320 s |

Throughout, `<TASK>` means one of the two columns above; substitute consistently.

### Reading the manual links

Links named “Manual §N — Title” point to the matching section of the full manual. If the browser does not scroll (the manual uses collapsible sections), search for the section title.

## 2. Install on a new machine

**Skip this step if the workspace is already built and verified.** For an existing build, go straight to [Step 3](#3-verify-the-environment).

This step installs ROS 2 Jazzy, clones three repositories, imports the FRI/description dependencies, applies the simulation patch, overlays the project controller and builds. Do these sub-steps in order.

### 2.1 ROS and tooling

Install ROS 2 Jazzy following the [official Jazzy Ubuntu instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), including `ros-dev-tools`. Also install these packages used by the optimizer and Gazebo:

```bash
sudo apt update
sudo apt install \
  ros-jazzy-desktop ros-dev-tools git build-essential cmake \
  python3-rosdep python3-vcstool python3-colcon-common-extensions \
  python3-numpy python3-scipy python3-matplotlib python3-pil \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-pinocchio ros-jazzy-coal
```

If apt cannot resolve a package, stop and inspect your configured repositories. Do not install a similarly named Python package to get around it.

### 2.2 Clone the repositories

The stack is pinned to the revision on which the simulation patch was validated; the latest branch is not a verified match. Use a **clean terminal** (no Conda, no other workspace sourced):

```bash
source /opt/ros/jazzy/setup.bash
mkdir "$HOME/ros2_ws" && mkdir "$HOME/ros2_ws/src" &&
cd "$HOME/ros2_ws/src" &&
git clone https://github.com/lapoveca/kuka-knee-task-optimization-nullspace-control.git &&
git clone https://github.com/sklevering/lbr_impedance_control.git &&
git clone https://github.com/lbr-stack/lbr_fri_ros2_stack.git &&
git -C lbr_fri_ros2_stack checkout --detach dab3f7561e8a2cbefccd48b5edaf1a1663a8c6d9 &&
vcs import . --skip-existing < lbr_fri_ros2_stack/lbr_fri_ros2_stack/repos-fri-2.7.yaml
```

`mkdir` fails on purpose if the workspace already exists. The import adds the FRI 2.7 client and the robot-description packages.

### 2.3 Patch the stack

The stack needs the project's Gazebo patch (controller registration and effort command interfaces). The patch is included in the project repository at the path below; it was generated from the verified working stack and round-trip-verified against a clean `dab3f756` checkout.

```bash
cd "$HOME/ros2_ws/src" &&
PATCH="$PWD/kuka-knee-task-optimization-nullspace-control/docs/patches/lbr_stack_gazebo_dab3f756.patch" &&
test -s "$PATCH" &&
git -C lbr_fri_ros2_stack apply --check "$PATCH" &&
git -C lbr_fri_ros2_stack apply "$PATCH" &&
git -C lbr_fri_ros2_stack diff --stat
```

Expect two changed files. Trailing-whitespace warnings are harmless; do not use `--whitespace=fix`.

### 2.4 Overlay the project controller

The upstream `lbr_impedance_control` clone does not contain the project's null-space interfaces and launch configuration. The repository keeps a copy in `controller/` (ignored by colcon via `COLCON_IGNORE`). Copy it once into the clean live package, without the `COLCON_IGNORE` marker:

```bash
cd "$HOME/ros2_ws/src" && (
  set -e
  test -d lbr_impedance_control/.git
  test -z "$(git -C lbr_impedance_control status --porcelain)"
  test ! -e lbr_impedance_control/COLCON_IGNORE
  cd kuka-knee-task-optimization-nullspace-control/controller
  test -f COLCON_IGNORE
  cp -a CMakeLists.txt package.xml LICENSE.md lbr_impedance_control.xml \
    action msg include src config launch worlds ../../lbr_impedance_control/
)
```

Never repeat this on a package you have since modified. The live package (`src/lbr_impedance_control`) is what Gazebo uses; editing only `controller/` changes nothing at run time. [Manual §2 — Prerequisites and environment](PIPELINE_MANUAL.md#manual-section-2) explains this ownership split (repository snapshot versus live package).

### 2.5 Build

Run the build in a terminal sourced only from `/opt/ros/jazzy`. Initialize rosdep once if needed (`sudo rosdep init`, then `rosdep update`).

```bash
cd "$HOME/ros2_ws" && colcon list
```

`lbr_impedance_control` must appear exactly once, at `src/lbr_impedance_control`. Then:

```bash
cd "$HOME/ros2_ws" &&
rosdep install --from-paths src --ignore-src --rosdistro jazzy &&
colcon build --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The build took roughly two to three minutes on the development machine with dependencies already present; expect longer on a first install. Keep the default isolated install layout (do not add `--merge-install`).

## 3. Verify the environment

**Purpose:** prove that the overlay, controller interfaces, Python libraries and collision meshes all come from this workspace before spending time on a campaign. Use a fresh terminal.

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/ros2_ws/install/setup.bash" &&
ros2 pkg prefix lbr_impedance_control &&
ros2 pkg prefix lbr_med14_r820_description &&
ros2 pkg prefix lbr_ros2_control &&
/usr/bin/python3 -c 'from lbr_impedance_control.action import JointTrajectoryExecution; from lbr_impedance_control.msg import NullspaceDiagnostics; print("Controller interfaces OK")'
```

All three prefixes must be inside your new workspace's `install/` folder.

**Controller registration check.** This proves the stack patch was applied and the build picked it up. It must pass before you launch Gazebo.

```bash
grep -q 'type: lbr_impedance_control/JointImpedanceController' \
  "$HOME/ros2_ws/install/lbr_ros2_control/share/lbr_ros2_control/config/controllers/gazebo.yaml" &&
grep -q 'type: lbr_impedance_control/CartesianImpedanceController' \
  "$HOME/ros2_ws/install/lbr_ros2_control/share/lbr_ros2_control/config/controllers/gazebo.yaml" &&
echo "Controller registration OK"
```

If this fails, the patch in Step 2.3 did not apply or the build did not pick it up. Stop before launching Gazebo and re-check Step 2.3.

Then check the optimizer's Python libraries and the collision-mesh resolution. **The `cd` line is part of the block**: the optimizer modules must be importable from `optimizer/`.

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 - <<'PY'
import os
from pathlib import Path
import numpy, scipy, matplotlib, pinocchio, coal
from robot_model import RobotModel
from tibia_collision import DEFAULT_PACKAGE_DIR, TibiaCollisionChecker

expected = None
for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
    share = Path(prefix).expanduser() / 'share'
    if prefix and (share / 'lbr_med14_r820_description' / 'package.xml').is_file():
        expected = share.resolve()
        break
if expected is None:
    raise SystemExit('STOP: lbr_med14_r820_description is not on AMENT_PREFIX_PATH; source the workspace.')
if DEFAULT_PACKAGE_DIR.resolve() != expected:
    raise SystemExit(f'STOP: collision default {DEFAULT_PACKAGE_DIR} differs from sourced package {expected}')

# Meshes may be symlinks into src/ under --symlink-install; validate against
# the workspace root, not the share dir, so the check works for both layouts.
ws_root = expected.parents
checker = TibiaCollisionChecker(RobotModel())
meshes = [Path(g.meshPath).resolve(strict=True) for g in checker.geom.geometryObjects if g.meshPath]
if len(meshes) != 8 or any(not m.is_relative_to(ws_root) for m in meshes):
    raise SystemExit(f'STOP: expected 8 meshes under the workspace {ws_root}; found {len(meshes)}')
print(f'8 meshes verified under the workspace: {ws_root}')
PY
```

Expected last line: `8 meshes verified under the workspace: …/ros2_ws`.

| Symptom | Meaning and action |
|---|---|
| `No module named 'robot_model'` | You are not in `optimizer/`. Check `pwd`; do not install a package or edit `PYTHONPATH`. |
| Another missing import | Fix the package named in the traceback in this same sourced terminal. For Pinocchio/Coal check `apt-cache policy ros-jazzy-pinocchio ros-jazzy-coal`. |
| `collision default … differs from sourced package` | An old overlay is still sourced, or the checkout lacks the portable mesh resolver. Source only the intended workspace; the committed resolver reads `AMENT_PREFIX_PATH`. |
| `Controller registration OK` missing | The stack patch did not apply or the build did not pick it up. Re-check Step 2.3. |

## 4. Choose and prepare a task

**Purpose:** the optimizer needs a *task envelope*: the required knee motion, sampled in time, plus the moment the robot must be able to apply.

**Both example envelopes are already compiled and finalized in this repository:**

| Task | Ready-made envelope | Moment axis | Required moment |
|---|---|---|---|
| Varus–valgus (VV) | `inputs/task_envelopes/varus_valgus` | `y` | 10 Nm |
| Internal–external rotation (IE) | `inputs/task_envelopes/internal_external_rotation` | `x` | 5 Nm |

**If you only want to run one of the two examples, go directly to [Step 5](#5-configure-and-visualize).** No OpenSim model is needed to use a ready-made envelope.

### 4A. Use a ready-made envelope

Pick the task you want and note its envelope directory from the table above. Then continue to Step 5.

- **VV:** use `inputs/task_envelopes/varus_valgus`.
- **IE:** use `inputs/task_envelopes/internal_external_rotation`.

### 4B. When you need a new or regenerated envelope

Use this only for a **new task** or to regenerate an example into a **new** output directory (never overwrite a ready-made envelope).

**General form** — replace the placeholders:

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/<TASK_SPEC>.json \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --output-dir inputs/compiled_motion/<COMPILE_DIR> &&
/usr/bin/python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/<COMPILE_DIR> \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --moment-axis <MOMENT_AXIS> \
  --output-dir inputs/task_envelopes/<ENVELOPE_DIR> &&
/usr/bin/python3 -m json.tool inputs/task_envelopes/<ENVELOPE_DIR>/validation_report.json
```

| Placeholder | VV | IE |
|---|---|---|
| `<TASK_SPEC>` | `varus_valgus_motion.json` | `internal_external_rotation_motion.json` |
| `<COMPILE_DIR>` | `vv_recompile_01` (any new name) | `ie_recompile_01` (any new name) |
| `<MOMENT_AXIS>` | `y` | `x` |
| `<ENVELOPE_DIR>` | `varus_valgus_recompile_01` (any new name) | `internal_external_rotation_recompile_01` (any new name) |

**Requirements before recompiling:**

- Save the maintainer's `.osim` file as `~/ros2_ws/src/mechanical_knee_testbed_cbl.osim`, beside (not inside) the repositories. From `optimizer/` this is `../../mechanical_knee_testbed_cbl.osim`.
- The model hash must equal the spec's `model_sha256`; never edit the spec to make it match.
- Output directories must not already exist.

Check the Python and the model identity first:

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 -c 'import sys, opensim, numpy, scipy, matplotlib; print(sys.executable); print("Compilation imports OK")' &&
sha256sum ../../mechanical_knee_testbed_cbl.osim &&
grep '"model_sha256"' configs/tasks/varus_valgus_motion.json configs/tasks/internal_external_rotation_motion.json
```

If `import opensim` fails, install OpenSim per the [official OpenSim Python instructions](https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/53085346/Scripting+in+Python) (a separate virtual environment is fine; activate it only in a dedicated terminal and use its `python3` for 4B).

### 4C. Recompile examples

**VV (regenerate into new folders):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
test ! -e inputs/compiled_motion/vv_recompile_01 &&
test ! -e inputs/task_envelopes/varus_valgus_recompile_01 &&
/usr/bin/python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/varus_valgus_motion.json \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --output-dir inputs/compiled_motion/vv_recompile_01 &&
/usr/bin/python3 -c 'import json; from pathlib import Path; r = json.loads(Path("inputs/compiled_motion/vv_recompile_01/report.json").read_text()); print(r["status"], r["task_id"]); raise SystemExit(0 if (r["status"], r["task_id"]) == ("motion_compilation_PASS", "varus_valgus_motion") else "STOP: expected successful VV compilation")' &&
/usr/bin/python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/vv_recompile_01 \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --moment-axis y \
  --output-dir inputs/task_envelopes/varus_valgus_recompile_01 &&
/usr/bin/python3 -m json.tool inputs/task_envelopes/varus_valgus_recompile_01/validation_report.json
```

**IE (regenerate into new folders):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
test ! -e inputs/compiled_motion/ie_recompile_01 &&
test ! -e inputs/task_envelopes/internal_external_rotation_recompile_01 &&
/usr/bin/python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/internal_external_rotation_motion.json \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --output-dir inputs/compiled_motion/ie_recompile_01 &&
/usr/bin/python3 -c 'import json; from pathlib import Path; r = json.loads(Path("inputs/compiled_motion/ie_recompile_01/report.json").read_text()); print(r["status"], r["task_id"]); raise SystemExit(0 if (r["status"], r["task_id"]) == ("motion_compilation_PASS", "internal_external_rotation_motion") else "STOP: expected successful IE compilation")' &&
/usr/bin/python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/ie_recompile_01 \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --moment-axis x \
  --output-dir inputs/task_envelopes/internal_external_rotation_recompile_01 &&
/usr/bin/python3 -m json.tool inputs/task_envelopes/internal_external_rotation_recompile_01/validation_report.json
```

**What to expect:**

- Compilation prints `motion_compilation_PASS` with 320 s, 641 samples, 24 phases, 5 stations. `optimizer_ready: false` is normal at this stage.
- Finalization prints `envelope_build_PASS`; the report shows the right axis (`y`/10 Nm for VV, `x`/5 Nm for IE) and 641 checked postures. Open `task_validation.png` in the envelope folder and compare the excursions with the spec.
- Warnings about missing Windows `.STL` files are known and harmless for compilation (the model loads and kinematics pass). [Manual §4.3 — Select the moment axis](PIPELINE_MANUAL.md#manual-section-4-topic-3) shows how to read the axis probes if you need to choose an axis for a new task; [Manual §4.4 — Missing model geometry warnings](PIPELINE_MANUAL.md#manual-section-4-topic-4) explains the STL warnings; [Manual §5.2 — Inspect the envelope](PIPELINE_MANUAL.md#manual-section-5-topic-2) describes every file and check in the envelope.
- A `ValueError: Axis/model validation failed … angle_deg=90` means the wrong axis for that task. Do not try other axes until it passes; recompile into a **new** folder name and check `report.json` for the task.

## 5. Configure and visualize

**Purpose:** confirm the physical setup and search region are what you intend *before* the optimizer spends time on them, and look at the task and geometry. Run from `optimizer/`.

### 5.1 Inspect the configuration

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 -m json.tool configs/physical_model.json &&
/usr/bin/python3 -m json.tool configs/placement_domain.json &&
/usr/bin/python3 -m json.tool configs/kuka_torque_joint_limits.json &&
/usr/bin/python3 -m json.tool configs/scoring_weights.json
```

Do not edit these merely to make a run succeed, and never during a campaign. If you do want to change them for a study, read the matching manual section first, then use a fresh campaign folder:

- Tibia size, mount positions, collision allowance: [Manual §6.2 — Physical model and attachments](PIPELINE_MANUAL.md#manual-section-6-topic-2) describes `physical_model.json`.
- The torque budget used to judge capability: [Manual §6.3 — Nominal joint-torque budget](PIPELINE_MANUAL.md#manual-section-6-topic-3) (a nominal offline budget, not hardware capacity).
- Where the robot base may be placed, and how many placements per arm: [Manual §6.4 — Placement domain](PIPELINE_MANUAL.md#manual-section-6-topic-4) explains each field of `placement_domain.json`.
- How designs are ranked: [Manual §6.5 — Ranking policy](PIPELINE_MANUAL.md#manual-section-6-topic-5) (the three weights) and [Manual §16 — Joint reserve and ranking eligibility](PIPELINE_MANUAL.md#manual-section-16) (the joint-room eligibility rule that weights alone cannot override).

### 5.2 Visualize the task and the geometry

**General form:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_task_envelope.py \
  --task-envelope <ENVELOPE_DIR> --attachment peripheral_05 \
  --output-dir output/<TASK>_quick_01_task_review &&
/usr/bin/python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope <ENVELOPE_DIR> \
  --placement-domain configs/placement_domain.json \
  --output-dir output/<TASK>_quick_01_domain_review
```

**VV example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_task_envelope.py \
  --task-envelope inputs/task_envelopes/varus_valgus --attachment peripheral_05 \
  --output-dir output/vv_quick_01_task_review &&
/usr/bin/python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --output-dir output/vv_quick_01_domain_review
```

**IE example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_task_envelope.py \
  --task-envelope inputs/task_envelopes/internal_external_rotation --attachment peripheral_05 \
  --output-dir output/ie_quick_01_task_review &&
/usr/bin/python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --output-dir output/ie_quick_01_domain_review
```

Look for `task_envelope_visual_review_PASS` and `pre_optimizer_geometry_review_PASS`, then open the PNGs. [Manual §7 — Pre-optimizer visualization](PIPELINE_MANUAL.md#manual-section-7) explains what each figure shows and what to check before starting a campaign.

## 6. Run the quick campaign

**Purpose:** the campaign is the optimizer. It generates robot-base placements and tibia attachments, screens them with inverse kinematics at selected task poses, evaluates whole-task joint paths, checks sampled collisions and ranks the survivors. It does not start Gazebo or move a robot ([Manual §8.3 — What the campaign runs](PIPELINE_MANUAL.md#manual-section-8-topic-3) lists every stage and its settings).

**General form:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/<TASK>_quick_01 \
  --task-envelope <ENVELOPE_DIR> \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm <N> --workers 2 --rng-seed <SEED> \
  --expected-duration-s 320 &&
/usr/bin/python3 -m json.tool output/<TASK>_quick_01/campaign_summary.json
```

**VV example (72 designs):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/vv_quick_01 \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 2 --workers 2 --rng-seed 43 \
  --expected-duration-s 320 &&
/usr/bin/python3 -m json.tool output/vv_quick_01/campaign_summary.json
```

**IE example (72 designs):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/ie_quick_01 \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 2 --workers 2 --rng-seed 43 \
  --expected-duration-s 320 &&
/usr/bin/python3 -m json.tool output/ie_quick_01/campaign_summary.json
```

`--placements-per-arm 2` gives 72 designs with the current four-arm, nine-mount setup (VV example). **On the development laptop this takes about 7–15 minutes**, mostly whole-task evaluation. Use a new campaign name for each new attempt.

### Monitor from a second terminal

The campaign writes details to log files rather than the terminal. In another terminal:

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
tail -n 40 -f output/<TASK>_quick_01/campaign.log
```

Press `Ctrl+C` to stop watching; this does not stop the campaign. Other useful checks:

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
pgrep -af run_task_campaign.py
ls -lt output/<TASK>_quick_01 | head
ls -lt output/<TASK>_quick_01/logs | head
```

`pgrep` shows whether the campaign process is alive. The newest files in the campaign folder and its `logs/` show which stage is active. `campaign_summary.json` exists only when the campaign has ended. [Manual §8.4 — Monitor progress and inspect completion](PIPELINE_MANUAL.md#manual-section-8-topic-4) explains the stage log, and [Manual §8.5 — Campaign files](PIPELINE_MANUAL.md#manual-section-8-topic-5) describes each campaign file.

### Reading the outcome

| `status` in `campaign_summary.json` | What it means and what to do |
|---|---|
| `complete` (ranked designs exist) | Continue to Step 7. |
| `complete_no_eligible_winner` | Paths were collision-accepted, but none had enough joint room. Nothing can be exported. Do not relax eligibility; [Manual §9.4 — Inspect a campaign with no eligible winner](PIPELINE_MANUAL.md#manual-section-9-topic-4) shows how to inspect why. |
| `complete_no_screen_passes`, `complete_no_collision_accepted_paths` | The search found nothing in that stage. [Manual §9.1 — Check the outcome first](PIPELINE_MANUAL.md#manual-section-9-topic-1) lists what to inspect. A small search can legitimately end here. |
| `interrupted` | Re-run the **identical** command (same folder, same inputs). [Manual §8.6 — Resume an interrupted campaign](PIPELINE_MANUAL.md#manual-section-8-topic-6) covers resuming. |
| `error` | Inspect the recorded error and stage logs; it is not evidence that designs are infeasible. |

## 7. Review and export a plan

**Purpose of review:** the reviewer builds an atlas of figures for the top-ranked designs (score components, joint room, nominal capability, collision results, optional motion GIFs) so you choose a design for reasons, not just because it has the highest score. It also writes `controller_test_manifest.json`, the list of reviewed entries that the exporter requires. [Manual §9.2 — Generate the review atlas](PIPELINE_MANUAL.md#manual-section-9-topic-2)–[§9.3 — Inspect the results](PIPELINE_MANUAL.md#manual-section-9-topic-3) explain how to read the atlas. Run it only on a `complete` ranked campaign.

**General form (review):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_campaign_results.py \
  output/<TASK>_quick_01 output/<TASK>_quick_01_review --top 5 &&
/usr/bin/python3 -m json.tool output/<TASK>_quick_01_review/controller_test_manifest.json
```

**VV example (review):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_campaign_results.py \
  output/vv_quick_01 output/vv_quick_01_review --top 5 &&
/usr/bin/python3 -m json.tool output/vv_quick_01_review/controller_test_manifest.json
```

**IE example (review):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_campaign_results.py \
  output/ie_quick_01 output/ie_quick_01_review --top 5 &&
/usr/bin/python3 -m json.tool output/ie_quick_01_review/controller_test_manifest.json
```

The two positional arguments are the campaign folder and a new review folder. Add `--gif` for motion animations (slower). A review made with `--top 5` can export ranks 1–5.

**Optional rescoring.** If you want to see how rankings change with other score weights, [Manual §10 — Rescore saved results](PIPELINE_MANUAL.md#manual-section-10) shows how to replay the saved paths under a different policy without rerunning the optimizer. It is not needed for this baseline, and the export below uses the original reviewed ranking.

**General form (export):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/<TASK>_quick_01 \
  --manifest optimizer/output/<TASK>_quick_01_review/controller_test_manifest.json \
  --rank 1 --rate 50 \
  --output-dir optimizer/output/selected_plans/<TASK>_quick_01_rank1 &&
/usr/bin/python3 -m json.tool optimizer/output/selected_plans/<TASK>_quick_01_rank1/validation_report.json
```

**VV example (export):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/vv_quick_01 \
  --manifest optimizer/output/vv_quick_01_review/controller_test_manifest.json \
  --rank 1 --rate 50 \
  --output-dir optimizer/output/selected_plans/vv_quick_01_rank1 &&
/usr/bin/python3 -m json.tool optimizer/output/selected_plans/vv_quick_01_rank1/validation_report.json
```

**IE example (export):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/ie_quick_01 \
  --manifest optimizer/output/ie_quick_01_review/controller_test_manifest.json \
  --rank 1 --rate 50 \
  --output-dir optimizer/output/selected_plans/ie_quick_01_rank1 &&
/usr/bin/python3 -m json.tool optimizer/output/selected_plans/ie_quick_01_rank1/validation_report.json
```

Require a lowercase `pass`. The export folder must be new and outside the campaign folder. `--rate 50` is the reference sampling rate in Hz and must match the runner's `--rate` later. [Manual §11 — Select and export a plan](PIPELINE_MANUAL.md#manual-section-11) describes the bundle contents and what the export validation does and does not establish.

## 8. Replay in Gazebo

**Purpose:** execute the exported reference in simulation with the joint impedance controller (JIC) to reach the start posture and the Cartesian impedance controller (CIC) to follow the task. This is a simulation only; confirm each terminal is connected to Gazebo, never hardware.

### 8.1 Launch (terminal 1)

Use a graphical terminal with no old workspace sourced, and close any earlier simulation first (do not run two). The launch starts Gazebo, the clock bridge, the robot description, the controllers and RViz. It does not run a task.

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/ros2_ws/install/setup.bash" &&
ros2 launch lbr_impedance_control lbr_JIC_CIC_gazebo.launch.py model:=med14 robot_name:=lbr gravity:=false
```

### 8.2 Check readiness (terminal 2)

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/ros2_ws/install/setup.bash" &&
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
ros2 control list_controllers -c /lbr/controller_manager &&
ros2 topic echo /clock --once
```

On a fresh launch the joint-state broadcaster and JIC should be active and CIC loaded but inactive. [Manual §12.2 — Check readiness](PIPELINE_MANUAL.md#manual-section-12-topic-2) describes the readiness checks and failure causes.

### 8.3 Initialize, short replay, full replay (terminal 2)

Each runner start asks for confirmation. Read the printed task, design and target joints; press Enter (or `y`) only if you intend to authorize that simulated motion. Run these one at a time. Each invocation creates a separate run folder under `runs/selected_plan/`.

**General form:**

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/<TASK>_quick_01_rank1 --initialize-only
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/<TASK>_quick_01_rank1 --duration 70 --rate 50
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/<TASK>_quick_01_rank1 --duration 320 --rate 50
```

**VV example:**

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --initialize-only
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --duration 70 --rate 50
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --duration 320 --rate 50
```

**IE example:**

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/ie_quick_01_rank1 --initialize-only
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/ie_quick_01_rank1 --duration 70 --rate 50
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/ie_quick_01_rank1 --duration 320 --rate 50
```

The `--initialize-only` run moves the robot to the start posture with JIC only and exits before CIC. Look for `Initialization-only complete`. Then replay the first 70 seconds (the runner asks a second time before activating CIC). Inspect that run (Step 9) before the full replay, which starts again from the plan's initial posture.

Use the duration in the exported `plan.json` (320 s for the example tasks). Task time is not wall-clock time; allow extra for initialization and prompts.

**Known intermittent problem:** if initialization stops with `Measured settling did not pass within the wall-clock timeout`, stop, shut down the whole Gazebo launch (terminal 1), relaunch, and retry. Stopping only the runner does not guarantee the controller stops. [Manual §12.3 — Initialize with JIC only](PIPELINE_MANUAL.md#manual-section-12-topic-3) documents this issue. [Manual §12.4 — Execution profile and null-space configuration](PIPELINE_MANUAL.md#manual-section-12-topic-4) lists the controller gains and the NS settings used by the runner: this baseline has NS off, and the runner does not take an `--ns-config` option.

## 9. Analyze each run

**Purpose:** a run that finishes is not a result. The analyzer compares the logged motion with the exported reference and reports tracking errors, joint-limit margin, torque use and controller reference health. It writes `report.html`. Run it from the repository root, replacing `<actual-run-directory>` with the folder the runner printed (see `runs/selected_plan/`):

**General form:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 -m json.tool 'runs/selected_plan/<actual-run-directory>/baseline_report.json' &&
/usr/bin/python3 scripts/analyze_selected_knee_run.py \
  --run-dir 'runs/selected_plan/<actual-run-directory>' \
  --plan-dir optimizer/output/selected_plans/<TASK>_quick_01_rank1 \
  --out 'runs/selected_plan/<actual-run-directory>/analysis_01'
```

**VV example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 -m json.tool 'runs/selected_plan/<actual-run-directory>/baseline_report.json' &&
/usr/bin/python3 scripts/analyze_selected_knee_run.py \
  --run-dir 'runs/selected_plan/<actual-run-directory>' \
  --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 \
  --out 'runs/selected_plan/<actual-run-directory>/analysis_01'
```

**IE example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 -m json.tool 'runs/selected_plan/<actual-run-directory>/baseline_report.json' &&
/usr/bin/python3 scripts/analyze_selected_knee_run.py \
  --run-dir 'runs/selected_plan/<actual-run-directory>' \
  --plan-dir optimizer/output/selected_plans/ie_quick_01_rank1 \
  --out 'runs/selected_plan/<actual-run-directory>/analysis_01'
```

`baseline_report.json` should say `completed` for a replay (initialization-only runs do not write one). Open `analysis_01/report.html`. Analyze the short and full runs separately and use a new `--out` folder for each analysis. [Manual §13 — Run outputs and records](PIPELINE_MANUAL.md#manual-section-13) explains the run files and replay CSV, [Manual §14 — Analyze a recorded run](PIPELINE_MANUAL.md#manual-section-14) explains how to interpret the metrics and what the report cannot claim (measured knee load, clearance, clinical safety).

## 10. Run the full campaign

**Purpose:** the quick campaign proves the pipeline end to end. The full campaign is the real search: 35 placements per arm, 140 placements and 1260 designs with the current setup. Only start it after the quick run has worked through Step 9, and start it as a **separate** campaign folder (never expand a quick folder).

**How long:** expect many hours. Scaling your 72-design time linearly (7–15 minutes) gives roughly 2–4.5 hours, but that is only an extrapolation: harder evaluation jobs and more saved paths can make it much longer, and the manual's own scaling uses the smaller smoke run. Plan for an overnight run and keep the computer awake. [Manual §8.7 — Larger search](PIPELINE_MANUAL.md#manual-section-8-topic-7) explains the estimate and the per-worker timeout.

### 10.1 Start it so it survives a closed terminal

**General form:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
mkdir -p output &&
nohup /usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/<TASK>_campaign_01 \
  --task-envelope <ENVELOPE_DIR> \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 35 --workers 2 --rng-seed <SEED> \
  --expected-duration-s 320 \
  > output/<TASK>_campaign_01_console.log 2>&1 &
```

**VV example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
mkdir -p output &&
nohup /usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/vv_campaign_01 \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 35 --workers 2 --rng-seed 42 \
  --expected-duration-s 320 \
  > output/vv_campaign_01_console.log 2>&1 &
```

**IE example:**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
mkdir -p output &&
nohup /usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/ie_campaign_01 \
  --task-envelope inputs/task_envelopes/internal_external_rotation \
  --placement-domain configs/placement_domain.json \
  --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json \
  --placements-per-arm 35 --workers 2 --rng-seed 42 \
  --expected-duration-s 320 \
  > output/ie_campaign_01_console.log 2>&1 &
```

This runs in the background and writes the console output to `output/<TASK>_campaign_01_console.log`. (Alternatively run the same command inside `tmux` or `screen`.) Do not edit source, configs or inputs while it runs. `--workers 2` is the documented setting; [Manual §8.1 — Choose a campaign directory and settings](PIPELINE_MANUAL.md#manual-section-8-topic-1) explains each campaign option.

### 10.2 Monitor progress from another terminal

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
tail -n 40 -f output/<TASK>_campaign_01/campaign.log
```

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
pgrep -af run_task_campaign.py
tail -n 20 output/<TASK>_campaign_01_console.log
ls -lt output/<TASK>_campaign_01 | head
ls -lt output/<TASK>_campaign_01/logs | head
```

To poll automatically every minute (stop with `Ctrl+C`; this does not affect the campaign):

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
watch -n 60 'tail -n 8 output/<TASK>_campaign_01/campaign.log; echo; ls -lt output/<TASK>_campaign_01 | head -5'
```

When the process has ended, inspect the final result:

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer"
/usr/bin/python3 -m json.tool output/<TASK>_campaign_01/campaign_summary.json
```

### 10.3 Interrupted? Resume

If the machine rebooted or the process stopped, run the **identical** command (same campaign folder, same inputs, same sourced environment) again; do not rename the folder. [Manual §8.6 — Resume an interrupted campaign](PIPELINE_MANUAL.md#manual-section-8-topic-6) describes resuming.

### 10.4 Review, export and replay

When the summary says `complete` with ranked designs, repeat Steps 7–9 with the full-campaign names:

**General form (review):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_campaign_results.py \
  output/<TASK>_campaign_01 output/<TASK>_campaign_01_review --top 5
```

**General form (export):**

```bash
cd "$HOME/ros2_ws/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/<TASK>_campaign_01 \
  --manifest optimizer/output/<TASK>_campaign_01_review/controller_test_manifest.json \
  --rank 1 --rate 50 \
  --output-dir optimizer/output/selected_plans/<TASK>_campaign_01_rank1 &&
/usr/bin/python3 -m json.tool optimizer/output/selected_plans/<TASK>_campaign_01_rank1/validation_report.json
```

Choose the rank you reviewed, not automatically rank 1; then use `--plan-dir optimizer/output/selected_plans/<TASK>_campaign_01_rank1` in Step 8 and Step 9. A large campaign can end without an eligible winner (Step 6 table).

## 11. Quick troubleshooting

| Problem | First check |
|---|---|
| Collision mesh path points to an old workspace | Step 3 mesh check; source only the intended workspace; use the checkout with the portable mesh resolver |
| `Controller registration OK` missing | Step 2.3 patch did not apply or the build did not pick it up; re-check before launching Gazebo |
| Finalization says axis validation failed (about 90°) | Wrong `--moment-axis` for that task (VV `y`, IE `x`); confirm `task_id` in the compiled `report.json` |
| `output directory already exists` | Intentional. Choose a new name and use it consistently downstream |
| Campaign finished but nothing to export | Read `status` (Step 6 table); do not relax eligibility. [Manual §9.4 — Inspect a campaign with no eligible winner](PIPELINE_MANUAL.md#manual-section-9-topic-4) |
| Gazebo initialization times out | Shut down the launch, relaunch, retry (Step 8.3) |
| Something else | [Manual §15.2 — Common problems](PIPELINE_MANUAL.md#manual-section-15-topic-2) lists common problems with causes |
