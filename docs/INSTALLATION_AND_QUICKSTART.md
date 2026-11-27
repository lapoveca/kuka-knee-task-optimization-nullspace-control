# BARR KUKA — Installation and Quickstart

Ubuntu 24.04 · ROS 2 Jazzy · KUKA LBR Med 14 · Gazebo simulation only · gravity off · null-space baseline off. Keep this file beside [PIPELINE_MANUAL.md](PIPELINE_MANUAL.md). Run blocks in order, stop on errors, and keep the old `~/ros2_ws` untouched.

**Already built `~/kuka_fresh_install`? Start at Step 2.** Do not clone, patch or build again just because `robot_model` failed to import from the workspace root.

## 1. New installation only

Install ROS using the [official Jazzy Ubuntu instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and install the ROS development tooling (`ros-dev-tools`). In a clean Bash terminal with no Conda or old ROS workspace sourced:

```bash
source /opt/ros/jazzy/setup.bash
mkdir "$HOME/kuka_fresh_install" && mkdir "$HOME/kuka_fresh_install/src" &&
cd "$HOME/kuka_fresh_install/src" &&
git clone https://github.com/lapoveca/kuka-knee-task-optimization-nullspace-control.git &&
git clone https://github.com/sklevering/lbr_impedance_control.git &&
git clone https://github.com/lbr-stack/lbr_fri_ros2_stack.git &&
git -C lbr_fri_ros2_stack checkout --detach dab3f7561e8a2cbefccd48b5edaf1a1663a8c6d9 &&
vcs import . --skip-existing < lbr_fri_ros2_stack/lbr_fri_ros2_stack/repos-fri-2.7.yaml
```

Before building, obtain the verified project stack patch for `dab3f756` and the project revision with the portable `AMENT_PREFIX_PATH` mesh resolver (or the verified local change). Cloning alone is not a reproduction. The older upstream patch is not a substitute. The block assumes the verified patch is saved at the explicit path below; if absent, stop and obtain it from the maintainer.

```bash
cd "$HOME/kuka_fresh_install/src" &&
PATCH="$PWD/kuka-knee-task-optimization-nullspace-control/docs/patches/lbr_stack_gazebo_dab3f756.patch" &&
test -s "$PATCH" &&
git -C lbr_fri_ros2_stack apply --check "$PATCH" &&
git -C lbr_fri_ros2_stack apply "$PATCH"
```

Overlay the project controller once onto the clean, separate live checkout. Do not copy `COLCON_IGNORE`:

```bash
cd "$HOME/kuka_fresh_install/src" && (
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

Initialize rosdep once (`sudo rosdep init` if not already initialized, then `rosdep update`). In the terminal sourced only from `/opt/ros/jazzy`:

```bash
cd "$HOME/kuka_fresh_install" && colcon list
```

Check that `lbr_impedance_control` appears once, from `src/lbr_impedance_control`. Then:

```bash
cd "$HOME/kuka_fresh_install" &&
rosdep install --from-paths src --ignore-src --rosdistro jazzy &&
colcon build --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Keep the default isolated install. [Full installation context](PIPELINE_MANUAL.md#manual-section-2).

## 2. Verify the fresh environment

In a clean Bash terminal (not Conda), source Jazzy and the fresh overlay:

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/kuka_fresh_install/install/setup.bash" &&
ros2 pkg prefix lbr_impedance_control &&
ros2 pkg prefix lbr_med14_r820_description &&
ros2 pkg prefix lbr_ros2_control &&
/usr/bin/python3 -c 'from lbr_impedance_control.action import JointTrajectoryExecution; from lbr_impedance_control.msg import NullspaceDiagnostics; print("Controller interfaces OK")'
```

All three prefixes must be under `~/kuka_fresh_install/install/`. For the next block, **copy the `cd` line as well**. The modules live in `optimizer/`, not the workspace root.

```bash
cd "$HOME/kuka_fresh_install/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 - <<'PY'
from pathlib import Path
import numpy, scipy, matplotlib, pinocchio, coal
from robot_model import RobotModel
from tibia_collision import DEFAULT_PACKAGE_DIR, TibiaCollisionChecker

ws = (Path.home() / 'kuka_fresh_install').resolve()
share = DEFAULT_PACKAGE_DIR.resolve()
if not share.is_relative_to(ws):
    raise SystemExit(f'STOP: mesh directory is outside the fresh workspace: {share}')
checker = TibiaCollisionChecker(RobotModel())
meshes = [Path(g.meshPath).resolve(strict=True) for g in checker.geom.geometryObjects if g.meshPath]
if len(meshes) != 8 or any(not mesh.is_relative_to(ws) for mesh in meshes):
    raise SystemExit(f'STOP: expected eight fresh mesh paths; found {len(meshes)} mesh paths')
print(f'8 fresh meshes verified: {share}')
PY
```

- `No module named 'robot_model'`: check `pwd` and `ls robot_model.py`; do not install `robot_model` or change `PYTHONPATH`.
- Missing third-party import: check the package named in the traceback in this same sourced terminal. For Pinocchio/Coal, check `apt-cache policy ros-jazzy-pinocchio ros-jazzy-coal` before installing anything. Do not use a similarly named package to bypass an import or binary-library error.
- Mesh directory points to `~/ros2_ws`: check overlay order and whether the project checkout has the portable resolver. The unmodified hardcoded default cannot be fixed by sourcing alone.

## 3. Choose the task before compiling

- **Included VV (varus–valgus):** skip Step 4. The finalized input is already at `optimizer/inputs/task_envelopes/varus_valgus`. No OpenSim or `.osim` model is needed to use it.
- **IE (internal–external rotation) or a new task:** compile and finalize first. For a regenerated VV task use new output directories; do not overwrite the included envelope.

[Task definitions](PIPELINE_MANUAL.md#manual-section-3).

## 4. Optional: compile and finalize motion

Save the exact model supplied by the maintainer as `~/kuka_fresh_install/src/mechanical_knee_testbed_cbl.osim`, alongside the repositories, not inside one. From `optimizer/` that file is `../../mechanical_knee_testbed_cbl.osim`.

Use `python3` for compilation. It only needs to be a Python that can import OpenSim and the other dependencies. No `OSIM_PY` variable is needed. If OpenSim is already available, use that environment. Otherwise install it using the [OpenSim Python instructions](https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/53085346/Scripting+in+Python), preferably in a separate environment. If using a virtual environment, activate it in a dedicated compilation terminal. Return to the sourced ROS terminal for Step 5; optimizer and ROS commands there use `/usr/bin/python3`.

IE example — first verify the model hash against the chosen spec:

```bash
cd "$HOME/kuka_fresh_install/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
python3 -c 'import sys, opensim, numpy, scipy, matplotlib; print(sys.executable); print("Compilation imports OK")' &&
sha256sum ../../mechanical_knee_testbed_cbl.osim &&
grep '"model_sha256"' configs/tasks/internal_external_rotation_motion.json
```

The hashes must match. Do not edit the spec to accept a different model. From the same directory and compilation environment:

```bash
python3 compilation/compile_knee_motion.py \
  --spec configs/tasks/internal_external_rotation_motion.json \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --output-dir inputs/compiled_motion/ie_quick_01 &&
python3 -m json.tool inputs/compiled_motion/ie_quick_01/report.json &&
python3 -m json.tool inputs/compiled_motion/ie_quick_01/coordinate_axis_probe.json
```

Require compilation PASS and confirm the positive tibia axis (`x` for the documented IE task; `y` for documented VV). Then finalize:

```bash
python3 compilation/finalize_knee_task_envelope.py \
  --motion-dir inputs/compiled_motion/ie_quick_01 \
  --model ../../mechanical_knee_testbed_cbl.osim \
  --moment-axis x --output-dir inputs/task_envelopes/internal_external_rotation &&
python3 -m json.tool inputs/task_envelopes/internal_external_rotation/validation_report.json
```

Require finalization PASS. If an output directory already exists, choose a new name and use it consistently downstream. [Compile](PIPELINE_MANUAL.md#manual-section-4) · [Finalize](PIPELINE_MANUAL.md#manual-section-5).

## 5. Visualize and optimize

Back in the fresh ROS terminal. The remaining commands use VV. For IE, use your finalized IE envelope, change `vv_quick_01` to `ie_quick_01` consistently, and use `--placements-per-arm 1 --rng-seed 42` for the small documented IE example. Use unused output names for a new attempt.

```bash
cd "$HOME/kuka_fresh_install/src/kuka-knee-task-optimization-nullspace-control/optimizer" &&
/usr/bin/python3 visualizers/visualize_task_envelope.py \
  --task-envelope inputs/task_envelopes/varus_valgus --attachment peripheral_05 \
  --output-dir output/vv_quick_01_task_review &&
/usr/bin/python3 visualizers/visualize_pre_optimizer_domain.py \
  --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json --output-dir output/vv_quick_01_domain_review
```

Check both reports and figures before running the campaign. Review the physical model, placement domain, joint/torque budgets and scoring weights in `optimizer/configs/`; do not change them during a campaign.

```bash
/usr/bin/python3 run_task_campaign.py \
  --campaign-dir output/vv_quick_01 --task-envelope inputs/task_envelopes/varus_valgus \
  --placement-domain configs/placement_domain.json --budget configs/kuka_torque_joint_limits.json \
  --weights configs/scoring_weights.json --placements-per-arm 2 --workers 2 --rng-seed 43 \
  --expected-duration-s 320 &&
/usr/bin/python3 -m json.tool output/vv_quick_01/campaign_summary.json
```

The VV example requests 72 designs, not 72 eligible results. Resume with the identical command and unchanged inputs. Continue only when the campaign is complete and has ranked designs; no eligible winner means there is nothing to export. For a custom envelope, use its actual task duration. [Configuration](PIPELINE_MANUAL.md#manual-section-6) · [Visual review](PIPELINE_MANUAL.md#manual-section-7) · [Campaign](PIPELINE_MANUAL.md#manual-section-8).

## 6. Review and export

From `optimizer/`:

```bash
/usr/bin/python3 visualizers/visualize_campaign_results.py output/vv_quick_01 output/vv_quick_01_review --top 5 &&
/usr/bin/python3 -m json.tool output/vv_quick_01_review/controller_test_manifest.json
```

Inspect the figures and manifest. Rescoring is optional and not needed for this baseline; export the reviewed original rank 1 from the repository root:

```bash
cd "$HOME/kuka_fresh_install/src/kuka-knee-task-optimization-nullspace-control" &&
/usr/bin/python3 scripts/export_selected_knee_plan.py \
  --campaign-dir optimizer/output/vv_quick_01 \
  --manifest optimizer/output/vv_quick_01_review/controller_test_manifest.json \
  --rank 1 --rate 50 --output-dir optimizer/output/selected_plans/vv_quick_01_rank1 &&
/usr/bin/python3 -m json.tool optimizer/output/selected_plans/vv_quick_01_rank1/validation_report.json
```

Require lowercase `pass`. [Review](PIPELINE_MANUAL.md#manual-section-9) · [Optional rescoring](PIPELINE_MANUAL.md#manual-section-10) · [Export](PIPELINE_MANUAL.md#manual-section-11).

## 7. Replay in Gazebo only

Stop any older `/lbr` simulation first. In a clean graphical launch terminal (no old workspace sourced):

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/kuka_fresh_install/install/setup.bash" &&
ros2 launch lbr_impedance_control lbr_JIC_CIC_gazebo.launch.py model:=med14 robot_name:=lbr gravity:=false
```

In a separate clean execution terminal:

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/kuka_fresh_install/install/setup.bash" &&
cd "$HOME/kuka_fresh_install/src/kuka-knee-task-optimization-nullspace-control" &&
ros2 control list_controllers -c /lbr/controller_manager
```

Confirm the controller manager is the one from this Gazebo launch, not hardware. Read each authorization prompt. Run the blocks individually:

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --initialize-only
```

After initialization succeeds:

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --duration 70 --rate 50
```

Inspect the short run before a separate full replay:

```bash
/usr/bin/python3 scripts/run_selected_plan.py --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 --duration 320 --rate 50
```

For custom tasks match the export rate and use durations within the exported trajectory. If JIC fails to settle, stop, shut down the Gazebo launch, relaunch and retry initialization. Exiting the runner alone does not guarantee a controller stop. [Replay details](PIPELINE_MANUAL.md#manual-section-12).

## 8. Analyze the new run

From the repository root, replace `<actual-run-directory>` with the folder printed by the runner and use the exact exported plan used for that run:

```bash
/usr/bin/python3 -m json.tool 'runs/selected_plan/<actual-run-directory>/baseline_report.json' &&
/usr/bin/python3 scripts/analyze_selected_knee_run.py \
  --run-dir 'runs/selected_plan/<actual-run-directory>' \
  --plan-dir optimizer/output/selected_plans/vv_quick_01_rank1 \
  --out 'runs/selected_plan/<actual-run-directory>/analysis_01'
```

Open `report.html`. Analyze short and full replays separately; run completion alone is not a tracking PASS. [Run records](PIPELINE_MANUAL.md#manual-section-13) · [Analysis](PIPELINE_MANUAL.md#manual-section-14).

For reproducibility, record revisions (`vcs export --exact src` from the workspace root), local stack/controller/project changes, and Python/ROS package versions. Preserve untracked patches and assets separately. The fresh build, controller imports and eight-mesh check have been observed; this guide is not a claim of a new clean-OS install or a fresh end-to-end replay.
