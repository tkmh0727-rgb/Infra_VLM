# Infra-VLM

Infrastructure-camera VLM and Isaac Sim research workspace for pedestrian
crosswalk scenarios, traffic signals, and delivery-robot safety decisions.
The repository contains source code, scenario configuration, robot descriptions,
and research/operating notes.

## Repository layout

- `isaac_sim/scripts/`: scene setup, intersection controllers, sensor capture,
  and Phase 9 baseline/scenario validation scripts.
- `isaac_sim/config/`: Phase 9 scenario definitions.
- `configs/` and `experiments/`: camera/SPaT settings and six decision scenarios.
- `cassis_description/`: ROS robot package, launch files, URDF/Xacro, and RViz configuration.
- `robot_setup/`: robot geometry inspection utilities.
- `docs/`, `SCENE_SPEC.md`, `SYSTEM_PROMPT.md`, `PHASE_PROGRESS.md`: architecture,
  scenario specifications, operating procedures, and historical progress.

## Running the workspace

Isaac Sim scripts that import `omni` or `pxr` require the compatible Isaac Sim
Python/Kit environment. Run them using the simulator Script Editor or the
workflow described in the relevant document; ordinary system Python cannot
execute simulator checks. ROS navigation workflows additionally require ROS 2,
Nav2, sensor drivers, and the local robot assets described in the operating notes.
There is no single end-to-end launcher or pinned dependency environment yet.

Start with `docs/architecture.md`, `docs/phase9_validation_plan.md`, and
`docs/2026-09-07_dero_test_nav2_operating_procedure.md`. Some documents and
scripts contain machine-specific paths or historical/incomplete steps; adapt
paths to your installation and check each script before executing it.

The Phase 9 baseline is `outputs/stages/phase8_scenario_ready.usd`. It and its
referenced assets must be supplied locally. Robot meshes, converted USD assets,
third-party drivers, and captured datasets are deliberately excluded from Git,
so a source checkout alone does not reproduce the full simulator environment.

## Upload policy and validation

`.gitignore` excludes credentials, local settings, datasets/captures, weights,
caches, ROS build products, backups, executables, and local CAD/simulator assets.
Keep these files locally or use a separately authorized artifact store. Asset
redistribution requires checking the original licenses. Do not force-add ignored
files. Ignore rules do not remove files already tracked by Git.

See `docs/repository_upload_audit.md` for the scope and limits of the initial
source import and the checks performed before publication.
