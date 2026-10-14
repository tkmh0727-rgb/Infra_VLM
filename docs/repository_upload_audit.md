# Repository upload audit — 2026-10-14

## Import scope

Import the existing Isaac Sim Python source, YAML scenarios/configuration,
ROS robot description source, robot inspection utilities, and Markdown notes.
Preserve the local initial Git history and all existing local assets/data.
The target is the private `tkmh0727-rgb/Infra_VLM` repository; its existing
`main` history remains the parent of the publication commit. No merge to `main`
is performed by this import.

## Excluded material

- Approximately 1.9 GB of `outputs/`: stages, captures, logs, and reports.
- Local CAD/simulator asset directories (`assests/`, `cassis v1/`,
  `farm_AGV_v32/`, `traffic_lights_asset/`, robot meshes and converted USDs).
- The traffic-light ZIP archive and `docs/ICT_REPORTX_SETUP.exe`.
- `robot_backup/`: third-party ROS drivers, SDKs, and backup trees.
- ROS `build/`, `install/`, and `log/` products; the absolute machine-specific
  `ros2_ws/src/cassis_description` symlink.
- Python bytecode, caches, local editor/assistant settings, credentials,
  datasets, and model weight formats covered by `.gitignore`.

Ignored files are retained on disk. No credentials or model weights were
identified by the filename checks outside Git metadata. This is not a claim
that every possible secret format is detectable.

## Validation

- Review the complete upload manifest: UTF-8 text only, no symlinks or binary
  files, no individual file over 1 MiB.
- Scan upload candidates for private-key headers, AWS access-key IDs, GitHub
  tokens, OpenAI-style tokens, literal credential assignments, and credentials
  embedded in HTTP URLs. No matching secrets found.
- Parse/compile 29 Python files without executing simulator setup scripts.
- Parse 9 YAML files and 3 XML/URDF/Xacro files.
- Smoke-check pure-Python motion helpers (speed ramping, braking limits,
  approach speed, and yaw wraparound) and Phase 9 configuration accessors.
- Check experiment duration/expected-decision fields and Git whitespace errors.
- Verify the publication tree and branch after upload.

## Known limits

Isaac Sim/ROS integration and sensor capture were not run for this import.
The source checkout requires local USD stages, meshes, simulator assets, and
external runtime dependencies. Several Phase 9 functions remain explicit
placeholders, and some scripts/documents retain machine-specific paths.
`cassis_description/package.xml` still has a placeholder license declaration;
asset/third-party redistribution needs a separate license review.

The existing source behavior is preserved. Git transport has no configured
GitHub credentials in this environment, so publication uses the authenticated
GitHub connector's Git object and branch APIs.
