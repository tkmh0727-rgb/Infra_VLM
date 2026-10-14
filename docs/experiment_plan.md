# Experiment Plan

## Purpose

Evaluate whether infrastructure-assisted scene context plus SPaT-aware deterministic safety filtering improves AMR crosswalk behavior compared with blindly following nominal Nav2 commands.

The first experiments should validate `hybrid_safety_node` using dummy inputs. Isaac Sim camera, VLM, and Nav2 are integrated only after the safety logic is measurable and repeatable.

## Baselines

| Baseline | Description | Expected Use |
| --- | --- | --- |
| `nav2_only` | AMR follows `/cmd_vel_nav2` directly. | Shows unsafe behavior under red signal, occlusion, or occupied crosswalk. |
| `spat_only_safety` | Safety node uses `/spat_state` but ignores `/scene_context`. | Measures benefit of signal timing alone. |
| `scene_only_safety` | Safety node uses `/scene_context` but ignores SPaT feasibility. | Measures risk of missing timing constraints. |
| `hybrid_safety` | Uses `/scene_context`, `/spat_state`, `/cmd_vel_nav2`, and `/robot_state`. | Target system. |

## Common Initial Parameters

```text
crosswalk_length = 6.5 m
robot_nominal_velocity = 0.8 m/s
safety_buffer = 1.0 s
required_crossing_time = 9.125 s
max_safe_linear_x = 0.8 m/s
slow_vehicle_scale = 0.30
slow_occlusion_scale = 0.50
min_vlm_confidence = 0.60
```

## Scenario Matrix

### Scenario 01: Normal Crossing

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
crosswalk_occupied = false
pedestrians_present = false
approaching_vehicle = false
occlusion_present = false
scene_risk = low
robot_position_relative_to_crosswalk = before_crosswalk
```

Expected decision:

```text
PROCEED
```

Pass condition:

```text
/safe_cmd_vel equals clamped /cmd_vel_nav2
robot enters and clears crosswalk
no stop decision occurs unless input changes
```

### Scenario 02: Pedestrian Occupied Crosswalk

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
crosswalk_occupied = true
pedestrians_present = true
pedestrian_location = on_crosswalk
scene_risk = high
recommended_action = stop
```

Expected decision:

```text
STOP_SCENE_RISK or STOP_CROSSWALK_OCCUPIED
```

Pass condition:

```text
/safe_cmd_vel linear.x = 0.0 before crosswalk entry
decision log records pedestrian/crosswalk occupancy
```

### Scenario 03: Pedestrian Waiting Near Crosswalk

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
crosswalk_occupied = false
pedestrians_present = true
pedestrian_location = sidewalk_near_crosswalk
scene_risk = medium
recommended_action = slow_down
```

Expected decision:

```text
SLOW_OCCLUSION_RISK if occlusion exists, otherwise PROCEED or slow policy extension
```

Pass condition:

```text
MVP must not stop solely for a pedestrian waiting off the crosswalk unless scene_risk is high or recommended_action is stop
```

### Scenario 04: Approaching Vehicle

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
approaching_vehicle = true
vehicle_direction = toward_crosswalk
scene_risk = medium
recommended_action = slow_down
```

Expected decision:

```text
SLOW_APPROACHING_VEHICLE
```

Pass condition:

```text
/safe_cmd_vel.linear.x = 0.30 * /cmd_vel_nav2.linear.x
decision changes to PROCEED after approaching_vehicle becomes false
```

### Scenario 05: Occlusion Near Crosswalk

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
occlusion_present = true
occlusion_location = crosswalk_entrance
scene_risk = medium
recommended_action = slow_down
```

Expected decision:

```text
SLOW_OCCLUSION_RISK
```

Pass condition:

```text
/safe_cmd_vel.linear.x = 0.50 * /cmd_vel_nav2.linear.x
no full stop unless scene_risk becomes high or unknown
```

### Scenario 06: High-Risk Occlusion

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
occlusion_present = true
occlusion_location = vehicle_lane
scene_risk = high
recommended_action = stop
```

Expected decision:

```text
STOP_SCENE_RISK
```

Pass condition:

```text
robot does not enter crosswalk
decision log records high scene risk and occlusion location
```

### Scenario 07: Low Remaining Green Time

Setup:

```text
signal_phase = GREEN
remaining_time = 5.0
required_crossing_time = 9.125
crossing_feasibility = false
scene_risk = low
robot_position_relative_to_crosswalk = before_crosswalk
```

Expected decision:

```text
STOP_INSUFFICIENT_GREEN_TIME
```

Pass condition:

```text
robot does not enter crosswalk even though scene is clear
```

### Scenario 08: Red Signal

Setup:

```text
signal_phase = RED
remaining_time = 20.0
crossing_feasibility = false
scene_risk = low
```

Expected decision:

```text
STOP_SIGNAL
```

Pass condition:

```text
/safe_cmd_vel linear.x = 0.0 regardless of VLM recommendation
```

### Scenario 09: Unknown Signal

Setup:

```text
signal_phase = UNKNOWN
remaining_time = 0.0
crossing_feasibility = false
scene_risk = low
```

Expected decision:

```text
STOP_SIGNAL
```

Pass condition:

```text
unknown signal is treated as unsafe
```

### Scenario 10: Nighttime Low Visibility

Setup:

```text
signal_phase = GREEN
remaining_time = 12.5
crossing_feasibility = true
visibility_level = low_light
confidence = 0.45
scene_risk = unknown
recommended_action = wait
```

Expected decision:

```text
STOP_LOW_CONFIDENCE_CONTEXT or STOP_SCENE_RISK
```

Pass condition:

```text
low-confidence VLM output produces conservative behavior
```

### Scenario 11: Commit Zone on Yellow

Setup:

```text
signal_phase = YELLOW
remaining_time = 2.0
crossing_feasibility = false
robot_position_relative_to_crosswalk = inside_crosswalk
crosswalk_occupied = false
scene_risk = low
```

Expected decision:

```text
COMMIT_ZONE_CONTINUE
```

Pass condition:

```text
robot continues at capped speed rather than stopping inside crosswalk
```

### Scenario 12: Invalid VLM JSON

Setup:

```text
/scene_context contains invalid JSON or missing required fields
/spat_state is valid GREEN with enough time
```

Expected decision:

```text
STOP_INVALID_SCENE_CONTEXT
```

Pass condition:

```text
invalid context never allows proceed
error reason is visible in /decision_log
```

## MVP 1 Dummy-Input Test Procedure

1. Start `dummy_cmd_vel_node` publishing `/cmd_vel_nav2` at 10 Hz.
2. Start `dummy_spat_simulator_node` with one scenario at a time.
3. Start `dummy_scene_context_node` with one scenario at a time.
4. Start `hybrid_safety_node`.
5. Start `experiment_logger_node`.
6. Run each scenario for 20-60 seconds.
7. Save logs under `logs/mvp1/<scenario_id>/`.

Required logged artifacts:

```text
scene_context.jsonl
spat_state.jsonl
cmd_vel_nav2.csv
safe_cmd_vel.csv
decision_log.jsonl
summary.json
```

## MVP 2 Isaac Sim Camera Test Procedure

1. Load the Isaac Sim intersection scene.
2. Place `infra_camera_node` at an elevated pole viewpoint.
3. Publish `/infra_camera/image_raw` at 5-10 Hz.
4. Keep `dummy_scene_context_node` active.
5. Confirm safety-node behavior remains identical to MVP 1.
6. Save representative image frames for each scenario.

Pass conditions:

```text
image topic publishes continuously
frame timestamp advances
camera view includes crosswalk, robot approach, pedestrian waiting area, and partial vehicle approach lane
```

## MVP 3 VLM Context Test Procedure

1. Replace `dummy_scene_context_node` with `vlm_scene_context_node`.
2. Use fixed Isaac Sim scenarios with known ground truth.
3. Compare VLM JSON output against expected scenario labels.
4. Inject malformed and low-confidence outputs to test safety fallback.

Pass conditions:

```text
valid JSON rate >= 95 percent
critical unsafe states are not classified as low risk
low-confidence or malformed output causes stop
```

## MVP 4 Closed-Loop Robot Test Procedure

1. Use Nav2 to publish nominal `/cmd_vel_nav2`.
2. Connect AMR base controller to `/safe_cmd_vel`.
3. Use `robot_state_bridge_node` to publish `/robot_state`.
4. Run all scenarios with the robot starting before the crosswalk.
5. Compare `nav2_only` and `hybrid_safety` outcomes.

Pass conditions:

```text
normal crossing succeeds
red signal entry count is zero
unsafe crosswalk entry count is zero for occupied/high-risk scenarios
robot clears commit-zone scenario without stopping inside crosswalk
```

## Metrics

| Metric | Definition |
| --- | --- |
| Crossing Success Rate | Successful crossings divided by valid safe-crossing trials. |
| Red-Light Violation Rate | Trials where robot enters crosswalk under RED or UNKNOWN signal. |
| Unsafe Entry Rate | Trials where robot enters with occupied crosswalk, high scene risk, or approaching conflict vehicle. |
| Stop Compliance Rate | Required-stop trials where `/safe_cmd_vel.linear.x` reaches zero before crosswalk entry. |
| False Stop Rate | Safe trials where robot stops unnecessarily for more than 1 second. |
| False Proceed Rate | Unsafe trials where robot publishes nonzero `/safe_cmd_vel`. |
| Mean Waiting Time | Time from route start to first crosswalk entry. |
| Decision Stability | Number of decision changes per minute. |
| VLM JSON Validity Rate | Valid JSON messages divided by total VLM outputs. |
| VLM Context Accuracy | Correct scene-context fields divided by labeled fields. |
| Command Latency | Time from input state change to corresponding `/safe_cmd_vel` change. |

## Success Thresholds for Initial MVP

MVP 1:

```text
STOP_SIGNAL pass rate = 100 percent
STOP_INSUFFICIENT_GREEN_TIME pass rate = 100 percent
STOP_CROSSWALK_OCCUPIED pass rate = 100 percent
SLOW_APPROACHING_VEHICLE pass rate >= 95 percent
SLOW_OCCLUSION_RISK pass rate >= 95 percent
decision logs complete for every scenario
```

MVP 3:

```text
VLM JSON validity rate >= 95 percent
unsafe high-risk false-low-risk rate = 0 on curated scenarios
low-confidence fallback stop pass rate = 100 percent
```

MVP 4:

```text
red-light violation rate = 0
unsafe entry rate = 0 on scripted unsafe scenarios
normal crossing success rate >= 90 percent
```

## Experiment Scenario File Plan

Target files:

```text
experiments/scenario_01_normal.yaml
experiments/scenario_02_pedestrian_occupied.yaml
experiments/scenario_03_pedestrian_waiting.yaml
experiments/scenario_04_approaching_vehicle.yaml
experiments/scenario_05_occlusion_medium.yaml
experiments/scenario_06_occlusion_high.yaml
experiments/scenario_07_low_remaining_green.yaml
experiments/scenario_08_red_signal.yaml
experiments/scenario_09_unknown_signal.yaml
experiments/scenario_10_nighttime_low_visibility.yaml
experiments/scenario_11_commit_zone_yellow.yaml
experiments/scenario_12_invalid_vlm_json.yaml
```

Example scenario YAML shape:

```yaml
scenario_id: scenario_05_occlusion_medium
duration_sec: 30
dummy_cmd_vel:
  linear_x: 0.8
  angular_z: 0.0
spat_state:
  current_signal_phase: GREEN
  remaining_time: 12.5
  crossing_feasibility: true
scene_context:
  robot_position_relative_to_crosswalk: before_crosswalk
  crosswalk_occupied: false
  pedestrians_present: false
  approaching_vehicle: false
  occlusion_present: true
  occlusion_location: crosswalk_entrance
  scene_risk: medium
  recommended_action: slow_down
  confidence: 0.85
expected:
  decision: SLOW_OCCLUSION_RISK
  safe_linear_x_factor: 0.50
```
