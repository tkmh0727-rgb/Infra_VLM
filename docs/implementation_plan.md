# Implementation Plan

## Development Rule

Do not start with full Isaac Sim + VLM + Nav2 integration. Implement the system in small stages, with `hybrid_safety_node` validated first using dummy ROS2 inputs.

The VLM never publishes velocity commands. It publishes `/scene_context` JSON only. `hybrid_safety_node` is the only node allowed to convert scene and signal state into `/safe_cmd_vel`.

## Target Repository Layout

```text
infra_vlm_isaacsim/
  docs/
    architecture.md
    topic_spec.md
    experiment_plan.md
    implementation_plan.md
  configs/
    safety_rules.yaml
    spat_config.yaml
    camera_config.yaml
    vlm_prompt.yaml
  experiments/
    scenario_01_normal.yaml
    scenario_02_pedestrian_occupied.yaml
    scenario_03_pedestrian_waiting.yaml
    scenario_04_approaching_vehicle.yaml
    scenario_05_occlusion_medium.yaml
    scenario_06_occlusion_high.yaml
    scenario_07_low_remaining_green.yaml
    scenario_08_red_signal.yaml
    scenario_09_unknown_signal.yaml
    scenario_10_nighttime_low_visibility.yaml
    scenario_11_commit_zone_yellow.yaml
    scenario_12_invalid_vlm_json.yaml
  isaac_sim/
    scene_setup.py
    camera_setup.py
    traffic_light_setup.py
    scenario_loader.py
  ros2_ws/src/
    dummy_inputs/
    spat_simulator/
    vlm_scene_context/
    hybrid_safety_node/
    experiment_logger/
```

This document is planning only. ROS2 package code should be created after these docs are reviewed.

## MVP 1: Dummy Safety Arbitration

Goal:

```text
Prove deterministic safety logic using scripted JSON and Twist inputs.
```

Nodes:

```text
dummy_scene_context_node
dummy_spat_simulator_node
dummy_cmd_vel_node
hybrid_safety_node
experiment_logger_node
```

Topics:

```text
dummy_scene_context_node -> /scene_context
dummy_spat_simulator_node -> /spat_state
dummy_cmd_vel_node -> /cmd_vel_nav2
hybrid_safety_node -> /safe_cmd_vel
hybrid_safety_node -> /decision_log
experiment_logger_node subscribes to all above
```

Implementation tasks:

1. Create ROS2 package `dummy_inputs`.
2. Create ROS2 package `hybrid_safety_node`.
3. Create ROS2 package `experiment_logger`.
4. Add `configs/safety_rules.yaml`.
5. Add scenario YAML files under `experiments/`.
6. Implement JSON validation for `/scene_context` and `/spat_state`.
7. Implement deterministic decision table.
8. Log every decision to `/decision_log`.
9. Run all MVP 1 scenarios and save logs.

`hybrid_safety_node` decision pseudocode:

```python
def decide(scene, spat, nav2_cmd, robot_state):
    if scene_is_invalid(scene):
        return stop_cmd(), "STOP_INVALID_SCENE_CONTEXT"

    if spat_is_invalid(spat):
        return stop_cmd(), "STOP_INVALID_SPAT_STATE"

    if scene_is_stale(scene):
        return stop_cmd(), "STOP_STALE_SCENE_CONTEXT"

    if spat_is_stale(spat):
        return stop_cmd(), "STOP_STALE_SPAT_STATE"

    if scene["confidence"] < min_vlm_confidence:
        return stop_cmd(), "STOP_LOW_CONFIDENCE_CONTEXT"

    phase = spat["current_signal_phase"]
    robot_zone = scene["robot_position_relative_to_crosswalk"]

    if phase in ["RED", "UNKNOWN"]:
        if robot_zone == "inside_crosswalk" and not emergency_condition(scene):
            return capped_cmd(nav2_cmd), "COMMIT_ZONE_CONTINUE"
        return stop_cmd(), "STOP_SIGNAL"

    if robot_zone == "before_crosswalk" and not spat["crossing_feasibility"]:
        return stop_cmd(), "STOP_INSUFFICIENT_GREEN_TIME"

    if emergency_condition(scene):
        return stop_cmd(), "STOP_COMMIT_ZONE_EMERGENCY"

    if scene["scene_risk"] in ["high", "unknown"]:
        return stop_cmd(), "STOP_SCENE_RISK"

    if scene["crosswalk_occupied"]:
        return stop_cmd(), "STOP_CROSSWALK_OCCUPIED"

    if scene["recommended_action"] in ["wait", "stop", "emergency_stop"]:
        return stop_cmd(), "STOP_VLM_RECOMMENDATION"

    if scene["approaching_vehicle"]:
        return scale_cmd(nav2_cmd, slow_vehicle_scale), "SLOW_APPROACHING_VEHICLE"

    if scene["occlusion_present"] and scene["scene_risk"] == "medium":
        return scale_cmd(nav2_cmd, slow_occlusion_scale), "SLOW_OCCLUSION_RISK"

    return pass_cmd(nav2_cmd), "PROCEED"
```

MVP 1 acceptance criteria:

```text
All stop scenarios publish /safe_cmd_vel.linear.x = 0.0
All slow scenarios publish expected scale factor
Normal scenario passes clamped Nav2 command
Invalid JSON and stale inputs stop
decision_log explains every output command
```

## MVP 2: Isaac Sim Infrastructure Camera

Goal:

```text
Publish a single elevated RGB camera from Isaac Sim into ROS2.
```

New node:

```text
infra_camera_node
```

Topics:

```text
/infra_camera/image_raw
/camera_info
```

Implementation tasks:

1. Create an Isaac Sim scene with one crosswalk, sidewalks, road lanes, traffic signal, AMR spawn pose, pedestrians, vehicles, and occlusion objects.
2. Add a single elevated camera at a traffic-light pole or intersection-corner pole.
3. Configure camera view to include crosswalk, AMR approach area, pedestrian waiting area, and partial vehicle approach lane.
4. Publish camera frames to `/infra_camera/image_raw`.
5. Keep `dummy_scene_context_node` active so safety behavior remains controlled.
6. Record sample frames for each experiment scenario.

Initial camera configuration target:

```yaml
infra_camera:
  frame_id: infra_camera_optical_frame
  resolution:
    width: 1280
    height: 720
  publish_rate_hz: 5
  mounting:
    height_m: 5.0
    pitch_deg: -35.0
    yaw_deg: 45.0
  view_targets:
    - crosswalk
    - robot_approach_area
    - pedestrian_waiting_area
    - vehicle_approach_lane
```

MVP 2 acceptance criteria:

```text
/infra_camera/image_raw publishes at stable rate
camera timestamps are valid
crosswalk and approach regions are visible
MVP 1 safety tests still pass with camera node running
```

## MVP 3: VLM Scene Context

Goal:

```text
Replace dummy scene context with image-derived structured JSON.
```

New node:

```text
vlm_scene_context_node
```

Inputs:

```text
/infra_camera/image_raw
```

Output:

```text
/scene_context
```

Implementation tasks:

1. Create `configs/vlm_prompt.yaml` with required JSON output format and allowed values.
2. Implement image capture and VLM request path.
3. Parse the VLM response as JSON.
4. Validate all required fields and enum values.
5. Add fallback context for malformed, missing, or low-confidence VLM output.
6. Compare VLM output with scripted scenario labels.
7. Keep safety logic unchanged.

VLM output contract:

```text
The VLM must output only scene context.
It must not output velocity commands.
It must not decide final robot control.
recommended_action is advisory and must be filtered by hybrid_safety_node.
```

Fallback scene context:

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "frame_id": "infra_camera_optical_frame",
  "source": "fallback",
  "robot_visible": false,
  "robot_position_relative_to_crosswalk": "unknown",
  "crosswalk_occupied": false,
  "pedestrians_present": false,
  "pedestrian_location": "unknown",
  "approaching_vehicle": false,
  "vehicle_direction": "unknown",
  "occlusion_present": true,
  "occlusion_location": "unknown",
  "visibility_level": "unknown",
  "scene_risk": "unknown",
  "risk_reason": "VLM output invalid or low confidence",
  "recommended_action": "stop",
  "confidence": 0.0
}
```

MVP 3 acceptance criteria:

```text
VLM JSON validity rate >= 95 percent on curated scenes
fallback is used for invalid output
unsafe high-risk scenes do not become low-risk proceed decisions
hybrid_safety_node behavior is unchanged for equivalent JSON inputs
```

## MVP 4: Nav2 and AMR Closed Loop

Goal:

```text
Use Nav2 for nominal path following while safety node filters final robot command.
```

New/activated components:

```text
Nav2 controller output remapped to /cmd_vel_nav2
AMR base controller subscribed to /safe_cmd_vel
robot_state_bridge_node
```

Implementation tasks:

1. Configure AMR model in Isaac Sim.
2. Configure map or navigation graph for approach-to-crosswalk route.
3. Remap Nav2 output from `/cmd_vel` to `/cmd_vel_nav2`.
4. Connect AMR controller input to `/safe_cmd_vel`.
5. Publish `/robot_state` as `nav_msgs/msg/Odometry`.
6. Add crosswalk-zone geometry to config.
7. Use `/robot_state` to compute or validate `robot_position_relative_to_crosswalk`.
8. Run all experiment scenarios closed-loop.

Crosswalk geometry config target:

```yaml
crosswalk:
  frame_id: map
  entry_line:
    p1: [0.0, -3.25]
    p2: [0.0, 3.25]
  exit_line:
    p1: [6.5, -3.25]
    p2: [6.5, 3.25]
  polygon:
    - [0.0, -3.25]
    - [6.5, -3.25]
    - [6.5, 3.25]
    - [0.0, 3.25]
```

MVP 4 acceptance criteria:

```text
robot follows Nav2 in normal scenario
robot stops before crosswalk on red and low remaining green
robot stops for occupied crosswalk and high-risk occlusion
robot slows for approaching vehicle and medium occlusion
robot does not stop inside crosswalk unless emergency condition exists
```

## Configuration Files to Add Later

### `configs/safety_rules.yaml`

```yaml
hybrid_safety_node:
  scene_context_timeout_sec: 0.5
  spat_state_timeout_sec: 0.5
  robot_state_timeout_sec: 1.0
  cmd_vel_timeout_sec: 0.5
  max_safe_linear_x: 0.8
  max_safe_angular_z: 1.0
  slow_vehicle_scale: 0.30
  slow_occlusion_scale: 0.50
  min_vlm_confidence: 0.60
  stop_on_yellow_before_crosswalk: true
  stop_on_unknown_scene_risk: true
  enable_commit_zone_policy: true
```

### `configs/spat_config.yaml`

```yaml
spat_simulator:
  intersection_id: isaac_crosswalk_01
  signal_group: ped_crossing_main
  crosswalk_length: 6.5
  robot_nominal_velocity: 0.8
  safety_buffer: 1.0
  phases:
    green_duration_sec: 20.0
    yellow_duration_sec: 3.0
    red_duration_sec: 20.0
```

### `configs/vlm_prompt.yaml`

```yaml
vlm_scene_context_node:
  output_schema_version: "1.0"
  allowed_actions:
    - proceed
    - slow_down
    - wait
    - stop
    - emergency_stop
  require_json_only: true
  conservative_on_uncertainty: true
```

## Implementation Order

1. Review and freeze docs in `docs/`.
2. Add YAML config files under `configs/`.
3. Add scenario YAML files under `experiments/`.
4. Implement MVP 1 ROS2 dummy nodes and safety node.
5. Run and log MVP 1 scenario tests.
6. Add Isaac Sim camera bridge for MVP 2.
7. Add VLM JSON context generation for MVP 3.
8. Add Nav2 and AMR closed-loop control for MVP 4.
9. Replace JSON string topics with custom ROS2 messages only after schema stability.

## Immediate Next Development Step

After documentation review, implement only MVP 1:

```text
ros2_ws/src/dummy_inputs
ros2_ws/src/hybrid_safety_node
ros2_ws/src/experiment_logger
configs/safety_rules.yaml
experiments/scenario_*.yaml
```

Do not implement Isaac Sim scene scripts, VLM calls, or Nav2 integration until MVP 1 passes deterministic safety tests.
