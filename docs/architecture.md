# Architecture

## System Goal

Build an Isaac Sim + ROS2 MVP where a single elevated infrastructure camera helps an AMR cross an intersection safely. The VLM produces structured scene context only. A deterministic `hybrid_safety_node` combines that context with SPaT state and nominal Nav2 velocity, then publishes the final safe velocity command.

The MVP must prove the safety arbitration before full Isaac Sim, Nav2, and VLM integration.

## High-Level Data Flow

```text
Isaac Sim intersection scene
  -> infra_camera_node
  -> /infra_camera/image_raw
  -> vlm_scene_context_node
  -> /scene_context

spat_simulator_node
  -> /spat_state

nav2_cmd_source or dummy_cmd_vel_node
  -> /cmd_vel_nav2

/scene_context + /spat_state + /cmd_vel_nav2 + /robot_state
  -> hybrid_safety_node
  -> /safe_cmd_vel
  -> AMR base controller

experiment_logger_node
  <- /scene_context
  <- /spat_state
  <- /cmd_vel_nav2
  <- /safe_cmd_vel
  <- /decision_log
```

## ROS2 Nodes

| Node | MVP Phase | Responsibility |
| --- | --- | --- |
| `dummy_scene_context_node` | MVP 1 | Publishes scripted `/scene_context` JSON for safety-node testing. |
| `dummy_spat_simulator_node` | MVP 1 | Publishes scripted `/spat_state` JSON with signal phase and remaining time. |
| `dummy_cmd_vel_node` | MVP 1 | Publishes nominal `/cmd_vel_nav2` without requiring Nav2. |
| `hybrid_safety_node` | MVP 1 | Applies deterministic safety rules and publishes `/safe_cmd_vel` and `/decision_log`. |
| `experiment_logger_node` | MVP 1 | Records inputs, decisions, and final commands to JSONL/CSV logs. |
| `infra_camera_node` | MVP 2 | Bridges Isaac Sim infrastructure RGB camera frames to `/infra_camera/image_raw`. |
| `vlm_scene_context_node` | MVP 3 | Converts infrastructure images into structured scene-context JSON. |
| `nav2_cmd_source` | MVP 4 | Represents Nav2 output remapped to `/cmd_vel_nav2`. |
| `robot_state_bridge_node` | MVP 4 | Publishes AMR pose and velocity on `/robot_state`. |

## Topic Contract

Core topics:

| Topic | Type for MVP | Owner | Consumer |
| --- | --- | --- | --- |
| `/infra_camera/image_raw` | `sensor_msgs/msg/Image` | `infra_camera_node` | `vlm_scene_context_node` |
| `/scene_context` | `std_msgs/msg/String` JSON | `dummy_scene_context_node` or `vlm_scene_context_node` | `hybrid_safety_node`, `experiment_logger_node` |
| `/spat_state` | `std_msgs/msg/String` JSON | `dummy_spat_simulator_node` or `spat_simulator_node` | `hybrid_safety_node`, `experiment_logger_node` |
| `/cmd_vel_nav2` | `geometry_msgs/msg/Twist` | `dummy_cmd_vel_node` or Nav2 | `hybrid_safety_node`, `experiment_logger_node` |
| `/safe_cmd_vel` | `geometry_msgs/msg/Twist` | `hybrid_safety_node` | AMR controller, `experiment_logger_node` |
| `/robot_state` | `nav_msgs/msg/Odometry` | Isaac Sim or robot bridge | `hybrid_safety_node`, `experiment_logger_node` |
| `/decision_log` | `std_msgs/msg/String` JSON | `hybrid_safety_node` | `experiment_logger_node` |

JSON strings are acceptable for MVP. Custom ROS2 messages should be introduced only after the schema has stabilized.

## Scene Context Schema

`/scene_context` is produced by `vlm_scene_context_node` or `dummy_scene_context_node`.

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "frame_id": "infra_camera_optical_frame",
  "source": "dummy",
  "robot_visible": true,
  "robot_position_relative_to_crosswalk": "before_crosswalk",
  "crosswalk_occupied": false,
  "pedestrians_present": false,
  "pedestrian_location": "none",
  "approaching_vehicle": false,
  "vehicle_direction": "none",
  "occlusion_present": false,
  "occlusion_location": "none",
  "visibility_level": "normal",
  "scene_risk": "low",
  "risk_reason": "empty crosswalk and clear approach",
  "recommended_action": "proceed",
  "confidence": 0.90
}
```

Allowed values:

| Field | Values |
| --- | --- |
| `source` | `dummy`, `vlm`, `ground_truth`, `fallback` |
| `robot_position_relative_to_crosswalk` | `before_crosswalk`, `entering_crosswalk`, `inside_crosswalk`, `after_crosswalk`, `unknown` |
| `pedestrian_location` | `none`, `sidewalk_near_crosswalk`, `on_crosswalk`, `road_edge`, `unknown` |
| `vehicle_direction` | `none`, `left_to_right`, `right_to_left`, `toward_crosswalk`, `away_from_crosswalk`, `unknown` |
| `occlusion_location` | `none`, `left_side_of_crosswalk`, `right_side_of_crosswalk`, `crosswalk_entrance`, `vehicle_lane`, `unknown` |
| `visibility_level` | `normal`, `low_light`, `glare`, `rain`, `fog`, `unknown` |
| `scene_risk` | `low`, `medium`, `high`, `unknown` |
| `recommended_action` | `proceed`, `slow_down`, `wait`, `stop`, `emergency_stop` |

Conservative defaults:

```text
missing field -> treat as unknown
invalid enum -> treat as unknown
confidence < 0.60 -> scene_risk = unknown
scene_risk unknown -> stop unless robot is already inside crosswalk commit zone
```

## SPaT State Schema

`/spat_state` is produced by `dummy_spat_simulator_node` or `spat_simulator_node`.

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "intersection_id": "isaac_crosswalk_01",
  "signal_group": "ped_crossing_main",
  "current_signal_phase": "GREEN",
  "remaining_time": 12.5,
  "crosswalk_length": 6.5,
  "robot_nominal_velocity": 0.8,
  "safety_buffer": 1.0,
  "required_crossing_time": 9.125,
  "crossing_feasibility": true,
  "source": "simulated"
}
```

Allowed `current_signal_phase` values: `GREEN`, `YELLOW`, `RED`, `UNKNOWN`.

Crossing feasibility:

```text
required_crossing_time = crosswalk_length / robot_nominal_velocity + safety_buffer
crossing_feasibility = current_signal_phase == GREEN and remaining_time > required_crossing_time
```

Initial parameters:

```text
crosswalk_length = 6.5 m
robot_nominal_velocity = 0.8 m/s
safety_buffer = 1.0 s
required_crossing_time = 9.125 s
```

## Hybrid Safety Node

`hybrid_safety_node` owns the final decision. It must not call the VLM, query image data, or infer new scene facts. It only validates inputs and applies deterministic rules.

Inputs:

```text
/scene_context
/spat_state
/cmd_vel_nav2
/robot_state
```

Outputs:

```text
/safe_cmd_vel
/decision_log
```

Decision priority:

1. Emergency and invalid-input stops.
2. Red, unknown, or infeasible SPaT stops.
3. Crosswalk occupancy and high scene-risk stops.
4. Approaching vehicle and occlusion slowdowns.
5. Pass-through of nominal Nav2 command.

Initial decision logic:

```text
IF scene_context is stale OR spat_state is stale:
    stop, reason = STOP_STALE_INPUT
ELSE IF current_signal_phase in [RED, UNKNOWN]:
    stop, reason = STOP_SIGNAL
ELSE IF robot_position_relative_to_crosswalk is before_crosswalk AND crossing_feasibility is false:
    stop, reason = STOP_INSUFFICIENT_GREEN_TIME
ELSE IF robot_position_relative_to_crosswalk is inside_crosswalk:
    apply commit-zone policy
ELSE IF scene_risk in [high, unknown]:
    stop, reason = STOP_SCENE_RISK
ELSE IF crosswalk_occupied is true:
    stop, reason = STOP_CROSSWALK_OCCUPIED
ELSE IF recommended_action in [stop, emergency_stop, wait]:
    stop, reason = STOP_VLM_RECOMMENDATION
ELSE IF approaching_vehicle is true:
    scale /cmd_vel_nav2 by 0.30, reason = SLOW_APPROACHING_VEHICLE
ELSE IF occlusion_present is true AND scene_risk is medium:
    scale /cmd_vel_nav2 by 0.50, reason = SLOW_OCCLUSION_RISK
ELSE:
    pass /cmd_vel_nav2, reason = PROCEED
```

Commit-zone policy for MVP:

```text
IF robot_position_relative_to_crosswalk == inside_crosswalk AND current_signal_phase == GREEN:
    allow slow continuation unless high scene risk or occupied crosswalk is detected
IF robot_position_relative_to_crosswalk == inside_crosswalk AND current_signal_phase in [YELLOW, RED]:
    continue at capped speed if stopping would leave the robot inside the crosswalk
IF emergency_stop condition exists:
    stop regardless of commit zone
```

Command shaping:

```text
stop_cmd:
  linear.x = 0.0
  angular.z = 0.0

scale_cmd(nav2_cmd, factor):
  linear.x = clamp(nav2_cmd.linear.x * factor, 0.0, max_safe_linear_x)
  angular.z = clamp(nav2_cmd.angular.z * factor, -max_safe_angular_z, max_safe_angular_z)

pass_cmd:
  linear.x = clamp(nav2_cmd.linear.x, 0.0, max_safe_linear_x)
  angular.z = clamp(nav2_cmd.angular.z, -max_safe_angular_z, max_safe_angular_z)
```

Initial safety parameters:

```text
scene_context_timeout_sec = 0.5
spat_state_timeout_sec = 0.5
robot_state_timeout_sec = 1.0
max_safe_linear_x = 0.8
max_safe_angular_z = 1.0
slow_vehicle_scale = 0.30
slow_occlusion_scale = 0.50
min_vlm_confidence = 0.60
```

## Decision Log Schema

`/decision_log` should be emitted for every evaluated command.

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "decision_id": "000001",
  "decision": "SLOW_OCCLUSION_RISK",
  "safe_action": "slow_down",
  "input_summary": {
    "signal_phase": "GREEN",
    "crossing_feasibility": true,
    "scene_risk": "medium",
    "crosswalk_occupied": false,
    "approaching_vehicle": false,
    "occlusion_present": true,
    "robot_position_relative_to_crosswalk": "before_crosswalk"
  },
  "cmd_vel_nav2": {
    "linear_x": 0.8,
    "angular_z": 0.0
  },
  "safe_cmd_vel": {
    "linear_x": 0.4,
    "angular_z": 0.0
  }
}
```

## MVP Architecture Stages

### MVP 1: Deterministic Safety Loop

Run only:

```text
dummy_scene_context_node
dummy_spat_simulator_node
dummy_cmd_vel_node
hybrid_safety_node
experiment_logger_node
```

Success criteria:

```text
RED or UNKNOWN signal always produces zero /safe_cmd_vel
insufficient GREEN time stops before crosswalk entry
occupied crosswalk stops
medium occlusion slows
safe empty scene passes /cmd_vel_nav2
every decision is logged
```

### MVP 2: Isaac Sim Camera Bridge

Add:

```text
infra_camera_node
/infra_camera/image_raw
```

Success criteria:

```text
camera frame is published at stable rate
image frame_id and timestamp are valid
dummy scene context can still drive safety node
```

### MVP 3: VLM Scene Context

Add:

```text
vlm_scene_context_node
```

Success criteria:

```text
VLM emits valid JSON schema
invalid VLM output falls back to conservative unknown risk
basic scenes map to expected context fields
```

### MVP 4: Nav2 and Robot Control

Add:

```text
Nav2 stack remapped to /cmd_vel_nav2
AMR base controller subscribed to /safe_cmd_vel
robot_state_bridge_node
```

Success criteria:

```text
robot crosses in normal green scenario
robot stops for red, occupied crosswalk, and insufficient green time
safe command filtering does not break Nav2 command timing
```
