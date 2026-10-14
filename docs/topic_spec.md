# Topic Spec

## Naming Rules

Use stable, explicit topic names for the MVP. Avoid replacing these names until the logger and experiment scenarios are stable.

```text
/infra_camera/image_raw
/scene_context
/spat_state
/cmd_vel_nav2
/safe_cmd_vel
/robot_state
/decision_log
```

All JSON topics use UTF-8 encoded `std_msgs/msg/String` during MVP. Every JSON payload must include `schema_version` and `timestamp`.

## Nodes and Topics

| Node | Publishes | Subscribes |
| --- | --- | --- |
| `dummy_scene_context_node` | `/scene_context` | none |
| `dummy_spat_simulator_node` | `/spat_state` | none |
| `dummy_cmd_vel_node` | `/cmd_vel_nav2` | none |
| `infra_camera_node` | `/infra_camera/image_raw`, `/camera_info` | Isaac Sim camera source |
| `vlm_scene_context_node` | `/scene_context` | `/infra_camera/image_raw`, optional `/camera_info` |
| `hybrid_safety_node` | `/safe_cmd_vel`, `/decision_log` | `/scene_context`, `/spat_state`, `/cmd_vel_nav2`, `/robot_state` |
| `experiment_logger_node` | log files | `/scene_context`, `/spat_state`, `/cmd_vel_nav2`, `/safe_cmd_vel`, `/robot_state`, `/decision_log` |
| `robot_state_bridge_node` | `/robot_state` | Isaac Sim robot state source |

## Topic Details

### `/infra_camera/image_raw`

Type:

```text
sensor_msgs/msg/Image
```

Publisher:

```text
infra_camera_node
```

Expected fields:

```text
header.frame_id = infra_camera_optical_frame
encoding = rgb8 or bgr8
height, width > 0
step matches image width and encoding
```

Initial rate:

```text
5-10 Hz for MVP VLM testing
```

### `/camera_info`

Type:

```text
sensor_msgs/msg/CameraInfo
```

Publisher:

```text
infra_camera_node
```

Use:

```text
Optional for MVP. Required later if projecting image detections into crosswalk regions.
```

### `/scene_context`

Type:

```text
std_msgs/msg/String
```

Publisher:

```text
dummy_scene_context_node or vlm_scene_context_node
```

Consumer:

```text
hybrid_safety_node
experiment_logger_node
```

Schema:

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "frame_id": "infra_camera_optical_frame",
  "source": "vlm",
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
  "risk_reason": "clear crosswalk",
  "recommended_action": "proceed",
  "confidence": 0.90
}
```

Field requirements:

| Field | Required | Type | Notes |
| --- | --- | --- | --- |
| `schema_version` | yes | string | Initial value `1.0`. |
| `timestamp` | yes | number | ROS time seconds or Isaac Sim sim-time seconds. |
| `frame_id` | yes | string | Usually `infra_camera_optical_frame`. |
| `source` | yes | string | `dummy`, `vlm`, `ground_truth`, or `fallback`. |
| `robot_visible` | yes | boolean | False is allowed when occluded or outside view. |
| `robot_position_relative_to_crosswalk` | yes | string | Controls pre-entry and commit-zone rules. |
| `crosswalk_occupied` | yes | boolean | True if pedestrian, vehicle, or obstacle occupies crossing path. |
| `pedestrians_present` | yes | boolean | True if any pedestrian is near or on crosswalk. |
| `pedestrian_location` | yes | string | Coarse location enum. |
| `approaching_vehicle` | yes | boolean | True if vehicle may conflict with crossing. |
| `vehicle_direction` | yes | string | Coarse direction enum. |
| `occlusion_present` | yes | boolean | True if crosswalk conflict area is hidden. |
| `occlusion_location` | yes | string | Coarse occlusion enum. |
| `visibility_level` | yes | string | Used to detect low-confidence scenes. |
| `scene_risk` | yes | string | `low`, `medium`, `high`, `unknown`. |
| `risk_reason` | yes | string | Human-readable debug reason. |
| `recommended_action` | yes | string | Advisory only; not direct control. |
| `confidence` | yes | number | Range `0.0` to `1.0`. |

Allowed values:

```text
source:
  dummy, vlm, ground_truth, fallback

robot_position_relative_to_crosswalk:
  before_crosswalk, entering_crosswalk, inside_crosswalk, after_crosswalk, unknown

pedestrian_location:
  none, sidewalk_near_crosswalk, on_crosswalk, road_edge, unknown

vehicle_direction:
  none, left_to_right, right_to_left, toward_crosswalk, away_from_crosswalk, unknown

occlusion_location:
  none, left_side_of_crosswalk, right_side_of_crosswalk, crosswalk_entrance, vehicle_lane, unknown

visibility_level:
  normal, low_light, glare, rain, fog, unknown

scene_risk:
  low, medium, high, unknown

recommended_action:
  proceed, slow_down, wait, stop, emergency_stop
```

Validation behavior in `hybrid_safety_node`:

```text
JSON parse error -> STOP_INVALID_SCENE_CONTEXT
missing required field -> STOP_INVALID_SCENE_CONTEXT
invalid enum -> STOP_INVALID_SCENE_CONTEXT
confidence < min_vlm_confidence -> STOP_LOW_CONFIDENCE_CONTEXT
stale timestamp -> STOP_STALE_SCENE_CONTEXT
```

### `/spat_state`

Type:

```text
std_msgs/msg/String
```

Publisher:

```text
dummy_spat_simulator_node or spat_simulator_node
```

Schema:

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

Allowed values:

```text
current_signal_phase:
  GREEN, YELLOW, RED, UNKNOWN

source:
  simulated, scripted, external, fallback
```

Feasibility rule:

```text
required_crossing_time = crosswalk_length / robot_nominal_velocity + safety_buffer
crossing_feasibility = current_signal_phase == GREEN and remaining_time > required_crossing_time
```

Validation behavior:

```text
JSON parse error -> STOP_INVALID_SPAT_STATE
current_signal_phase RED -> STOP_SIGNAL
current_signal_phase UNKNOWN -> STOP_SIGNAL
stale timestamp -> STOP_STALE_SPAT_STATE
crossing_feasibility false before crosswalk -> STOP_INSUFFICIENT_GREEN_TIME
```

### `/cmd_vel_nav2`

Type:

```text
geometry_msgs/msg/Twist
```

Publisher:

```text
dummy_cmd_vel_node or Nav2 controller server remap
```

Consumer:

```text
hybrid_safety_node
```

Initial constraints:

```text
linear.x >= 0.0
linear.x <= 0.8
abs(angular.z) <= 1.0
linear.y = 0.0
linear.z = 0.0
angular.x = 0.0
angular.y = 0.0
```

### `/safe_cmd_vel`

Type:

```text
geometry_msgs/msg/Twist
```

Publisher:

```text
hybrid_safety_node
```

Consumer:

```text
AMR base controller
experiment_logger_node
```

Output modes:

| Mode | `linear.x` | `angular.z` | Typical decision |
| --- | --- | --- | --- |
| stop | `0.0` | `0.0` | `STOP_SIGNAL`, `STOP_SCENE_RISK` |
| slow vehicle | `0.30 * cmd_vel_nav2.linear.x` | scaled | `SLOW_APPROACHING_VEHICLE` |
| slow occlusion | `0.50 * cmd_vel_nav2.linear.x` | scaled | `SLOW_OCCLUSION_RISK` |
| proceed | clamped Nav2 command | clamped Nav2 command | `PROCEED` |

### `/robot_state`

Type:

```text
nav_msgs/msg/Odometry
```

Publisher:

```text
robot_state_bridge_node or Isaac Sim ROS bridge
```

Use by safety node:

```text
Determine whether robot is before, entering, inside, or after crosswalk.
MVP may trust scene_context.robot_position_relative_to_crosswalk first.
Later versions should compute crosswalk relation geometrically from /robot_state.
```

### `/decision_log`

Type:

```text
std_msgs/msg/String
```

Publisher:

```text
hybrid_safety_node
```

Schema:

```json
{
  "schema_version": "1.0",
  "timestamp": 0.0,
  "decision_id": "000001",
  "decision": "PROCEED",
  "safe_action": "proceed",
  "rule_id": "R_PROCEED_001",
  "input_summary": {
    "signal_phase": "GREEN",
    "remaining_time": 12.5,
    "crossing_feasibility": true,
    "scene_risk": "low",
    "crosswalk_occupied": false,
    "approaching_vehicle": false,
    "occlusion_present": false,
    "robot_position_relative_to_crosswalk": "before_crosswalk",
    "scene_confidence": 0.9
  },
  "cmd_vel_nav2": {
    "linear_x": 0.8,
    "angular_z": 0.0
  },
  "safe_cmd_vel": {
    "linear_x": 0.8,
    "angular_z": 0.0
  }
}
```

Allowed `decision` values:

```text
STOP_INVALID_SCENE_CONTEXT
STOP_INVALID_SPAT_STATE
STOP_STALE_SCENE_CONTEXT
STOP_STALE_SPAT_STATE
STOP_LOW_CONFIDENCE_CONTEXT
STOP_SIGNAL
STOP_INSUFFICIENT_GREEN_TIME
STOP_COMMIT_ZONE_EMERGENCY
STOP_SCENE_RISK
STOP_CROSSWALK_OCCUPIED
STOP_VLM_RECOMMENDATION
SLOW_APPROACHING_VEHICLE
SLOW_OCCLUSION_RISK
COMMIT_ZONE_CONTINUE
PROCEED
```

## Timing Requirements

Initial MVP rates:

| Topic | Rate |
| --- | --- |
| `/scene_context` | 2-5 Hz |
| `/spat_state` | 5-10 Hz |
| `/cmd_vel_nav2` | 10-20 Hz |
| `/safe_cmd_vel` | 10-20 Hz |
| `/robot_state` | 10-30 Hz |
| `/decision_log` | same as `/safe_cmd_vel` or on decision changes |

Timeouts:

```text
scene_context_timeout_sec = 0.5
spat_state_timeout_sec = 0.5
robot_state_timeout_sec = 1.0
cmd_vel_timeout_sec = 0.5
```

## Initial YAML Parameters

Target file later:

```text
configs/safety_rules.yaml
```

Suggested contents:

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
