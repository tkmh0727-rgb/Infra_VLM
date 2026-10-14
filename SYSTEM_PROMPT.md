# Isaac Sim 기반 단일 인프라 카메라 활용 AMR 교차로 상황 이해 시스템

## 1. Project Overview

This repository is for implementing an Isaac Sim + ROS2 + Nav2 + VLM + SPaT based autonomous mobile robot crosswalk navigation system.

The goal of this project is to build an infrastructure-assisted AMR crossing framework where a single intersection infrastructure camera helps the robot understand crosswalk situations that are difficult to perceive using only onboard sensors.

This project is not a CARLA vehicle simulation project.
It is a robot-centered intersection simulation project based on Isaac Sim.

---

## 2. Research Objective

The target system uses a single infrastructure camera installed on a traffic light pole or intersection pole to observe the crosswalk area from an elevated viewpoint.

The infrastructure camera image is processed by a VLM-based scene understanding module. The VLM does not directly control the robot. Instead, it generates structured scene context such as crosswalk occupancy, pedestrian presence, approaching vehicle, occlusion, and scene risk.

The generated scene context is combined with SPaT signal information and Nav2 nominal velocity commands in a Hybrid Decision / Safety Node. The final output is a safe velocity command for the AMR.

The final purpose is to improve AMR crossing safety under limited onboard perception, occlusion, low camera height, nighttime conditions, and unstable traffic light recognition.

---

## 3. Core System Concept

The overall system structure is:

```text
Isaac Sim Intersection Environment
        ↓
Single Infrastructure Camera
        ↓
Intersection Image
        ↓
VLM-based Scene Context Understanding
        ↓
Scene Context
- robot_visible
- robot_position_relative_to_crosswalk
- crosswalk_occupied
- pedestrians_present
- approaching_vehicle
- occlusion_present
- scene_risk
- recommended_action

SPaT / R2X Signal Information
        ↓
Signal Context
- current_signal_phase
- remaining_time
- crossing_feasibility

Nav2
        ↓
Nominal /cmd_vel

Scene Context + Signal Context + Nav2 Command
        ↓
Hybrid Decision / Safety Node
        ↓
Safe /cmd_vel
        ↓
Autonomous Mobile Robot
```

---

## 4. Important Design Principle

The VLM must not be used as a direct robot controller.

The VLM is only responsible for generating structured scene context from the infrastructure camera image.

The final control decision must be made by a deterministic rule-based Hybrid Decision / Safety Node.

This is important for safety, interpretability, debugging, and research reproducibility.

---

## 5. Isaac Sim Environment Requirements

The Isaac Sim environment should include:

* A small intersection or single crosswalk environment
* Sidewalk and road regions
* Crosswalk markings
* Traffic light or pedestrian signal
* AMR robot model
* Single infrastructure RGB camera
* Pedestrians
* Vehicles
* Static occlusion objects

  * parked vehicle
  * pole
  * bus stop
  * wall
  * roadside object
* Daytime, nighttime, and low-visibility conditions if possible

The infrastructure camera should be placed at an elevated position, such as:

* traffic light pole
* intersection corner pole
* overhead crosswalk viewpoint

The camera should observe:

* crosswalk area
* AMR approach area
* pedestrian waiting area
* partial vehicle approach area
* occlusion-prone regions

---

## 6. ROS2 Node Structure

The expected ROS2 system should include the following nodes.

```text
ROS2 Nodes

1. infra_camera_node
   - Publishes infrastructure camera image from Isaac Sim.

2. spat_simulator_node
   - Publishes current signal phase and remaining signal time.

3. vlm_scene_context_node
   - Subscribes to infrastructure camera image.
   - Generates structured scene context using a VLM or dummy context during MVP testing.

4. nav2_cmd_source
   - Provides nominal Nav2 /cmd_vel command.
   - During early MVP testing, this can be replaced with a dummy cmd_vel publisher.

5. hybrid_safety_node
   - Subscribes to scene context, SPaT state, and Nav2 cmd_vel.
   - Publishes safe_cmd_vel.

6. experiment_logger_node
   - Logs scene context, SPaT state, Nav2 command, final safe command, and decision result.
```

---

## 7. ROS2 Topic Structure

Use the following topic structure as the initial design.

| Topic                     | Type                            | Description                                            |
| ------------------------- | ------------------------------- | ------------------------------------------------------ |
| `/infra_camera/image_raw` | `sensor_msgs/Image`             | RGB image from the single infrastructure camera        |
| `/scene_context`          | `std_msgs/String` or custom msg | VLM-generated scene context in JSON format             |
| `/spat_state`             | `std_msgs/String` or custom msg | Signal phase, remaining time, and crossing feasibility |
| `/cmd_vel_nav2`           | `geometry_msgs/Twist`           | Nominal velocity command from Nav2                     |
| `/safe_cmd_vel`           | `geometry_msgs/Twist`           | Final safe velocity command                            |
| `/robot_state`            | `nav_msgs/Odometry`             | Robot pose and velocity                                |
| `/decision_log`           | `std_msgs/String`               | Hybrid safety decision log                             |

For early implementation, JSON strings are acceptable.
After the MVP works, custom ROS2 messages can be introduced.

---

## 8. Scene Context JSON Schema

The VLM scene context output must be structured as JSON.

Example:

```json
{
  "timestamp": 0.0,
  "robot_visible": true,
  "robot_position_relative_to_crosswalk": "before_crosswalk",
  "crosswalk_occupied": false,
  "pedestrians_present": true,
  "pedestrian_location": "sidewalk_near_crosswalk",
  "approaching_vehicle": false,
  "vehicle_direction": "none",
  "occlusion_present": true,
  "occlusion_location": "right_side_of_crosswalk",
  "scene_risk": "medium",
  "risk_reason": "occlusion exists near the crosswalk entrance",
  "recommended_action": "slow_down"
}
```

Allowed values:

```text
robot_position_relative_to_crosswalk:
- before_crosswalk
- entering_crosswalk
- inside_crosswalk
- after_crosswalk
- unknown

scene_risk:
- low
- medium
- high
- unknown

recommended_action:
- proceed
- slow_down
- wait
- stop
- emergency_stop
```

If the VLM output is uncertain, the system should apply conservative behavior.

---

## 9. SPaT State JSON Schema

The SPaT simulator should publish signal state and remaining time.

Example:

```json
{
  "timestamp": 0.0,
  "current_signal_phase": "GREEN",
  "remaining_time": 12.5,
  "crossing_feasibility": true,
  "required_crossing_time": 9.125
}
```

Allowed signal phases:

```text
current_signal_phase:
- GREEN
- RED
- YELLOW
- UNKNOWN
```

Crossing feasibility should be computed as:

```text
T_required = crosswalk_length / robot_nominal_velocity + safety_buffer

if remaining_time > T_required:
    crossing_feasibility = true
else:
    crossing_feasibility = false
```

Initial parameter values:

```text
crosswalk_length = 6.5 m
robot_nominal_velocity = 0.8 m/s
safety_buffer = 1.0 s
```

---

## 10. Hybrid Decision / Safety Node Logic

The Hybrid Safety Node combines:

```text
1. VLM scene context
2. SPaT signal context
3. Nav2 nominal cmd_vel
```

The output is `/safe_cmd_vel`.

Basic decision rules:

```text
IF signal phase is RED:
    stop

ELSE IF signal phase is UNKNOWN:
    stop

ELSE IF crossing_feasibility is false:
    wait or stop before entering crosswalk

ELSE IF scene_risk is high:
    stop

ELSE IF crosswalk_occupied is true:
    stop

ELSE IF approaching_vehicle is true:
    slow down or stop

ELSE IF occlusion_present is true and scene_risk is medium:
    reduce velocity

ELSE:
    follow Nav2 cmd_vel
```

Example pseudocode:

```python
def hybrid_decision(scene_context, spat_state, nav2_cmd):
    if spat_state["current_signal_phase"] in ["RED", "UNKNOWN"]:
        return stop_cmd(), "STOP_SIGNAL"

    if not spat_state["crossing_feasibility"]:
        return stop_cmd(), "STOP_INSUFFICIENT_GREEN_TIME"

    if scene_context["scene_risk"] == "high":
        return stop_cmd(), "STOP_HIGH_SCENE_RISK"

    if scene_context["crosswalk_occupied"]:
        return stop_cmd(), "STOP_CROSSWALK_OCCUPIED"

    if scene_context["approaching_vehicle"]:
        return scale_cmd(nav2_cmd, 0.3), "SLOW_APPROACHING_VEHICLE"

    if scene_context["occlusion_present"] and scene_context["scene_risk"] == "medium":
        return scale_cmd(nav2_cmd, 0.5), "SLOW_OCCLUSION_RISK"

    return nav2_cmd, "PROCEED"
```

---

## 11. MVP Implementation Strategy

Do not implement the full Isaac Sim + VLM + Nav2 system immediately.

The first MVP should test only the Hybrid Safety Node using dummy inputs.

### MVP 1

```text
dummy_cmd_vel_node
dummy_spat_simulator_node
dummy_scene_context_node
        ↓
hybrid_safety_node
        ↓
/safe_cmd_vel
```

Goal:

* Confirm that the rule-based safety logic works.
* Confirm that `/safe_cmd_vel` changes correctly according to signal phase and scene risk.
* Confirm that decision logs are saved.

### MVP 2

Add Isaac Sim camera image publishing.

```text
Isaac Sim Camera
        ↓
/infra_camera/image_raw
        ↓
dummy or real vlm_scene_context_node
```

Goal:

* Confirm that the infrastructure camera image is available in ROS2.
* Confirm that the scene context node can subscribe to the image topic.

### MVP 3

Connect simple VLM-based scene context generation.

Goal:

* Convert infrastructure camera image into JSON scene context.
* Test basic scenarios:

  * empty crosswalk
  * pedestrian on crosswalk
  * vehicle approaching
  * occlusion near crosswalk

### MVP 4

Connect Nav2 and AMR simulation.

Goal:

* Use Nav2-generated `/cmd_vel`.
* Filter the command through the Hybrid Safety Node.
* Control the AMR using `/safe_cmd_vel`.

---

## 12. Recommended Repository Structure

Use the following repository structure.

```text
infra_vlm_isaacsim/
├── README.md
├── SYSTEM_PROMPT.md
├── docs/
│   ├── architecture.md
│   ├── topic_spec.md
│   ├── experiment_plan.md
│   └── implementation_plan.md
├── isaac_sim/
│   ├── scene_setup.py
│   ├── camera_setup.py
│   ├── traffic_light_setup.py
│   └── scenario_loader.py
├── ros2_ws/
│   └── src/
│       ├── spat_simulator/
│       ├── vlm_scene_context/
│       ├── hybrid_safety_node/
│       ├── dummy_inputs/
│       └── experiment_logger/
├── configs/
│   ├── camera_config.yaml
│   ├── spat_config.yaml
│   ├── safety_rules.yaml
│   └── vlm_prompt.yaml
├── experiments/
│   ├── scenario_01_normal.yaml
│   ├── scenario_02_pedestrian_occupied.yaml
│   ├── scenario_03_approaching_vehicle.yaml
│   ├── scenario_04_occlusion.yaml
│   ├── scenario_05_low_remaining_green.yaml
│   └── scenario_06_nighttime.yaml
└── logs/
```

---

## 13. Experiment Scenarios

The system should support the following scenarios.

### Scenario 1: Normal Crossing

* Green signal
* Enough remaining time
* No pedestrian
* No vehicle
* No occlusion
* Expected behavior: proceed

### Scenario 2: Pedestrian Occupied Crosswalk

* Green signal
* Enough remaining time
* Pedestrian on crosswalk
* Expected behavior: stop or wait

### Scenario 3: Approaching Vehicle

* Green signal
* Vehicle approaching the crosswalk area
* Expected behavior: slow down or stop

### Scenario 4: Occlusion Near Crosswalk

* Green signal
* Occlusion near crosswalk entrance
* Risk is medium or high
* Expected behavior: slow down or stop depending on risk level

### Scenario 5: Low Remaining Green Time

* Green signal
* Remaining time is not enough for AMR crossing
* Expected behavior: stop before entering crosswalk

### Scenario 6: Red Signal

* Red signal
* Expected behavior: stop regardless of scene context

### Scenario 7: Nighttime or Low Visibility

* Low illumination
* VLM uncertainty may increase
* Expected behavior: conservative decision if uncertainty is high

---

## 14. Evaluation Metrics

Use the following metrics.

| Metric                   | Description                                                                          |
| ------------------------ | ------------------------------------------------------------------------------------ |
| Crossing Success Rate    | Ratio of successful crossings under valid signal and safety conditions               |
| Red-light Violation Rate | Ratio of cases where the robot enters the crosswalk during red signal                |
| Unsafe Entry Rate        | Ratio of cases where the robot enters despite pedestrian, vehicle, or occlusion risk |
| Waiting Time             | Time spent waiting before crossing                                                   |
| Decision Stability       | Number of stop-and-go command changes                                                |
| False Stop Rate          | Robot stops even though the scene is safe                                            |
| False Proceed Rate       | Robot proceeds even though the scene is unsafe                                       |
| VLM Context Accuracy     | Accuracy of scene context prediction compared to ground truth                        |
| Failure Case Type        | Cause of failure such as VLM error, SPaT error, timing issue, or occlusion ambiguity |

---

## 15. Implementation Rules

Follow these rules during implementation.

1. Do not directly use VLM output as robot velocity command.
2. Always convert VLM output into structured JSON context.
3. Keep the Hybrid Safety Node rule-based and interpretable.
4. Use conservative behavior when scene context is uncertain.
5. If signal phase is RED or UNKNOWN, the robot must stop.
6. If remaining green time is insufficient, the robot must not enter the crosswalk.
7. If the robot is already inside the crosswalk, apply a separate commit-zone policy.
8. Log every decision with input context and output command.
9. Start with dummy nodes before integrating Isaac Sim and real VLM.
10. Keep configuration values in YAML files instead of hardcoding them.

---

## 16. First Development Task

Before writing implementation code, create the following documentation files:

```text
docs/architecture.md
docs/topic_spec.md
docs/experiment_plan.md
docs/implementation_plan.md
```

These files should define:

1. Overall system architecture
2. ROS2 node and topic structure
3. JSON schema for scene context and SPaT state
4. Hybrid Safety Node decision logic
5. MVP development order
6. Experiment scenarios and metrics

Do not generate ROS2 implementation code until these documents are created and reviewed.

---

## 17. Expected Answer Style

When assisting with this repository, respond in a practical research-development style.

Each answer should include:

1. What should be implemented
2. Why it is needed
3. Where the file should be located
4. How it connects to the full system
5. Minimal code or pseudocode when necessary
6. Next concrete development step

Avoid vague explanations.
Prioritize executable implementation plans, ROS2 node structure, topic flow, JSON schema, YAML configuration, and experiment design.
