# Isaac Sim Delivery Robot — ROS 2 / FAST-LIO2 / CmdVel 현재 구성 정리

## 0. 목적

Isaac Sim에서 실제 Delivery Robot의 운용 구조를 최대한 유사하게 구성한다.

최종 목표 흐름:

```text
Isaac Sim Delivery Robot
        │
        ├─ Livox-like 3D LiDAR → /livox/lidar
        ├─ IMU                  → /livox/imu
        ├─ ZED2i Camera
        └─ /cmd_vel Subscriber
                     │
                     ▼
              4-Wheel Drive
                     │
                     ▼
              FAST-LIO2 / Nav2
```

실제 로봇과 동일하게 상위 제어 인터페이스는 `geometry_msgs/msg/Twist` 타입의 `/cmd_vel`을 사용한다.

사용 필드:

```text
linear.x   : 전진 / 후진
angular.z  : 회전

linear.y/z   : 사용하지 않음
angular.x/y  : 사용하지 않음
```

---

# 1. Delivery Robot 기본 구조

```text
/World/Delivery_Robot
├─ base_footprint
│  ├─ visuals
│  ├─ collisions
│  ├─ livox_mount
│  │  └─ livox_link
│  │     └─ Example_Rotary
│  ├─ camera_mount
│  │  └─ zed2i_camera_link
│  │     └─ zed2i_camera_center
│  │        ├─ zed2i_left_camera_frame
│  │        │  └─ left_camera
│  │        └─ zed2i_right_camera_frame
│  │           └─ right_camera
│  └─ Imu_Sensor
├─ front_left_wheel
├─ front_right_wheel
├─ rear_left_wheel
├─ rear_right_wheel
├─ joints
├─ Looks
└─ Graphs
   ├─ Odometry
   ├─ JointStates
   ├─ LivoxLidar
   ├─ ZED2i_Left
   ├─ ZED2i_Right
   ├─ LivoxIMU
   └─ CmdVel
```

Articulation Root:

```text
/World/Delivery_Robot
```

`base_footprint`은 Rigid Body로 유지한다.

---

# 2. Wheel Joint

4개 구동 Joint:

```text
front_left_wheel_joint
front_right_wheel_joint
rear_left_wheel_joint
rear_right_wheel_joint
```

최종 wheel velocity 배열 순서:

```text
Input0 = front_left_wheel_joint
Input1 = front_right_wheel_joint
Input2 = rear_left_wheel_joint
Input3 = rear_right_wheel_joint
```

실제 구동 조건:

```text
Input0 = Input2 = Left
Input1 = Input3 = Right
```

즉:

```text
[L, R, L, R]
```

형태로 Articulation Controller에 전달한다.

---

# 3. 실제 로봇의 /cmd_vel 운용 구조

실제 로봇:

```text
/cmd_vel
geometry_msgs/Twist
    │
    ├─ linear.x
    └─ angular.z
          │
          ▼
cmd_vel_to_can_node
          │
          ▼
CAN Frame 0x351
          │
          ▼
Motor Controller
          │
          ▼
4 Wheels
```

CAN 변환:

```text
linear_raw  = 10000 + linear  * 500
angular_raw = 10000 + angular * 500

linear clamp  : -1.0 ~ 1.0
angular clamp : -2.0 ~ 2.0
```

CAN encoding은 하드웨어 통신용이므로 Isaac Sim에는 재현하지 않는다.

Isaac Sim:

```text
/cmd_vel
    │
    ▼
Differential Controller
    │
    ▼
[L, R]
    │
    ▼
[L, R, L, R]
    │
    ▼
Articulation Controller
    │
    ▼
4 Wheels
```

---

# 4. CmdVel Action Graph

Graph:

```text
/World/Delivery_Robot/Graphs/CmdVel
```

사용 노드:

```text
On Playback Tick
ROS2 Context
ROS2 Subscribe Twist
Break 3-Vector        # Linear
Break 3-Vector        # Angular
Differential Controller
Get Array Index       # Left
Get Array Index       # Right
Make Array            # [L,R,L,R]
Articulation Controller
```

## 연결

```text
ROS2 Context.Context
    → ROS2 Subscribe Twist.Context

On Playback Tick.Tick
    → ROS2 Subscribe Twist.Exec In

On Playback Tick.Tick
    → Differential Controller.Exec In

On Playback Tick.Tick
    → Articulation Controller.Exec In

ROS2 Subscribe Twist.Linear Velocity
    → BreakLinear

BreakLinear.X
    → Differential Controller.Desired Linear Velocity

ROS2 Subscribe Twist.Angular Velocity
    → BreakAngular

BreakAngular.Z
    → Differential Controller.Desired Angular Velocity
```

Differential Controller 출력:

```text
Velocity Command = [Left, Right]
```

```text
GetLeft.Index  = 0
GetRight.Index = 1
```

```text
Differential Controller.Velocity Command
    → GetLeft.Array

Differential Controller.Velocity Command
    → GetRight.Array
```

4륜 배열:

```text
GetLeft.Value  → Make Array Input0
GetRight.Value → Make Array Input1
GetLeft.Value  → Make Array Input2
GetRight.Value → Make Array Input3
```

최종 결과:

```text
[L, R, L, R]
```

Articulation Controller:

```text
Target Prim = /World/Delivery_Robot

jointNames:
[0] front_left_wheel_joint
[1] front_right_wheel_joint
[2] rear_left_wheel_joint
[3] rear_right_wheel_joint
```

```text
Make Array.Array
    → Articulation Controller.Velocity Command
```

기존 수동 `Velocity_Controller`는 CmdVel Graph와 충돌하지 않도록 Deactivate 상태로 유지한다.

---

# 5. Wheel Geometry

Isaac Sim 모델에서 직접 측정한 결과:

```text
Front wheel distance : 0.633400 m
Rear wheel distance  : 0.613000 m

wheelDistance        : 0.623200 m
wheelRadius          : 0.214969 m
```

Differential Controller 설정:

```text
wheelDistance = 0.6232
wheelRadius   = 0.214969

maxLinearSpeed  = 1.0
maxAngularSpeed = 2.0
```

---

# 6. teleop_twist_keyboard

현재 `teleop_twist_keyboard`로 Isaac Sim Delivery Robot이 정상적으로 움직이는 것까지 확인했다.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

구동 파이프라인:

```text
teleop_twist_keyboard
        │
        ▼
     /cmd_vel
        │
        ▼
ROS2 Subscribe Twist
        │
        ▼
Differential Controller
        │
        ▼
[L,R,L,R]
        │
        ▼
Articulation Controller
        │
        ▼
Delivery Robot
```

---

# 7. LiDAR / IMU

LiDAR:

```text
/livox/lidar
sensor_msgs/msg/PointCloud2
```

현재 실제 PointCloud2:

```text
frame_id: livox_frame
height: 1
width: 17645
point_step: 12

fields:
- x
- y
- z
```

현재 필드:

```text
x         ✅
y         ✅
z         ✅
intensity ❌
timestamp ❌
ring      ❌
```

IMU:

```text
/livox/imu
sensor_msgs/msg/Imu
```

LiDAR와 IMU는 동일한 Isaac Simulation Time을 사용하도록 구성했고, 이전 timestamp mismatch 문제는 해결된 상태이다.

---

# 8. FAST-LIO2 현재 상태

초기 문제:

```text
Isaac Sim /livox/lidar
  → sensor_msgs/PointCloud2

FAST-LIO config
  → Livox CustomMsg 입력 기대
```

수정:

```text
src/FAST_LIO_ROS2/config/mid360.yaml

lidar_type:
1 → 5
```

재빌드 후 LiDAR callback이 정상 호출되고 FAST-LIO2 mapping이 동작하는 것을 확인했다.

현재:

```text
/livox/lidar + /livox/imu
        │
        ▼
     FAST-LIO2
        │
        ├─ Odometry
        ├─ registered cloud
        └─ map
```

까지 동작한다.

---

# 9. 현재 FAST-LIO Warning

FAST-LIO 실행 시 반복:

```text
Failed to find match for field 'intensity'.
```

원인:

```text
Isaac Sim PointCloud2 fields = x, y, z
```

인데 FAST-LIO/PCL 전처리에서 intensity가 있는 Point type으로 변환하려 하기 때문이다.

현재 mapping 자체는 동작하고 있으므로 intensity 누락만으로 mapping이 중단되지는 않는다.

더 중요한 개선 대상은 **per-point timestamp**이다.

현재 PointCloud에는 각 point의 측정 시각이 없다. 움직이는 Rotary LiDAR에서 FAST-LIO motion undistortion 정확도에 영향을 줄 수 있으므로 추후 개선 대상이다.

---

# 10. 현재 성능 문제

FAST-LIO를 실행하고 mapping까지 진행하면 로봇이 평소보다 느리게 보인다.

현재는 원인을 확정하지 않았다.

확인 후보:

```text
A. /cmd_vel 값 자체
B. Isaac Sim이 real-time보다 느리게 실행됨
C. RTX LiDAR + ZED Left/Right + IMU + ROS2 Bridge 부하
D. FAST-LIO / RViz CPU 부하
E. PointCloud publish rate 저하
```

검증:

```bash
ros2 topic echo /cmd_vel --once
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /clock
```

FAST-LIO ON/OFF에서 LiDAR/IMU Hz를 비교한다.

Mapping 성능 검증 시에는 ZED camera가 필수가 아니므로:

```text
ZED2i_Left  → temporary deactivate
ZED2i_Right → temporary deactivate
```

한 뒤 LiDAR + IMU + CmdVel만 동작시켜 비교할 수 있다.

---

# 11. 다음 우선 작업

## Priority 1 — SLAM 입력 및 성능 안정화

- `/livox/lidar` Hz 확인
- `/livox/imu` Hz 확인
- `/clock` 진행 속도 확인
- FAST-LIO ON/OFF 성능 비교
- ZED camera ON/OFF 비교

## Priority 2 — RTX LiDAR metadata

현재:

```text
x, y, z
```

를 가능하면:

```text
x
y
z
intensity
timestamp
```

로 개선한다.

단, **Isaac Sim 5.0.0에서 실제로 존재하는 Node/Property/API를 먼저 확인한 뒤 수정**한다.

## Priority 3 — FAST-LIO preprocess warning 정리

Isaac Sim이 intensity를 제공하지 못하면 generic PointCloud handler에서:

```text
XYZ 입력
→ internal intensity = 0
```

으로 명시적으로 처리하여 반복 warning을 없앨 수 있다.

## Priority 4 — Nav2

FAST-LIO mapping 안정화 후:

```text
FAST-LIO 3D Map
      ↓
2D Occupancy Map
      ↓
Localization / TF
      ↓
Nav2
      ↓
/cmd_vel
      ↓
Isaac Sim CmdVel Graph
```

순서로 진행한다.

---

# 12. Isaac Sim MCP 활용

MCP는 다음 작업에 적합하다.

```text
- 현재 Stage / Prim 구조 조회
- Delivery Robot / Joint 조회
- Action Graph 조회 및 수정
- CmdVel Graph 검증
- Sensor Prim / Property 조회
- LiDAR / Camera Graph 일시 비활성화
- Python Script 실행
- Simulation Play / Pause / Step
- Prim / Joint 상태 관찰
- Isaac Sim Log 확인
```

반면 아래는 CLI와 병행하는 것이 좋다.

```text
- ros2 topic hz
- ros2 topic echo
- FAST-LIO source code 분석
- colcon build
- FAST-LIO launch
- CPU/GPU process 확인
```

권장 구조:

```text
Claude Code / VS Code
     │
     ├─ Isaac Sim MCP
     │    └─ Stage / Graph / Sensor 수정·검증
     │
     └─ Terminal
          └─ ROS2 / FAST-LIO 실행·검증
```

---

# 13. MCP 작업용 Prompt

```markdown
현재 Isaac Sim 5.0.0 + ROS2 Humble 환경에서 Custom Delivery Robot을 구성하고 있다.

Isaac Sim MCP Server가 연결되어 있으므로, 추측하지 말고 현재 Stage와 Action Graph를 실제로 조회한 뒤 작업해라.

## 목표

1. Delivery Robot의 CmdVel Graph 검증
2. FAST-LIO2용 LiDAR/IMU 설정 검증
3. `/livox/lidar` PointCloud2에 intensity 및 per-point timestamp를 추가할 수 있는지 현재 Isaac Sim 버전과 실제 Node/Property 기준으로 확인
4. FAST-LIO 실행 시 simulation이 느려지는 원인을 Isaac Sim 측에서 조사
5. 기존 정상 동작 설정을 깨뜨리지 않고 최소 수정만 수행

## Robot

Robot Prim:
`/World/Delivery_Robot`

Articulation Root:
`/World/Delivery_Robot`

Wheel Joints:
- `front_left_wheel_joint`
- `front_right_wheel_joint`
- `rear_left_wheel_joint`
- `rear_right_wheel_joint`

Wheel parameters:
- wheelRadius = `0.214969`
- wheelDistance = `0.6232`

## CmdVel Graph

예상 Graph:
`/World/Delivery_Robot/Graphs/CmdVel`

입력:
- Topic: `/cmd_vel`
- Type: `geometry_msgs/msg/Twist`
- 사용: `linear.x`, `angular.z`

구동 배열:
`[Left, Right, Left, Right]`

Joint mapping:
- Input0 → front_left_wheel_joint
- Input1 → front_right_wheel_joint
- Input2 → rear_left_wheel_joint
- Input3 → rear_right_wheel_joint

조건:
- Input0 = Input2
- Input1 = Input3

Differential Controller:
- wheelRadius = 0.214969
- wheelDistance = 0.6232
- maxLinearSpeed = 1.0
- maxAngularSpeed = 2.0

기존 수동 `Velocity_Controller`는 비활성화되어 있어야 한다.

먼저 현재 Graph를 조회하고 위 구조와 일치하는지 보고해라.
수정이 필요하면 수정 전에 어떤 부분이 다른지 먼저 설명해라.

## LiDAR

Sensor:
`/World/Delivery_Robot/base_footprint/livox_mount/livox_link/Example_Rotary`

ROS2 Topic:
`/livox/lidar`

Frame:
`livox_frame`

현재 PointCloud2 fields:
- x
- y
- z

현재:
- height = 1
- width ≈ 17645
- point_step = 12

FAST-LIO warning:
`Failed to find match for field 'intensity'.`

FAST-LIO config는 Isaac Sim PointCloud2 입력을 받기 위해 `lidar_type = 5`로 수정되어 있고 mapping이 동작한다.
이 설정을 임의로 되돌리지 마라.

## IMU

Topic:
`/livox/imu`

LiDAR와 IMU timestamp mismatch 문제는 해결된 상태이다.
기존 timestamp 설정을 바꾸기 전에 현재 값을 먼저 조회해라.

## Task 1 — Inspection Only

MCP로 다음을 조회:
1. `/World/Delivery_Robot`
2. Articulation Root
3. 4개 wheel joint
4. `/World/Delivery_Robot/Graphs/CmdVel`
5. CmdVel node 목록
6. Graph connection
7. Articulation Controller targetPrim
8. jointNames 순서
9. Differential Controller parameters
10. 기존 Velocity_Controller 활성화 여부

아직 수정하지 말고 먼저 결과를 보고해라.

## Task 2 — Sensor Inspection

다음을 실제 Stage에서 찾아라:
- LivoxLidar Graph
- LivoxIMU Graph
- ZED2i_Left Graph
- ZED2i_Right Graph
- ROS Clock Graph

LiDAR Publisher에서 확인:
- topicName
- frameId
- useSystemTime
- publishFullScan
- point cloud type
- metadata 관련 input/property
- selectedMetadata input
- intensity 설정 가능 여부
- timestamp 설정 가능 여부

현재 Isaac Sim 5.0.0에 존재하지 않는 노드/Property를 추측해서 만들지 마라.

`ROS2 RTX Lidar Point Cloud Config` 또는 동등 기능이 실제 Node registry/API에 존재하는지 먼저 확인해라.

## Task 3 — RTX LiDAR Metadata

목표:
- x
- y
- z
- intensity
- per-point timestamp

순서:
1. RTX LiDAR Prim auxiliary output / metadata 설정 확인
2. ROS2 RTX Lidar Helper 지원 input 확인
3. intensity 추가 가능 여부 확인
4. timestamp 추가 가능 여부 확인
5. 필요한 변경 목록 보고
6. 안전한 경우에만 최소 수정
7. `/livox/lidar`, `livox_frame`, simulation time 설정 유지

지원되지 않으면 억지로 구현하지 말고 필요한 custom adapter/API를 보고해라.

## Task 4 — Performance Diagnosis

FAST-LIO 실행 중 로봇이 느리게 보인다.

확인:
- simulation state
- physics step
- rendering / sensor Graph
- RTX LiDAR
- ZED Left/Right
- 중복 Graph
- Isaac Sim log performance warning

ZED2i_Left / ZED2i_Right를 삭제하지 말고 일시 Deactivate해서
LiDAR + IMU + CmdVel만 실행하는 비교 테스트 계획을 만들어라.

## Task 5 — ROS2 CLI Validation

터미널을 사용할 수 있으면 FAST-LIO 실행 전/후:

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /cmd_vel --once
ros2 topic echo /livox/lidar --once
```

metadata 변경 전/후 `fields:`를 비교해라.

## 안전 조건

- Stage를 새로 만들지 마라.
- Delivery Robot을 삭제/재import하지 마라.
- FAST-LIO `lidar_type = 5`를 되돌리지 마라.
- LiDAR/IMU topic과 frame 이름을 임의로 바꾸지 마라.
- CmdVel Graph를 대규모 재작성하지 마라.
- ZED Graph는 삭제하지 말고 테스트 중 일시 비활성화만 해라.
- 수정 전에 현재 값을 반드시 조회해라.
- 기능 지원 여부가 불확실하면 Node registry/API를 먼저 확인해라.
- 변경 전/후 값을 보고해라.
- USD 저장 전 변경 목록을 최종 보고해라.

## 최종 보고 형식

### 1. Current State
### 2. Confirmed Working
### 3. Problems Found
### 4. Changes Applied
### 5. ROS2 Validation
### 6. Remaining Blockers
### 7. Recommended Next Step
```

---

# 14. 권장 MCP 실행 순서

### Phase A — Inspection only

```text
현재 Stage와 CmdVel/Livox Graph를 조회해서 구성만 보고해.
아직 어떤 Prim, Property, Graph도 수정하지 마.
```

### Phase B — Performance test

```text
ZED2i_Left와 ZED2i_Right를 삭제하지 말고 일시 Deactivate해서
LiDAR + IMU + CmdVel만 동작시키는 최소 sensor 상태를 만들어.
변경 전/후 simulation 상태를 비교해.
```

### Phase C — LiDAR metadata

```text
현재 Isaac Sim 버전에서 RTX LiDAR PointCloud2 metadata로
intensity와 timestamp를 넣는 기능이 실제로 지원되는지 먼저 확인해.
지원되는 Property/Node가 확인된 경우에만 최소 변경을 적용해.
```

### Phase D — Validation

```text
수정 후 /livox/lidar fields, LiDAR Hz, IMU Hz를 CLI로 확인하고
FAST-LIO를 다시 실행해 mapping과 robot motion을 검증해.
```
