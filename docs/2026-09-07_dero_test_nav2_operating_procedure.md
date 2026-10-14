# Dero Test Nav2 — 현재 운용 방식 (2026-09-07)

> Notion 연결이 끊겨서 임시로 마크다운에 정리. Notion 재연결되면 옮길 것.

## 1. 작업 파일

`/home/tupa/Desktop/dero_test_nav2.usd`

- 원래 SLAM 테스트용 파일(벽/기둥/원뿔 코스)이었는데, `dero_in_vlm_scenario.usd`의 VLM
  시나리오 콘텐츠(교차로/신호등/보행자/나무 등)를 합쳐 넣은 상태. 기존 테스트 코스는 삭제됨.
- 로봇: 바디+바퀴 재질(`/World/Delivery_Robot/Looks/DefaultMaterial`)을 검정색으로 변경,
  Z축 180° 회전(전후방 반전) 적용됨.
- `dero_in_vlm_scenario.usd` 및 그 파생 파일(`Dero_in_vlm_scenario_slam.usd`)은 라이다
  RTX 렌더 파이프라인이 근본적으로 죽어있는 상태(`/Render/PostProcess/SDGPipeline`의
  `PostProcessDispatcher`가 등록은 되는데 절대 실행 안 됨 — Hydra 렌더러 레벨 문제로
  추정, USD/OmniGraph 스크립팅으로 해결 불가 확인됨)라 더 이상 안 씀.
- 백업 파일들: `outputs/stages/dero_in_vlm_scenario_pre_zed_camera_backup.usd`,
  `outputs/stages/dero_in_vlm_scenario_pre_robot_move_backup.usd`,
  `outputs/stages/dero_test_nav2_pre_vlm_merge_backup.usd`

## 2. Isaac Sim 열 때마다 (재시작/재오픈 후 필수)

Script Editor 또는 MCP execute_script에서:
```python
import sys
sys.path.insert(0, "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts")
import reset_script_nodes
```
→ `reset_script_nodes.py`의 `run_full()`이 import 시 자동 실행되어 아래를 한 번에 복구:
- ScriptNode 3개(`CmdVel/real_motor_model`, `TrafficLightPhaseGraph/PhaseController`,
  `PedestrianCrossingGraph/ScriptNode`)의 `usePath`/`scriptPath`
- ROS2Context 7곳의 `domain_id=42`
- Ouster LiDAR 마운트 높이(`0.58996`) / TF translation(`0.62618`) / `fullScan=True`
- `/Render` 밑에 쌓인 orphan RenderProduct 정리 (현재 그래프가 실제 쓰는 것만 남김)

반드시 Isaac Sim이 켜져 있고 Stage가 열린 상태에서, Isaac Sim 내부 Python(Script
Editor나 MCP execute_script)으로 실행 — 일반 터미널의 `python3`로는 `omni.*` 모듈이
없어서 에러난다.

## 3. Play 원칙

- 한 번 Play하면 그 상태로 계속 작업할 것 — **Stop 하면 2번을 다시 실행**해야 함
  (Fabric 상태가 초기화되어 라이다/조작이 다시 죽음).
- Play 중엔 로봇 센서 그래프(라이다/IMU/오도메트리/JointStates/TF/CmdVel)와
  신호등/보행자 ActionGraph가 전부 동시에 자동으로 돎 — 서로 독립적인 그래프라
  한쪽이 다른 쪽을 막지 않음.

## 4. ROS2 터미널 공통 설정

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=42
```
(네트워크상의 무관한 프로젝트(TurtleBot3 등)와 도메인 크로스토크 방지 — 반드시 필요)

## 5. 라이다/센서 확인

```bash
ros2 topic list
ros2 topic hz /os_cloud_node/points
```
현재 `dero_test_nav2.usd`에서 확인된 결과: `/clock`, `/cmd_vel`, `/joint_states`,
`/odom_gt`, `/os_cloud_node/imu`, `/os_cloud_node/points`, `/tf` 전부 정상.

## 6. 수동 주행 테스트

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
안 먹으면 `real_motor_model` ScriptNode가 또 초기화된 것 — 2번 재실행.

## 7. Nav2 실행 (5터미널)

```bash
# T1 — LiDAR 브릿지
ros2 run isaac_ouster_lio_bridge bridge_node

# T2 — FAST-LIO2
ros2 launch fast_lio mapping.launch.py config_file:=isaac_ouster.yaml use_sim_time:=true

# T3 — 맵 서버 (yaml 경로는 실제 맵 파일로 교체)
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:=<맵.yaml 경로> \
  -p use_sim_time:=true
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
# ros2 lifecycle get /map_server 로 active [3] 확인

# T4 — TF 브릿지 (반드시 /usr/bin/python3로 실행 — conda python은 rclpy import 에러)
cd ~/ros2_ws/src/fast_lio_tools
/usr/bin/python3 tf_relay_isaacsim.py

# T5 — Nav2
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=/home/tupa/ros2_ws/src/fast_lio_tools/nav2_cmd_vel_remap_isaacsim.yaml
```

**검증**
```bash
ros2 topic hz /odom
ros2 topic echo /tf --once
ros2 run tf2_ros tf2_echo map base_link
```

## 8. 미해결 / 확인 필요

- `map↔base_link` TF 연결이 예전 세션에서 끊겼던 이력 있음(`Tf has two or more
  unconnected trees`) — Nav2 돌릴 때 재확인 필요.
- 새로 만든 맵의 yaml 파일 경로를 아직 파악 못 함 — T3에 채워야 함.
- `tf_relay_isaacsim.py`(`~/ros2_ws/src/fast_lio_tools/`)를 사용자가 직접 수정했는데
  git 관리도 안 되고 백업도 없어서 원본 복구 불가 — 실행 전에 내용 확인 필요.
- Notion MCP 연결 끊김 — 재연결 후 이 문서를 Notion "Delivery Robot ROS 2 연동"
  페이지 상단에 옮길 것.
