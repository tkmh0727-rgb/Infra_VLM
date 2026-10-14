# Nav2 실행 순서 (2026-08-27, use_sim_time 반영)

전제조건: Isaac Sim Play 상태, 로봇이 `map_isaacsim_test` 맵을 만들었을 때와
정확히 같은 위치/자세에서 시작 (tf_relay_isaacsim.py의 map→camera_init이
identity로 고정되어 있어 별도 보정이 없음).

```bash
# ① 소싱
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash

# ② Isaac Sim Play → teleop_twist_keyboard의 /cmd_vel이 Isaac Sim으로 바로 들어감

# ③ LiDAR 브릿지
ros2 run isaac_ouster_lio_bridge bridge_node

# ④ FastLIO2 SLAM (use_sim_time 추가)
ros2 launch fast_lio mapping.launch.py config_file:=isaac_ouster.yaml use_sim_time:=true

# ⑤ 맵 서버 (use_sim_time 추가)
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:=/home/tupa/ros2_ws/src/fast_lio_tools/2Dmap_data/map_isaacsim_test.yaml \
  -p use_sim_time:=true
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate

# ⑥ TF 브릿지 (map → camera_init → odom → base_link)
cd ~/ros2_ws/src/fast_lio_tools && python3 tf_relay_isaacsim.py

# ⑦ Nav2 (params 파일 자체에 use_sim_time: true 반영됨, launch 인자도 함께 지정)
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=/home/tupa/ros2_ws/src/fast_lio_tools/nav2_cmd_vel_remap_isaacsim.yaml
```

## 이번에 반영한 수정사항
- `nav2_cmd_vel_remap_isaacsim.yaml`: `use_sim_time: false` → `true` (9곳: controller_server,
  local/global_costmap, planner_server, bt_navigator, behavior_server, smoother_server,
  velocity_smoother)
- ④ FAST-LIO2 launch에 `use_sim_time:=true` 추가
- ⑤ map_server에 `-p use_sim_time:=true` 추가
- ⑦ nav2 launch에도 `use_sim_time:=true` 명시

## 확인된 사항 (문제없음)
- `isaac_ouster_lio_bridge` 기본 파라미터(input=/os_cloud_node/points, output=/os_cloud_node/points_converted) 그대로 사용 가능
- `isaac_ouster.yaml`: `lidar_type: 6`, `lid_topic: /os_cloud_node/points_converted` 확인됨
- Isaac Sim Stage: LiDAR 마운트 10cm 상승, self-hit 필터, fullScan=True 모두 살아있음 (세션 재시작 안 됨)
- cmd_vel 체인: velocity_smoother가 최종적으로 `/cmd_vel`을 publish하므로 CAN 관련 노드(hybrid_safety_node, cmd_vel_to_can_node) 없이도 Isaac Sim 로봇이 바로 구동됨

## 남은 전제조건 (사용자 책임)
- 로봇 시작 위치/자세가 맵 생성 시점과 정확히 일치해야 `map → camera_init` identity 가정이 유효함
