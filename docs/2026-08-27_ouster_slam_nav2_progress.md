# Isaac Sim Delivery Robot — Ouster SLAM / Nav2 진행상황 (2026-08-27)

## 0. 현재 상태 요약

Ouster OS1(32ch/10Hz/512res) 센서로 전환하고 LiDAR/IMU/GT-odometry 파이프라인을 FAST-LIO2 기준으로
안정화했다. 정지 상태 GT odometry 가짜 yaw drift 버그(`ComputeOdometry.chassisPrim`)와 회전 중 SLAM
발산 문제(point-timestamp 부재로 인한 motion distortion)를 근본 원인까지 확인 후 수정했다. LiDAR가
로봇 자기 몸체(chassis 상단/뒷바퀴)를 스캔하는 self-hit 문제도 해결했다. Nav2까지 연결을 시도하는
과정에서 네트워크상의 다른 무관한 ROS2 프로젝트와 `ROS_DOMAIN_ID`가 겹쳐 발생한 TF 크로스토크를
발견/해결했으며, `map↔base_link` TF 연결 문제가 남은 채로 세션을 종료했다.

```text
Ouster OS1 (32ch/10Hz/512res)
  → isaac_ouster_lio_bridge (ring/t 복원 + self-hit 필터)
    → /os_cloud_node/points_converted
      → FAST-LIO2 (lidar_type=6, ISAAC_OUSTER)
        → /odom, /cloud_registered, /Laser_map
          → tf_relay_isaacsim.py (map→camera_init→odom→base_link)
            → Nav2 (미완료: map↔base_link 연결 확인 필요)

GT: /odom_gt (Isaac 자체 물리 기반, 비교/검증 전용, TF 없음)
ROS_DOMAIN_ID: 42 (네트워크 크로스토크 방지)
```

---

## 1. 센서 전환: Ouster OS1

- HESAI XT32 → **Ouster OS1(32ch, 10Hz, 512res)** 로 교체.
- Isaac Sim 5.0에서 생성 시 `config="OS1"`, `variant="OS1_REV6_32ch10hz512res"`를 정확히 지정해야 함.
  `config`에 전체 variant 문자열을 그대로 넣으면 deprecated shim 경로를 타서 잘못된(128ch) 프로파일이
  생성된다.
- Isaac Sim의 RTX Lidar ROS2 브릿지는 `fullScan` 여부와 무관하게 항상 XYZ-only PointCloud2만
  publish한다. ring/timestamp 메타데이터 버퍼는 이 빌드에서 항상 비어있음(플랫폼 한계, 설정 문제 아님).

## 2. 커스텀 브릿지: `isaac_ouster_lio_bridge`

신규 ROS2 ament_python 패키지. LIO-SAM(`OusterPointXYZIRT`)과 FAST-LIO2(`ISAAC_OUSTER`) 둘 다
point별 ring/시간 정보가 필요해서 제작했으며, **두 SLAM 스택 모두 이 브릿지를 그대로 재사용**한다
(FAST_LIO_ROS2의 `isaac_ouster_ros::Point{x,y,z,intensity,t}` 필드 구성이 브릿지 출력과 완전히 일치).

```python
OUT_DTYPE fields: x,y,z,intensity(f4) t(u4) reflectivity(u2) ring(u1) noise(u2) range(u4)
```

**ring 복원**: Stage의 `omni:sensor:Core:emitterState:s001:elevationDeg`(32개 실측 emitter elevation
각도)를 읽어 최근접 매칭. residual mean ≈0.008°, max <0.03°.

**시간(t) 복원**: raw azimuth(보정 전)를 index 순서로 unwrap해 스캔 내 phase를 구하고,
`omni:sensor:Core:emitterState:s001:fireTimeNs`(실측 per-channel 발사 시각)로 미세 보정. 최종 `t`(ns,
scan-relative)에 `0 <= t < 100,000,000` strict clamp 적용.

전제조건: **`fullScan=True`(360° 단일 메시지)** 필요. `fullScan=False`로 두면 브릿지의 phase 기반 시간
재구성이 어긋나 clamp 비율이 6~9%까지 상승한다. USD 값만 바꾸고 Stop/Play로 재초기화하지 않으면 실제
반영이 안 되는 경우가 있으니 주의.

## 3. LIO-SAM 정지 발산 진단 — 근본 원인 2건

정지 상태에서도 LIO-SAM이 GT 대비 최대 3.56m/25.4°(20초) 발산하는 문제를 측정 기반으로 진단했다.

| 원인 | 증거 | 수정 |
|---|---|---|
| **헤더 타임스탬프 시맨틱스 오류** | `/clock` 상관관계: `clock_recv - header.stamp` = 평균 11~17ms (≪ 스캔 주기 100ms). SCAN_START라면 accumulation 때문에 publish까지 ~100ms 걸려야 하는데 실측은 훨씬 빠름 → 실제로는 SCAN_END. LIO-SAM/FAST-LIO2 둘 다 header.stamp를 SCAN_START로 가정 → 전체 스캔 구간이 한 주기씩 밀려있었음 | 브릿지 `header_stamp_mode=shift_to_scan_start`: 출력 stamp = raw stamp − 측정된 스캔 주기 T |
| **No-return 포인트가 (0,0,0)으로 publish됨** | Isaac Sim RTX Lidar가 반사 없는 포인트를 NaN이 아닌 정확한 원점 좌표로 출력(스캔당 ~4.9%). `isfinite()` 필터 통과, azimuth=0 불연속 반복 주입으로 `np.unwrap()` 스캔 위상 계산 오염(t-clamp 16~22%까지 상승) | 브릿지에 `(x==0)&(y==0)&(z==0)` origin 필터 추가 |

수정 후 재검증(20초 정지): **position drift 3.56m → 0.34~0.37m, yaw drift 25.4° → 0.30°**, "Large
velocity reset" 0회. 남은 잔차는 방 자체의 feature 희소성(넓은 평면 벽 위주, 32개 ring 중 실사용
12~22개)에 의한 것으로 판단하고 feature/voxel 튜닝은 하지 않았다.

## 4. GT Odometry 자체 버그 — `ComputeOdometry.chassisPrim`

정지 상태(`base_footprint` 물리 `angular_velocity=[0,0,0]` 확인됨)인데도 `/odom`의 yaw가 초당 ~5°씩
가짜로 드리프트하는 현상 발견.

**원인**: `ComputeOdometry`(Isaac 내장 `IsaacComputeOdometry`)의 `chassisPrim`이 실제 rigid body가
아니라 `/World/Delivery_Robot`(Articulation Root, `has_rigid_body: false`인 순수 Xform)을 참조 중이었음.

**수정**: `chassisPrim` → `/World/Delivery_Robot/base_footprint`(실제 rigid body)로 변경. 수정 후 정지
상태에서 orientation 완전히 고정됨(재현 확인).

## 5. LIO-SAM → FAST-LIO2 롤백

당초 FAST-LIO2로 시작했던 프로젝트라 최종적으로 FAST-LIO2로 되돌렸다. Odometry 그래프의
`world→odom→base_footprint` TF(LIO-SAM 통합 시 비활성화했던 것)를 재연결. GT odometry 토픽은
`/odom_gt`로 유지(FAST-LIO2가 자체적으로 `/odom`을 publish하므로 충돌 방지, FAST-LIO2 launch 파일은
건드리지 않음).

## 6. FAST-LIO2 + `ISAAC_OUSTER`(lidar_type=6)

```yaml
# FAST_LIO_ROS2/config/isaac_ouster.yaml
common:
  lid_topic: "/os_cloud_node/points_converted"   # bridge output
preprocess:
  lidar_type: 6      # ISAAC_OUSTER
  timestamp_unit: 3  # NS
```

`preprocess.h`에 이미 전용 `ISAAC_OUSTER = 6` lidar_type과 핸들러가 정의되어 있었음 — 브릿지를 그대로
재사용해서 연결, 새 코드 불필요.

## 7. 회전 중 SLAM 발산 — 진단 및 결과

`/cmd_vel` 기록 + GT/EST 궤적 비교(rosbag)로 분석. 문제는 "각속도가 빠름"이 아니라 **끊김 없이 오래
이어지는 회전**이었다.

- `real_motor_model` 스크립트(`isaac_sim/scripts/delivery_robot_diff_can_motor_model.py`)의
  `MAX_ANGULAR`를 1.0 → **0.2 rad/s**로 제한(실측 물리 각속도는 이보다도 낮은 ~0.04 rad/s).
- `lidar_type=5`(시간 정보 없음) 상태: 한 번의 연속 회전(~93° 누적, ~54초)만으로 position 추정이 완전히
  lock-up. 최대 오차 **6.76m**.
- `lidar_type=6`(point-timestamp 있음) 적용 후: 동일 종류 회전에서 **최대 오차 1.88m로 개선**, position
  lock-up 없이 계속 추적. 남은 오차 대부분은 정지 상태에서 발생한 한 번의 스캔매칭 국소해 점프
  (feature 희소 지점) — 회전 자체로 인한 발산은 사실상 해결.

## 8. 주행 패턴 가이드

현재 맵은 평평하고 긴 구조물이 간격을 두고 배치, feature가 될 만한 건 원뿔(cone) 몇 개뿐. **긴 벽에
바짝 붙어 평행하게 도는 경로는 피할 것** — 벽까지의 수직 거리만 구속되고 벽을 따라가는 방향은 거의
구속이 안 되는 전형적인 LiDAR SLAM degeneracy. 여러 벽/원뿔이 동시에 시야에 들어오는 중앙~내부 경로
위주 주행, 벽 구간은 각도를 끼고 통과하거나 원뿔이 보이는 코너를 경유하는 패턴을 권장. 실제 적용 후
SLAM이 안정적으로 동작하는 것을 확인했다.

## 9. LiDAR Self-hit(로봇 자기 몸체 인식) 해결

- **원인**: LiDAR가 chassis 윗면과 거의 같은 높이(z=0.490m)에 있어서, 완만하게 아래를 향하는 빔이 자기
  몸체(±0.617m×±0.450m)를 스캔. FAST-LIO2의 `blind=0.5m` 거리 필터는 각도에 따라 통과됨(벽 가장자리
  까지 거리가 이미 0.5m를 넘음).
- **수정 1**: LiDAR 마운트 10cm 상승(base_footprint 기준 z=0.490→0.590m). IMU도 같은 마운트라 상대
  extrinsic 불변. 마운트-chassis 사이에 물리/충돌 없는 순수 시각적 지지대 큐브(`ouster_mount_post`,
  0.087×0.087m) 추가.
- **수정 2 (근본 해결)**: 브릿지에 **로봇 footprint 기반 self-filter** 추가 — 거리(range)가 아니라
  형태(shape) 기준. 최종 파라미터: `x_front=0.62, x_back=0.62, y_half=0.46, z_min=-0.30`(센서 로컬
  프레임, chassis 상단부터 뒷바퀴까지 커버). 검증: 필터 적용 후 1m 이내 잔여 포인트 **0개**.

## 10. Nav2 연동 시도

### 10.1 구성

```text
fast_lio_tools/
├─ 2Dmap_data/map_isaacsim_test.yaml (+.png)   # 사전 제작 2D 맵
├─ tf_relay_isaacsim.py                         # map→camera_init→odom→base_link TF 합성
└─ nav2_cmd_vel_remap_isaacsim.yaml             # Nav2 파라미터
```

`tf_relay_isaacsim.py`는 `map→camera_init`을 **항상 identity(고정)**로 broadcast — 실시간 맵 정합
(AMCL) 없이 로봇이 맵 제작 당시와 동일한 스폰 pose에서 시작한다는 가정에 전적으로 의존한다.
`navigation_launch.py`에는 AMCL 미포함(코드 확인) — 이 구성에서는 의도된 설계.

### 10.2 `use_sim_time` 누락 수정

- FAST-LIO2 launch에 `use_sim_time:=true` 추가
- `nav2_cmd_vel_remap_isaacsim.yaml`의 `use_sim_time: false` 9곳(controller_server, local/global_costmap,
  planner_server, bt_navigator, behavior_server, smoother_server, velocity_smoother) → `true`
- `map_server`에 `-p use_sim_time:=true` 추가

### 10.3 `map_server` lifecycle 미완료

`ros2 lifecycle get /map_server` → `unconfigured`로 확인. `configure`/`activate` 명령 실행 후
`active [3]` 확인.

### 10.4 네트워크 공유 `ROS_DOMAIN_ID`로 인한 크로스토크 (중요)

Nav2 구동 중 전 노드에서 `TF_SELF_TRANSFORM: ... frame_id and child_frame_id "base_link" because they
are the same` 반복 발생. `ros2 node list`에서 이 로컬 머신에 없는 프로세스(`/parking_fleet_gui`,
`/parking_trajectory_visualization`)와 `/tf`의 `_turtlebot3_burger_ROS_OdomTF_*` 퍼블리셔 확인 —
**네트워크상의 다른 컴퓨터에서 실행 중인 무관한 프로젝트(TurtleBot3, 주차 로봇 시뮬레이션)가 기본
`ROS_DOMAIN_ID=0`을 공유**하고 있었음(`hostname -I` = `143.248.221.147`, 기관 네트워크 대역).
TurtleBot3 기본 프레임명이 `base_link`라 TF_SELF_TRANSFORM 유력 원인. `/map`도
`parking_trajectory_visualization`이 동일 토픽명으로 같이 publish 중이었음(RViz 맵 미표시 원인
가능성).

**해결**: Isaac Sim의 7개 `ROS2Context` 노드(Odometry/JointStates/CmdVel/OusterLidar/OusterIMU/
OusterTF/ROS_Clock) 전부 `inputs:domain_id=42` 설정 → Stop/Play로 재초기화(속성 Set만으로는 라이브
반영 안 됨) → 브릿지/FAST-LIO2/map_server/tf_relay/Nav2 5개 프로세스 전부 `ROS_DOMAIN_ID=42`로 재시작.

**결과**: TF_SELF_TRANSFORM 에러 완전히 사라짐. 다만 `map↔base_link` TF 연결 실패
(`Tf has two or more unconnected trees`)가 새로 확인됨 — `tf_relay_isaacsim.py`의 `/odom` 구독 QoS
(RELIABLE)는 FAST-LIO2 publisher QoS(RELIABLE)와 일치함을 확인했으나, 실제 TF broadcast 여부까지는
검증 전에 세션 종료.

---

## 11. 재개용 실행 명령어

다음 세션에서 이어서 진행할 때 터미널에 입력할 순서. 각 터미널마다 먼저 소싱하고
`ROS_DOMAIN_ID`를 지정해야 한다(안 하면 네트워크의 다른 프로젝트와 다시 섞인다, §10.4 참고).

```bash
# 모든 터미널 공통
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=42
```

**0) Isaac Sim**
Play 버튼으로 재생. 로봇을 `map_isaacsim_test` 맵을 만들었을 때와 정확히 같은 위치/자세에 배치.
USD가 미저장 상태이므로, 이전 세션에서 Isaac Sim을 껐다면 아래 값들을 다시 적용해야 한다
(Isaac Sim MCP `execute_script`로):

```python
import omni.usd
stage = omni.usd.get_context().get_stage()

# 1) LiDAR 마운트 10cm 상승
mount = stage.GetPrimAtPath("/World/Delivery_Robot/base_footprint/ouster_mount")
mount.GetAttribute("xformOp:translate").Set((0, 0, 0.58996))

# 2) TF 발행값도 동일하게 갱신
tf_node = stage.GetPrimAtPath("/World/Delivery_Robot/Graphs/OusterTF/PublishTF")
tf_node.GetAttribute("inputs:translation").Set((0, 0, 0.62618))

# 3) fullScan=True 확인/설정
stage.GetPrimAtPath("/World/Delivery_Robot/Graphs/OusterLidar/PointCloudPublish") \
    .GetAttribute("inputs:fullScan").Set(True)

# 4) ROS2Context 7곳 domain_id=42
for p in [
    "/World/Delivery_Robot/Graphs/Odometry/Context",
    "/World/Delivery_Robot/Graphs/JointStates/Context",
    "/World/Delivery_Robot/Graphs/CmdVel/ros2_context",
    "/World/Delivery_Robot/Graphs/OusterLidar/Context",
    "/World/Delivery_Robot/Graphs/OusterIMU/ros2_context",
    "/World/Delivery_Robot/Graphs/OusterTF/Context",
    "/Graphs/ROS_Clock/Context",
]:
    stage.GetPrimAtPath(p).GetAttribute("inputs:domain_id").Set(42)
```
값 적용 후 **Stop/Play로 한 번 재초기화**해야 실제로 반영된다 (단순 속성 Set만으로는 라이브 센서/
Context에 반영 안 되는 경우가 많음, 이 세션에서 반복 확인된 패턴).

`ouster_mount_post`(시각적 지지대 큐브)가 사라졌다면 재생성:
```python
from pxr import UsdGeom, Gf, Sdf
cube = UsdGeom.Cube.Define(stage, Sdf.Path("/World/Delivery_Robot/base_footprint/ouster_mount_post"))
cube.CreateSizeAttr(1.0)
xform = UsdGeom.Xformable(cube.GetPrim())
xform.ClearXformOpOrder()
xform.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.53996))
xform.AddScaleOp().Set(Gf.Vec3f(0.087, 0.087, 0.10))
```

**터미널 1 — LiDAR 브릿지**
```bash
ros2 run isaac_ouster_lio_bridge bridge_node
```

**터미널 2 — FAST-LIO2** (브릿지 뜨고 몇 초 후)
```bash
ros2 launch fast_lio mapping.launch.py config_file:=isaac_ouster.yaml use_sim_time:=true
```

**터미널 3 — 맵 서버**
```bash
ros2 run nav2_map_server map_server \
  --ros-args -p yaml_filename:=/home/tupa/ros2_ws/src/fast_lio_tools/2Dmap_data/map_isaacsim_test.yaml \
  -p use_sim_time:=true
```
같은 터미널에서 이어서 (map_server 로그에 `Creating`이 뜬 뒤):
```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```
`ros2 lifecycle get /map_server`로 `active [3]` 확인.

**터미널 4 — TF 브릿지**
```bash
cd ~/ros2_ws/src/fast_lio_tools
/usr/bin/python3 tf_relay_isaacsim.py
```
`/usr/bin/python3`를 명시해야 함 — conda 환경의 python3(3.11)로 실행하면 `rclpy._rclpy_pybind11`
ImportError 발생(ROS2 Humble의 rclpy는 시스템 Python 3.10용으로 빌드됨).

**터미널 5 — Nav2**
```bash
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=/home/tupa/ros2_ws/src/fast_lio_tools/nav2_cmd_vel_remap_isaacsim.yaml
```

**검증 명령어 모음**
```bash
# 브릿지/FAST-LIO2 정상 여부
ros2 topic hz /os_cloud_node/points_converted
ros2 topic hz /odom

# 도메인 격리 확인 (무관한 프로젝트 안 보여야 함)
ros2 node list | grep -iE "turtlebot|parking"   # 결과 없어야 정상

# TF 체인 확인 (다음 세션에서 우선 확인할 것, §12 참고)
ros2 topic echo /tf --once
ros2 run tf2_ros tf2_echo map base_link
```

---

## 12. 세션 종료 시 상태

- ROS2 프로세스 전부 종료(bridge, FAST-LIO2, map_server, tf_relay, Nav2, 잔여 RViz 인스턴스 포함)
- Isaac Sim 시뮬레이션 Stop, 앱은 유지
- **USD 미저장**: 마운트 10cm 상승, TF 갱신, `ouster_mount_post` 큐브, `domain_id=42` 설정 전부
  메모리에만 존재 (Isaac Sim 재시작 시 소실 위험)
- 브릿지 코드(`isaac_ouster_lio_bridge`)의 self-filter/header-stamp 수정은 `colcon build` 완료, 디스크에
  저장됨

## 13. 다음 세션 시작 시 확인 사항

- [ ] `tf_relay_isaacsim.py`가 `/odom` 콜백에서 실제로 TF를 broadcast하는지 직접 검증
      (`ros2 topic echo /tf`로 `camera_init→odom` 확인)
- [ ] `map↔base_link` 연결 확인 후 Nav2 목표 지점 주행 테스트
- [ ] 로봇 스폰 위치가 맵 제작 시점과 일치하는지 재확인
- [ ] `ROS_DOMAIN_ID=42`를 매번 수동 export하지 않도록 쉘 프로파일/launch 스크립트에 고정할지 결정
- [ ] USD 최종 저장 시점 결정 (마운트/TF/self-filter 관련 값들)
- [ ] 정지 상태 스캔매칭 국소해 점프 문제(feature 희소 지점) 발생 빈도/조건 추가 관찰
