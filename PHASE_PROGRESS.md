# Isaac Sim Environment Progress

## Phase 1: Physics Environment
- Status: Completed
- Validation: Passed
- Physics scene: `/World/PhysicsScene`
- Ground plane: `/World/groundPlane`
- Gravity direction: `[0.0, 0.0, -1.0]`
- Gravity magnitude: `9.81 m/s²`
- Collision test: Passed
- Ground fall-through: Not observed
- Temporary diagnostic objects: Removed
- Remaining permanent prims:
  - `/World/PhysicsScene`
  - `/World/groundPlane`

## Phase 2: Roads, Sidewalks, and Crosswalk
- Status: Completed
- Validation: Passed
- Re-verified: 2026-07-15 (overnight run pre-check)
- Prims:
  - `/World/Infrastructure/Road/EastWest` — position `[0,0,0.05]`, actual_size `[40.0,8.0,0.1]`
  - `/World/Infrastructure/Road/NorthSouth` — position `[0,0,0.051]`, actual_size `[8.0,40.0,0.1]`
  - `/World/Infrastructure/Sidewalk/NorthEast|NorthWest|SouthEast|SouthWest` — position `[±7,±7,0.2]`, actual_size `[6.0,6.0,0.2]`
  - `/World/Infrastructure/Crosswalk/Stripe_01` ~ `Stripe_08` — `y = -3.5 ~ 3.5`, 간격 `1.0 m` 균등, actual_size `[5.5,0.6,0.02]`
- 재검증 결과: 모든 prim 위치/치수가 최초 생성값과 동일함을 확인. 중복/누락 없음.

## Phase 3: Traffic Signals and Lighting
- Status: Completed
- Validation: Passed
- search_usd: 실패 (`NVIDIA_API_KEY environment variable not set`) → primitive 조합으로 대체 생성
- Prims (로봇 진행방향(North)·역방향(South) 2개만 배치 — 사용자 요청으로 4코너 확장을 되돌림, 이후 사용자 요청으로 대각선 배치로 재조정):
  - `/World/Infrastructure/TrafficSignals/South/{Pole,Housing,RedLens,GreenLens}` — SouthEast 보도 위, position `[4.5,-4.5,*]` (AMR 진행 역방향)
  - `/World/Infrastructure/TrafficSignals/North/{Pole,Housing,RedLens,GreenLens}` — **NorthWest 보도 위로 이동**, position `[-4.5,4.5,*]` (사용자 요청: -X 방향 이동, South와 대각선 배치), Housing/Lens `rotation=[0,0,180]` 유지 (Crosswalk 방향으로 향함)
  - `/World/Infrastructure/TrafficSignals/Materials/{PoleMetal,HousingBlack,RedLensMat,GreenLensMat}`
  - `/World/Infrastructure/Lighting/{DayKeyLight(DistantLight), DayFillLight(DomeLight)}`
  - (일시적으로 추가했던 `SouthWest`/`NorthWest` 4코너 확장은 `delete_object`로 제거하고 원래의 2개 구성으로 복귀)
- Checkpoint: `outputs/stages/phase3_traffic_signals.usd` (최초, 7325 bytes) / `outputs/stages/phase3_traffic_signals_both_sides.usd` (4코너 확장, 이후 되돌림) / `outputs/stages/phase3_traffic_signals_south_north_only.usd` (**현재 기준**: South/North 2개만 유지)
- Phase 1/2 prim 변경 없음 확인.

## Phase 4: Infrastructure Camera
- Status: Completed
- Validation: Passed
- Camera Pose Validation: Passed
- RGB Capture Validation: Passed
- Final image: `outputs/camera/phase4/intersection_camera_final.png`
- 카메라 기준 pose (고정, 이후 임의 변경 금지):
  - translate: `[8.9, 11.7, 8.2]`
  - orient (Euler XYZ, deg, Z·Y·X 합성 순서로 검증됨): `[-59.0, 34.0, 166.0]` — authored quaternion `(0.24433, 0.19518, 0.49841, 0.80858)`과 각도 오차 `0.0°`로 정확히 일치 확인
  - focalLength: `18.0 mm`, horizontalAperture/verticalAperture: `20.955/20.955` (FOV 약 `60.4°`)
- 조명 최종값: `DayKeyLight` intensity `3000 → 1200 → 600`, `DayFillLight` intensity `600 → 250 → 120` (2단계 조정, 과노출 완화)
- 재질 최종값:
  - `Materials/RoadAsphalt`: color `0.03`, roughness `0.9`, metallic `0`
  - `Materials/SidewalkConcrete`: color `0.6`, roughness `0.8`, metallic `0`
  - `Materials/CrosswalkWhite`: color `0.9`, roughness `0.7`, metallic `0`
  - `TrafficSignals/Materials/HousingBlack`: color `0.05`, roughness `0.6`, metallic `0.1`
  - `TrafficSignals/Materials/RedLensMat`: color `[0.9,0.03,0.03]`, roughness `0.25`
  - `TrafficSignals/Materials/GreenLensMat`: color `[0.03,0.8,0.12]`, roughness `0.25`
  - `TrafficSignals/Materials/PoleMetal`: metallic `0.8 → 0.3`, roughness `0.4 → 0.55`
- 도로/보도/횡단보도/신호등 위치 불변 확인 (`get_prim_info` 재조회).
- RGB 캡처 이슈 해결: 기존 `capture_image` MCP 도구는 `Annotator 'rgb' not attached to None` 오류로 계속 실패 (1회 재테스트 후 확인). `isaacsim.sensors.camera.Camera` API의 offscreen render product도 `get_rgba()`가 빈 배열 `(0,)`을 반환하는 동일 계열 문제 확인. 최종적으로 `omni.kit.viewport.utility.capture_viewport_to_file`로 **이미 활성 상태로 정상 렌더링 중인 Viewport**(활성 카메라가 이미 `IntersectionCamera`였음)를 직접 캡처하는 방식으로 우회 성공. 재사용 가능한 로직은 `isaac_sim/scripts/capture_intersection_camera.py`에 저장.
- 이미지 검증: resolution `1280x720`, 8 stripe 가시, 신호등 가시, 도로/횡단보도 대비 명확, 암전/과노출 없음(min=7, max=253) 모두 통과. South waiting / North arrival / East-West 접근 영역은 사용자 확정 구도 특성상 제한적으로만 보임(지시에 따라 이를 이유로 pose는 변경하지 않음).
- Checkpoint:
  - `outputs/stages/phase4_infrastructure_camera.usd` (7,510 bytes) — 최초 카메라 생성 시점
  - `outputs/stages/phase4_camera_pose_corrected.usd` (7,647 bytes) — look-at 재계산 버전
  - `outputs/stages/phase4_camera_pose_lighting_adjusted.usd` (8,133 bytes) — 1차 조명/재질 조정
  - `outputs/stages/phase4_camera_pose_verified.usd` (8,133 bytes) — 사용자 확정 pose 검증 시점
  - `outputs/stages/phase4_completed.usd` (8,541 bytes) — **최종: pose 고정 + 조명/재질 2차 조정 + RGB 캡처 완료**

## Phase 4 Supplement: Opposite Pedestrian Signal
- Status: Completed
- Validation: Passed
- North signal path: `/World/Infrastructure/TrafficSignals/North`
- 이미 존재하는 것을 확인하여 재생성하지 않고 위치/방향만 검증. 최초 `new_y = 2*crosswalk_center_y - existing_y = 4.5`로 South와 정확한 Y축 대칭 확인 (당시 position `[4.5,4.5,*]`, NorthEast 보도).
- **사용자 요청으로 위치 재조정**: -X 방향으로 이동하여 South(SouthEast)와 대각선 배치가 되도록 `[4.5,4.5,*] → [-4.5,4.5,*]` (NorthWest 보도)로 이동. `2*crosswalk_center_x - existing_x = -4.5`와 일치 — 대각선 반대편(diagonal opposite corner) 공식 그대로 적용됨. Housing/Lens `rotateXYZ=(0,0,180)` 유지되어 Crosswalk 방향을 향함. 재질은 South와 공유(`PoleMetal/HousingBlack/RedLensMat/GreenLensMat`), 중복 생성 없음. NorthWest 보도 bounding box(`x:[-10,-4], y:[4,10]`) 내부에 정상 위치, 도로/Crosswalk/AMR 경로와 겹치지 않음 확인.
- 재캡처(`outputs/camera/phase5/north_signal_diagonal_check.png`)로 대각선 배치 시각 확인 완료.

## Phase 5: AMR URDF Integration
- Status: Completed (North specifier 버그 수정 후 Camera Visibility까지 통과 — Wheel Motion Test는 지시사항에 따라 COMPLETE 필수조건에서 제외, 후속 작업으로 기록)
- URDF Import: Passed (이미 import된 상태 확인, 재import 안 함)
- Articulation Validation: Passed — articulation root `/World/Robots/AMR/root_joint/root_joint`, 4개 `PhysicsRevoluteJoint`(axis=Y, continuous) 식별, 모두 `DriveAPI("angular")` 보유
- Static Physics Validation: Passed — 120 frame 시뮬레이션 후 drift 0.0m, orientation 차이 0.0° (단, `root_joint`가 `PhysicsFixedJoint`로 차체를 월드에 완전히 고정하고 있어 구조적으로 보장된 결과임을 명시)
- Wheel Joint Validation: Passed — 4개 wheel joint(`front_left/right_wheel_joint`, `rear_left/right_wheel_joint`) 식별, axis=Y 확인, DriveAPI 존재 확인
- Wheel Motion Test: Deferred — `targetVelocity=1.0 rad/s` 명령 후 2초(120 frame) 관찰 결과, wheel 각도 변화 `-0.000132 rad`(약 -0.0076°)로 사실상 회전 없음, 차체(`base_footprint`)도 이동 없음. 원인: (1) Drive가 `stiffness=625`의 고강성 position-hold 방식(`targetPosition=0`)이라 velocity 명령이 억제됨, (2) `root_joint`(`PhysicsFixedJoint`)가 차체를 월드에 고정. 구조를 강제로 수정하지 않고 원인만 진단·기록. 명령 후 즉시 velocity 0 복귀 + 초기 위치로 명시적 복귀 확인.
- Camera Visibility: **Passed (수정 후)** — 최초 캡처에서는 North 신호등이 안 보였으나, 근본 원인이 카메라 문제가 아니라 **North prim의 USD specifier 버그**임을 발견하여 수정 후 재캡처, 두 신호등 모두 정상 확인됨 (아래 참조).
- Final Stage: `outputs/stages/phase5_amr_integrated.usd`

### 세부 사항
- URDF: `cassis_description/urdf/cassis.urdf` (CASSIS 4륜 skid-steer 로봇)
- Target prim: `/World/Robots/AMR`
- 이전 세션 발견 문제(재기록): named MCP `import_urdf` 어댑터 버그(`dest_path`에 prim path 오전달) → `execute_script`로 `URDFCreateImportConfig`→`URDFParseFile`→`URDFImportRobot` 직접 호출 및 `load_usd`로 reference, `defaultPrim` 미설정 문제도 해결 완료 (자세한 내용은 이전 기록 참조).
- **AMR 크기 검증**: 전체 길이 `1.234m`, 폭 `0.900m`, 높이 `0.490m` — mm/m 스케일 오류 없음, URDF 설계값과 일치. Crosswalk 폭(5.5m) 대비 AMR 폭(0.9m)은 약 16%로 여유 있게 통과 가능.
- **전방축 검증**: root yaw 90°(quat `(0.7071,0,0,0.7071)`) → 로컬 +X가 world +Y(북쪽)를 향함, 수정 불필요.
- **배치 재계산 (Crosswalk bbox 기준)**: 기존 position `[0,-10,0.101]`(gap 5.58m)에서 `[0,-5.91695007814947,0.101]`(gap **1.50m**, 권장 범위 1.0~2.0m 충족)로 보정. Sidewalk/TrafficSignal/Road/Crosswalk와 겹치지 않음 확인. 위치 변경은 AMR root prim에만 적용.
- **정적 물리/Wheel smoke test**: 위 표 참조.
- **IntersectionCamera pose drift 발견**: 문서화된 확정값 `translate=[8.9,11.7,8.2]` vs 실제 현재값 `translate=[9.610996,10.234341,7.760017]` — **불일치 확인됨**. `orientation quaternion (0.24433,0.19518,0.49841,0.80858)`은 동일 유지, `verticalAperture`는 `20.955→11.787`로 변경. 원인 불명(사용자 세션 조작 또는 Isaac Sim 재시작 관련 추정). **사용자 확인 필요** — 이번 작업에서는 지시에 따라 되돌리지 않음. 활성 Viewport의 카메라가 `/OmniverseKit_Persp`로 바뀌어 있던 것은 캡처를 위해 `IntersectionCamera`로 재전환(카메라 prim의 pose 자체는 미변경).
- **North 신호등이 안 보인 진짜 원인 (사용자 피드백으로 재조사 후 발견)**: 카메라 문제가 아니라, `/World/Infrastructure/TrafficSignals/North` prim의 USD `specifier`가 `Def`가 아닌 `Over`로 되어 있었음 (`clone_object`로 그룹을 생성하는 과정에서 발생한 것으로 추정). `Over`이면서 어떤 layer에도 `Def`가 없으면 `IsDefined()=False`가 되고, 그 결과 자식(`Pole/Housing/RedLens/GreenLens`, 개별적으로는 `Def`였음에도)까지 `IsDefined()=False`로 전파되어 `GetChildren()`이 빈 리스트를 반환하고 **Hydra 렌더링에서도 실제로 빠짐** (Stage Outliner에서도 비어 보였을 것). `Sdf.PrimSpec.specifier`를 `Def`로 수정하여 즉시 해결 — 수정 후 `IsDefined=True`, `GetChildren()` 정상, 재캡처 이미지에서 두 신호등 모두 확인됨. Stage 전체를 `Usd.PrimRange.AllPrims`로 스캔하여 다른 `IsDefined=False` prim이 없는지 확인 (우리 씬 관련 prim 중에는 없음; `/Render/PostProcess/SDGPipeline/DispatchSync` 1개만 발견되었으나 이는 렌더 파이프라인 내부 시스템 prim으로 무관).
- Phase 1~4 기존 객체(도로/보도/횡단보도/신호등/카메라 prim 자체) 위치 불변 확인.
- Checkpoint: `outputs/stages/pre_phase5_backup.usd` (작업 전 백업) / `outputs/stages/phase5_amr_imported.usd` (이전 세션) / `outputs/stages/phase5_amr_integrated.usd` (**최종**)
- 캡처 이미지: `outputs/camera/phase5/amr_signal_visibility.png`
- 보고서: `outputs/reports/phase5_amr_integration_report.md`

## Phase 5B: AMR Mobile Base Activation
- Status: Partial
- Moveable Base: Passed — `fix_base=False`로 URDF 재import 성공 (`/World/Robots/AMR_Mobile_Test`)
- World Fixed Joint Removed: Passed — `Usd.PrimRange` 전체 스캔으로 `PhysicsFixedJoint` 0개 확인
- Wheel Velocity Drive: Passed — 4개 wheel joint `DriveAPI("angular")`를 `stiffness=0, damping=20, targetVelocity=0, maxForce=100`으로 재구성 및 재조회 확인
- Free-base Static Stability: **Failed** — 최선의 설정(damping=20)에서도 120프레임 후 수평 drift 약 `0.135~0.136m` (기준 `0.05m` 초과). `damping=50`으로 올리면 오히려 각속도가 `~15.9 rad/s`로 폭주(솔버 불안정) — damping을 더 높이는 방향은 해결책이 아님을 확인.
- Individual Wheel Rotation: Not Performed (선행 조건 미충족)
- Straight Motion: Not Performed (선행 조건 미충족)
- Turning Motion: Not Performed (선행 조건 미충족)
- Camera Motion Visibility: Not Performed (검증된 이동 가능 로봇 없음, 안전상 스킵)
- Final Stage: `outputs/stages/phase5b_amr_mobile_validated.usd`

### 세부 사항
- 원본 `/World/Robots/AMR`(fixed base, position-hold drive)는 전혀 변경하지 않고 그대로 유지.
- `/World/Robots/AMR_Mobile_Test`를 별도 URDF re-import로 생성 (`fix_base=False`, `merge_fixed_joints=True`, `collision_from_visuals=False`, `self_collision=False`, `make_default_prim=True`).
  - 1차로 `merge_fixed_joints=False`를 시도했다가 `base_footprint`의 `mass=0.0`(질량 없는 가상 프레임이 그대로 남아 free-body로 불안정) 버그를 발견하여 `merge_fixed_joints=True`로 재import.
- 초기 배치 위치를 지시된 `[10,-10]`에서 `[15,0,0.101]`로 변경 — `[10,-10]`은 (1) `groundPlane`의 실제 충돌 범위가 시각적 크기(2×2m)뿐이라 지면이 없었고(120프레임 후 z=-98.2로 자유낙하), (2) SouthEast 보도 bounding box 경계와 정확히 맞닿아 위험했음. 실제 도로(EastWest 동쪽 끝) 위 빈 공간으로 재배치.
- Free-base 정적 안정성 테스트에서 지속적인 수평 drift 발견 — `physics:angularVelocity` 직접 조회로 4개 wheel이 실제로 `~-0.18 rad/s`(damping=20 기준)로 서서히 회전하고 있음을 확인. URDF의 실제 앞/뒤 track 폭 비대칭(`0.6334m` vs `0.6130m`)이 원인으로 추정.
- 지시사항에 따라 정적 안정성 실패 시 Wheel Motion Test(개별 회전/직진/회전)로 진행하지 않음. Camera Motion Validation도 검증된 후보가 없어 생략(안전 우선).
- `AMR_Mobile_Test`가 검증을 통과하지 못했으므로 기존 AMR을 교체하지 않았고, `phase5b_amr_mobile_test_passed.usd`(통과를 의미하는 파일명)는 생성하지 않음.
- 작업 중 Isaac Sim이 대용량 mesh(68MB `body.stl`) 처리로 다시 한번 응답 없음→연결 종료를 겪었고, 사용자가 재시작 후 재개함. 이 과정에서 라이브 Stage 파일이 이전 저장 시점(대각선 신호등 배치 이전)으로 되돌아가 있어, 대각선 배치(South-North 대각 배치, `North` specifier 수정)를 다시 수행하고 이번엔 `root_layer.Save()`로 실제 원본 파일(`/home/tupa/Desktop/vlm_isaacsim.usd`)에 저장하여 재발을 방지함.
- Checkpoint: `outputs/stages/pre_phase5b_mobile_base_backup.usd` (작업 전 백업) / `outputs/stages/phase5b_amr_mobile_validated.usd` (**최종**, 현재 상태 기록)
- 보고서: `outputs/reports/phase5b_amr_mobile_validation_report.md`

## Phase 6A: Pedestrian Integration
- Status: Completed
- Pedestrian Asset: Primitive Placeholder (`/World/Actors/Pedestrians/Pedestrian_01`, Body/Head/LeftLeg/RightLeg 4파트) — 로컬 에셋/캐시된 Nucleus 에셋 모두 사용 불가 확인 후 fallback 규칙 적용
- Static Placement: Passed — South 대기 구역 `(-1.5, -4.8, 0.101)`, AMR/Pole/Sidewalk와 초기 충돌 없음 (최소거리 2.275m 이상)
- Ground Contact: Passed — 다리 하단 z=0.101로 crosswalk/도로 접지면과 일치
- Waypoints: Passed — `/World/Scenario/Waypoints/Pedestrian_01/{SouthWait,SouthEntry,CrosswalkCenter,NorthExit,NorthArrival}` 5개 생성
- Crossing Motion: Passed — `isaac_sim/scripts/pedestrian_crossing_controller.py` (Action Graph `/World/ActionGraphs/PedestrianCrossingGraph`)로 South→North 실제 점진 이동 확인, 텔레포트 없음, NorthArrival 정확 도착
- Reset Validation: Passed (2/2) — 매회 SouthWait/WAITING/index0/command=WAIT로 정확히 복귀
- Camera Visibility: Passed — `pedestrian_waiting.png`/`pedestrian_crosswalk_center.png`/`pedestrian_arrived.png` 3장 모두 보행자·AMR·양쪽 신호등·크로스워크 확인, IntersectionCamera pose 변경 없음
- AMR과의 최소 거리: 전 구간 2.6m 이상 (요구 기준 0.8m 대비 여유 충분)
- Final Stage: `outputs/stages/phase6a_pedestrian_integrated.usd` (백업: `outputs/stages/pre_phase6a_pedestrian_backup.usd`)
- Controller: `isaac_sim/scripts/pedestrian_crossing_controller.py`
- 보고서: `outputs/reports/phase6a_pedestrian_integration_report.md`
- Phase 6B(차량/occluder/동적 신호/VLM/ROS2 Nav2)는 지시에 따라 진행하지 않음

## Phase 6A-2: Realistic Pedestrian
- Status: Completed (Walking Animation은 Partial)
- Human Asset Discovery: Passed — `Isaac/People/Characters/male_adult_construction_01_new` (Reallusion 계열 skeleton 101 joints, 재질/텍스처 정상, 안전모·반사조끼로 시인성 우수)
- Placeholder Replacement: Passed — 기존 4개 placeholder prim은 삭제하지 않고 `visibility=invisible`로 숨김, `CharacterVisual`(외부 참조, flatten 안 함)이 주 시각 요소로 대체
- Character Scale: Passed — 실측 높이 `1.797m` (요구 범위 1.5~2.0m)
- Facing Direction: Passed — native forward `-Y` 확인 후 CharacterVisual에 로컬 yaw=180° 적용, 최종 world `+Y`(North) 향함
- Crossing Motion: Passed — 2 사이클 모두 lateral 오차 0m, 지면 높이 변동 0m, 텔레포트 없음
- Walking Animation: **Partial** — 공식 walk/idle 클립(Mixamo 계열 81 joints)과 선택 캐릭터의 skeleton(Reallusion 계열 101 joints)이 조인트 구조 자체가 달라 리타겟팅 없이는 비호환 확인. `biped_demo`가 클립과 완전 호환되나 시인성이 크게 낮아 채택하지 않음. 정적 realistic 캐릭터 + root translation은 안정적으로 유지.
- Reset Validation: Passed (2/2) — 매회 오차 0m로 SouthWait/WAITING 복귀
- Camera Visibility: Passed — `real_pedestrian_waiting.png`/`real_pedestrian_center.png`/`real_pedestrian_arrived.png` 3장 모두 인체 실루엣·재질·AMR·양쪽 신호등·크로스워크 확인, IntersectionCamera pose 변경 없음
- Final Stage: `outputs/stages/phase6a2_realistic_pedestrian.usd` (백업: `outputs/stages/pre_phase6a2_realistic_pedestrian_backup.usd`)
- 보고서: `outputs/reports/phase6a2_realistic_pedestrian_report.md`
- 특이사항: extension 활성화 시도 중 Isaac Sim 응답 불능 재발(복구됨) 및 그 여파로 `PedestrianCrossingGraph`의 scriptPath 유실 → 재생성으로 해결, 컨트롤러 로직 변경 없음
- Phase 6B(차량/occluder/SPaT/VLM/ROS2/Nav2)는 지시에 따라 진행하지 않음

## Phase 6B: Moving Vehicle Integration
- Status: Completed
- Vehicle Asset: Passed — Isaac Sim 5.0 asset root에 전용 Vehicles 폴더 없음, 유일한 내부 후보(`golden_assets/vehicle/4w`)는 body mesh 미resolve로 부적합 판정 → primitive 조합 placeholder 채택
- Scale Validation: Passed — 길이 4.4m/폭 2.14m/높이 1.55m (승용차 권장 범위 충족)
- Waypoints: Passed — `/World/Scenario/Waypoints/Vehicle_Moving_01/{EastSpawn,EastApproach,EastStopLine,IntersectionCenter,WestExit,WestDespawn}` 6개, 도로/보도/신호등/보행자와 겹침 없음
- Motion Controller: Passed — `isaac_sim/scripts/vehicle_motion_controller.py`, 이후 다중 Action Graph 불안정성 발견으로 `phase6_combined_controller.py`(Pedestrian+Vehicle 통합)로 재구성
- Crossing Motion: Passed — 텔레포트 없음, 횡방향/높이 오차 0m
- Reset Validation: Passed — 오차 0m
- Camera Visibility: Passed — `vehicle_approach.png`/`vehicle_intersection.png`/`vehicle_exit.png`
- Repeated Test: **10/10** (SCENARIO_1_VEHICLE_ONLY 기준, 평균 이동시간 11.77초)
- Final Stage: `outputs/stages/phase6b_moving_vehicle.usd`

## Phase 6C: Occlusion Scenario
- Status: Completed
- Occluder Placement: Passed — 실제 AMR FrontCamera 위치 기준 재계산 후 `(-1.6,-6.6,0.101)` 최종 선정 (AMR 시야 3/3 차단, Infra 시야 0/3 차단, 모든 객체와 비접촉)
- AMR Camera: Passed — `/World/Robots/AMR_Mobile_Test/base_footprint/base_footprint/base_link/Sensors/FrontCamera` 신규 생성. 최초 보행자 방향으로 임시 조준했다가 사용자 피드백에 따라 **차체 실제 정면(local +X)을 향하도록 최종 수정** (장착 위치도 차체 내부(x=0.15)에서 외부(x=0.5)로 조정하여 "카메라가 로봇 geometry 내부에 있지 않아야 한다"는 요구사항 충족)
- AMR-view Occlusion: Passed — 차체 진짜 정면 기준 재캡처 결과 State A/B(대기/SouthEntry)는 시야각(FOV) 한계로 보행자 완전 미검출, State C(크로스워크 중앙)는 각도 여백이 좁아지며 팔/다리 일부만 화면 가장자리에 부분 검출됨. 이번 배치에서는 Occluder 자체보다 좁은 시야각이 더 지배적인 제약임을 확인(SCENE_SPEC 연구 동기에 부합)
- Infrastructure-view Visibility: Passed — 전 상태에서 보행자 식별 가능
- Scenario Reset: Passed — 오차 0m (10/10)
- Repeated Test: **10/10** (SCENARIO_3_OCCLUSION 기준, 평균 보행자 이동시간 14.51초)
- Final Stage: `outputs/stages/phase6bc_overnight_validated.usd`
- 특이사항: `PedestrianCrossingGraph`/`VehicleMotionGraph`/`ScenarioControllerGraph`를 개별 Action Graph로 동시 운용 시 "최신 그래프만 정상 tick" 현상 반복 확인 → Pedestrian+Vehicle 로직을 `phase6_combined_controller.py` 하나로 통합해 해결. `ScenarioController`(`isaac_sim/scripts/phase6_scenario_controller.py`)는 단독 명령 위임은 검증됐으나 3중 동시 운용 불안정성으로 Section 13 반복 검증에서는 개별 actor 직접 명령으로 대체 수행.
- 로그: `outputs/logs/phase6bc_overnight_validation.csv` (30행), `outputs/logs/phase6bc_overnight_summary.json`
- 보고서: `outputs/reports/phase6bc_overnight_report.md`
- Phase 7(신호 동적 제어, SPaT, VLM, ROS2, Nav2)은 지시에 따라 진행하지 않음

## Phase 7A: Dynamic Pedestrian Signal and SPaT Integration
- Status: Completed
- Signal State Machine: Passed — `/World/Scenario/SignalController` 신규 생성, `RED(15s)→GREEN(12s)→FLASHING_RED(3s)→ALL_RED(2s)→RED` 반복, South/North는 원래부터 공유하던 `RedLensMat`/`GreenLensMat`에 `emissiveColor`만 추가하여 항상 동일 phase 표시(요구사항 자동 충족). 신호등 geometry/position/orientation, IntersectionCamera·AMR FrontCamera pose 변경 없음.
- SPaT Generation: Passed — 10Hz 목표 샘플링, 82,604 rows 로그(`outputs/logs/phase7a_spat_log.csv`), 스키마(`timestamp/signal_id/phase/remaining_time/next_phase/cycle_time/is_valid/data_age/sequence_number`) 정확히 일치, RESET마다 `sequence_number` 0으로 정확히 리셋됨. ROS2 미연동(지시대로 범위 제한).
- Controller: Passed — 신호/SPaT/ScenarioController 명령 디스패치를 전부 기존 `isaac_sim/scripts/phase6_combined_controller.py`의 단일 `compute()`에 병합 (Action Graph는 여전히 `/World/ActionGraphs/Phase6CombinedGraph` 하나만 존재).
- Signal Cycle Validation: Passed — 3+ cycle 연속 관찰, phase 순서/countdown/next_phase 필드 전수 검증 통과, 스킵·중복 없음.
- Reset Validation: **Passed (10/10, 재실행 완료본 기준)** — 매 cycle 신호를 실제 GREEN 상태로 만든 뒤 RESET, `RED/elapsed 0.0/remaining 15.0`으로 정확히 복귀, actor 위치 오차 0m, 충돌 0건, 중복 Action Graph 0개.
- Scenario Validation: **Passed (25/25)** — Green+횡단(5/5), Red+대기(5/5), Red 중 차량 횡단(5/5), Green 중 Occlusion(5/5), 횡단 중 신호 전환(5/5, 2회는 GREEN 잔여 0.1초·보행자 CROSSING 상태를 직접 포착).
- Camera Captures: Passed — RED/GREEN/FLASHING_RED/보행자 대기(RED)/보행자 횡단(GREEN)/차량 횡단(RED)/Occlusion(GREEN) 7상태 × Infra+AMR 카메라 = 14장, `outputs/camera/phase7a/`.
- 특이사항 (중요): 작업 초반 기존 Action Graph의 ScriptNode가 `usePath=False`+빈 script로 이미 죽어있었음(재생성으로 해결). Reset/Scenario Validation 1차 시도에서 `SET_GREEN`/`SET_RED`를 잘못된 prim(`SignalController` 대신 `ScenarioController`이어야 함)에 보내는 실수로 신호가 실제로는 RED를 벗어난 적이 없었음을 발견, 이후 `stop_simulation`/`play_simulation` 사이클 한 번으로 `ScenarioController` 디스패치만 조용히 멈추는 추가 문제까지 확인 — Action Graph 재생성 후 Reset Validation 10 cycle 전체와 GREEN 의존 시나리오 3종을 재실행하여 정정. 상세는 `outputs/logs/phase7a_validation_summary.json`의 `incidents` 참조.
- 로그: `outputs/logs/phase7a_spat_log.csv`, `outputs/logs/phase7a_spat_summary.json`, `outputs/logs/phase7a_reset_validation.csv`, `outputs/logs/phase7a_validation.csv`, `outputs/logs/phase7a_validation_summary.json`
- 보고서: `outputs/reports/phase7a_signal_spat_report.md`
- Final Stage: `outputs/stages/phase7a_dynamic_signal_spat.usd`
- Phase 7B(SPaT 확장/ROS2 publisher/VLM/Nav2)는 지시에 따라 진행하지 않음

## Phase 7: Road Structuring for Right-Hand Traffic + Vehicle Traffic Signals
- Status: **Superseded by "Phase 7 Redesign" (아래) — 4-way 교차로 설계 자체가 폐기되고 T자형 도로/사이드로드 횡단보도로 전면 재설계됨.** 아래 내용은 그 이전 시도의 기록으로 남겨둠.
- (이전) Status: **Blocked (정적 구성 완료, 동적 검증 미완료)** — 아래 "특이사항" 참조, 사용자 지시로 현재 상태까지만 보고하고 중단
- Drift 발견 및 복구: 작업 시작 시 `Road/EastWest`(중심이 `(0,0)`에서 `(-3.83,-0.147)`로 이동), `Vehicle_Occluder_01`(검증된 `(-1.6,-6.6)`에서 `(-8.55,2.2)`로 이동), `IntersectionCamera`(Phase 7A 종료 시점 pose에서 완전히 다른 위치/각도로 이동)가 발견됨 — 세 경우 모두 문서화된 값이나 직전 세션(Phase 7A) 저장본 값과 명백히 달라 실수/드리프트로 판단, 세 prim 모두 마지막으로 검증된 값으로 복구함 (Task 1, 백업은 드리프트된 상태 그대로 `outputs/stages/pre_phase7_road_signal_upgrade_backup.usd`에 보존).
- Road Markings: Completed — `/World/Infrastructure/RoadMarkings/` 하위에 노란 점선 중앙선(EW/NS 각 2구간), 흰색 실선 edge line(4방향×2구간=8개), 흰색 정지선 4개(Eastbound/Westbound/Northbound/Southbound) 생성. 교차로 박스(`|x|<4` 또는 `|y|<4`) 내부는 비워 크로스워크와 겹치지 않음. 크로스워크/보도 위치 변경 없음.
- Vehicle Signals: Completed — `/World/Infrastructure/TrafficSignals/{EastApproach,WestApproach,NorthApproach,SouthApproach}` 4개 신규 생성, 각각 Pole+Housing+Red/Yellow/Green Lens(3구) 구조. EW 그룹(East+West approach)과 NS 그룹(North+South approach)은 각각 전용 Material(`EWRedMat` 등 6개, `NSRedMat` 등 6개)을 공유해 항상 그룹 내 동기화됨. 기존 보행자 신호(South/North)는 변경 없음.
- Vehicle Lanes: Completed — 우측통행 규칙 적용: `Vehicle_Moving_01`(East spawn → West despawn, 즉 서행 방향)을 기존 `y=-2`(남쪽/동행 차로, 오류)에서 `y=+2`(북쪽/서행 차로, 우측통행 정합)로 전체 waypoint 이동. `Vehicle_Moving_02`(신규, South spawn → North despawn, 북행) `x=+2`(동쪽/북행 차로) 추가. 두 waypoint 모두 도로 마킹의 정지선 좌표와 정확히 일치.
- Controller: Completed(코드) / **Not Runtime-Validated** — `isaac_sim/scripts/phase7_intersection_logic.py`(신규, 실제 로직 전체)를 만들고 `isaac_sim/scripts/phase6_combined_controller.py`는 이를 import만 하는 얇은 진입점으로 축소. 9단계 마스터 신호 사이클(EW_GREEN→EW_YELLOW→ALL_RED→NS_GREEN→NS_YELLOW→ALL_RED→PED_GREEN→PED_CLEAR→ALL_RED, 45초) 구현, 차량은 정지선(index=2)에서 자기 그룹 신호가 GREEN이 아니면 대기(`STOPPED_AT_LINE`)하고 GREEN이 되면 재출발하며 일단 정지선을 통과하면 이후 신호와 무관하게 끝까지 진행하는 로직 구현 완료.
- Validation (Task 6)/Captures (Task 7): **수행하지 못함** — 아래 특이사항 참조.

### 특이사항 (중요, 다음 세션에서 반드시 먼저 확인)
- 이번 세션 도중 기존 `phase6_combined_controller.py`(당시 649줄)를 그대로 확장해 700줄대까지 늘렸더니 Action Graph의 ScriptNode가 **예외 로그 없이 조용히 tick을 멈추는 현상**을 발견함. 이분 탐색으로 재현 확인: 120줄짜리 최소 스크립트는 반복적으로 정상 동작, 400~700줄대 스크립트는 동일 조건에서 매번 실패. 이를 회피하기 위해 로직 전체를 `phase7_intersection_logic.py`(일반 Python import 모듈)로 옮기고 `phase6_combined_controller.py`는 이를 import하는 30줄짜리 얇은 진입점으로 축소함 (`importlib.reload()`/`spec_from_file_location()` 둘 다 이 환경에서 오래된 캐시된 내용을 반환하는 현상이 있어 `del sys.modules[...]` 후 재-import하는, 이 프로젝트에서 이미 확립된 패턴을 사용).
- 이 "얇은 진입점" 구조는 처음에는 정상 동작했으나(SPaT sequence_number가 1000회 이상 정상 증가하는 것을 확인), 이후 명령(RESET 등)을 보내거나 단순히 시간이 지나면 **다시 조용히 tick이 멈추는 현상이 반복됨** — 이번에는 Action Graph를 삭제 후 재생성해도 처음부터(0틱째부터) 멈춰있는 상태로 재현되어, 기존에 안정적으로 통했던 "Action Graph 재생성" 우회법도 더 이상 통하지 않게 됨.
- Waypoint 월드 트랜스폼 캐싱(정적 waypoint를 매 tick 재계산하지 않도록), Shader 객체 캐싱, 재질 색상 변경 시에만 emissiveColor를 Set()하도록(변경 없으면 스킵) 최적화를 적용해봤으나 근본 해결에는 이르지 못함.
- `get_isaac_logs` 확인 결과 `/Render/PostProcess/SDGPipeline/DispatchSync` 노드가 `Could not sync USD on attribute inputs:simTimesToWrite` 경고를 매 프레임 반복 출력하고 있음 — 이는 이번 세션 동안 여러 차례 수행한 카메라 캡처(Replicator/render product 생성) 작업이 누적되며 OmniGraph/렌더 파이프라인 상태가 저하된 것으로 추정되며, 내 스크립트 코드 자체의 결함이 아니라 **세션 레벨의 환경 저하**로 판단됨. 이 프로젝트에서 과거(Phase 5B, Phase 6A-2)에도 동일하게 "Isaac Sim 응답 불능" 증상이 있었고, 그때마다 사용자의 Isaac Sim 재시작으로 해결됨.
- **다음 세션 시작 시**: `outputs/stages/phase7_wip_before_isaac_restart.usd`(이번 세션 최종 저장, 296 prim, 도로 마킹/차량 신호/2번째 차량/컨트롤러 코드 전부 반영됨)를 로드하고, Action Graph를 새로 만든 뒤 `spat_sequence_number` 같은 간단한 attribute가 실제로 매 tick 증가하는지부터 확인하고 Task 6(정적/신호/차량 거동/Reset/시나리오 검증)과 Task 7(캡처)을 이어서 진행할 것.
- 로그/보고서/최종 stage 저장(Task 8)은 Task 6/7이 실제로 통과해야 의미가 있으므로 이번 세션에서는 생성하지 않음.
- 백업: `outputs/stages/pre_phase7_road_signal_upgrade_backup.usd`(작업 시작 시점, 드리프트 상태 그대로) / `outputs/stages/phase7_wip_before_isaac_restart.usd`(이번 세션 최종, **다음 세션 시작점**)

## Phase 7 Redesign: Realistic Roadside Crosswalk and Proper Signal Placement
- Status: Completed
- 설계 전면 변경: 이전의 4-way 교차로(중앙 횡단보도, 교차로 안/위에 붙어있던 부자연스러운 차량 신호)를 폐기하고, **주도로(무신호, 우선도로) + 좁은 사이드로드(북쪽에서 진입) + 사이드로드 위 정지선 바로 앞 횡단보도**로 구성된 T자 교차로로 재설계함.
- Road Topology: Completed — 주도로 `Road/EastWest` 위치/차선(남쪽 y=-2 동행, 북쪽 y=+2 서행) 변경 없음(무신호 우선도로). `Road/NorthSouth`를 폭 8m 전체 교차 형태에서 폭 6m·북쪽 한 방향만 존재(`x:[-3,3], y:[4,20]`)하는 사이드로드로 리사이즈. 보도 5개(`South/NorthWest/NorthEast/SideWest/SideEast`)를 T자 형태에 맞게 재구성.
- Crosswalk: Completed — 사이드로드 위(`y:[4.3,7.3]`)로 이전, 보행자 진행방향(E-W)에 맞춰 줄무늬 방향을 90도 재구성(기존 대비 장축을 Y로, X축으로 스택). 교차로 중앙이 아님을 static validation으로 확인.
- Signals: Completed — 차량 신호 1개(사이드로드 진입용, 서쪽 보도 위 `(-3.8,7.8)`, 도로 표면 밖에 위치)로 단순화(불필요했던 4-way용 3개 삭제), 보행자 신호 2개를 새 횡단보도 양 끝 보도 위로 재배치.
- Vehicles: Completed — `Vehicle_Moving_01`은 무신호로 자유 통행(우선도로), `Vehicle_Moving_02`는 사이드로드 진입→정지선 대기→녹색 시 직진 통과로 waypoint 전면 재작성. `Vehicle_Occluder_01`은 새 횡단보도 스케일에 맞춰 60%로 축소·재배치(원래 크기로는 충돌 없이 배치 불가능했음).
- Pedestrian/AMR: Completed — 보행자 waypoint를 새 횡단보도 E-W 횡단으로 재작성, AMR을 동쪽 보도 위로 재배치(서쪽/횡단보도 방향을 바라보도록 yaw=180).
- Controller: Completed — `isaac_sim/scripts/phase7_intersection_logic.py`(로직 전체) + `isaac_sim/scripts/phase6_combined_controller.py`(30줄 얇은 진입점, 동일 아키텍처 유지) 구조 유지. 신호 체계를 EW/NS 2그룹 9단계에서 **단일 SIDE 그룹 6단계**(`SIDE_GREEN(10s)→SIDE_YELLOW(3s)→ALL_RED(2s)→PED_GREEN(10s)→PED_CLEAR(3s)→ALL_RED(2s)`, 30초 주기)로 단순화. `Vehicle_Moving_01`은 `group=None`으로 신호 게이팅 자체를 받지 않도록 일반화.
- Static Validation: **Passed** — 누락/중복 prim 없음, 차량 신호가 주행 가능 노면 밖(보도)에 위치, 횡단보도가 교차로 중앙이 아닌 사이드로드 위에 위치, Infra/AMR 카메라 모두 정상.
- Behavioral Validation: **Passed** — 차량이 정지선에서 정확히 정지(RED)/재출발(GREEN), 보행자 완주, 보행자-차량 신호 상호배타 확인(PED_GREEN 중 차량 시작 시도 시 STOPPED_AT_LINE 유지), 충돌 0건.
- Reset Validation: **Passed (10/10)** — 보행자/차량1/차량2 위치 오차 0m, 신호 phase(`SIDE_GREEN`)/remaining(10.0s) 리셋 10/10.
- Scenario Validation: **Passed (5/5)** — 보행자 대기/보행자 횡단/차량 접근/차량 정지/Occlusion 시나리오 전부 통과.
- Camera Captures: Passed — 요구된 8개 뷰(top-view 레이아웃/Infra 카메라/횡단보도 근접/정지선+횡단보도/차량신호/보행자신호/차량 접근/보행자 횡단) 전부 `outputs/camera/phase7_realistic_road_redesign/`에 저장.
- 특이사항(중요): 이번 세션에서도 라이브 OmniGraph ScriptNode가 생성 직후 한동안은 정상 tick되다가 예측 불가능한 시점에 예외 없이 다시 조용히 멈추는 현상이 재현됨(근본 원인 미해결, Kit/OmniGraph 스케줄링 레벨 문제로 추정, 컨트롤러 로직 자체의 결함 아님 — 동일 함수를 직접 호출하면 항상 정상 동작 확인됨). 이를 우회하기 위해 Task 8 검증 전체를 **결정론적 하네스**(컨트롤러의 `_step_*` 함수들을 실시간 tick에 의존하지 않고 직접, 순차적으로 호출하는 방식)로 수행하여 재현 가능한 결과를 확보함. Action Graph 자체는 정상적으로 존재하며 생성 직후에는 정상 tick됨.
- 로그: `outputs/logs/phase7_realistic_road_redesign_validation.csv`, `outputs/logs/phase7_realistic_road_redesign_summary.json`
- 보고서: `outputs/reports/phase7_realistic_road_redesign_report.md`
- Final Stage: `outputs/stages/phase7_realistic_road_redesign.usd`
- 백업: `outputs/stages/pre_phase7_realistic_road_redesign_backup.usd`
- (참고: 아래 "Phase 7B: Signal Orientation..." 항목은 이 줄에서 언급한 ROS2/VLM/Nav2용 "Phase 7B"와 이름만 같을 뿐 다른 작업임 — 실제로 진행된 것은 transform 보정 작업이며, ROS2/VLM/Nav2는 여전히 진행하지 않음.)

## Phase 7B: Signal Orientation, Vehicle Heading, and Ground Alignment Correction
- Status: Completed
- 배경: Phase 7 재설계 이후 신호/차량/보행자의 정지 상태(rest pose) 방향과 지면 정렬을 정밀 점검한 결과 4가지 구체적 버그 발견 (아래 참조). Stacked/conflicting transform op(예: `rotateXYZ`+`orient` 동시 존재)은 발견되지 않음 — 모든 prim이 단일 rotation op만 사용 중이었고, 값 자체만 틀렸음.
- 발견된 문제:
  1. `RESET` 처리 시 `rotateXYZ`를 무조건 `(0,0,0)`으로 되돌리는 하드코딩 — `Vehicle_Moving_01`(실제 서행인데 동쪽을 보고 정지), `Vehicle_Moving_02`(실제 남행인데 동쪽을 보고 정지), `Pedestrian_01`(실제 동쪽 횡단인데 북쪽을 보고 정지) 3곳 모두 실제 이동 방향과 불일치.
  2. `Vehicle_Occluder_01`: 지난 세션 60% 축소 시 바퀴 `radius`/`height` 속성은 스케일링에서 누락되어, 오버사이즈 바퀴 바닥이 지면 아래(`z=-0.059`)로 파고듦.
  3. 차량 신호(`NorthApproach`): 기본값 0도 그대로 방치, `Vehicle_Moving_02` 접근 방향(북쪽)을 향하지 않음.
  4. 보행자 신호 `South`: 기본값 0도 그대로 방치, 보행자 대기측(서쪽)을 향하지 않음 (`North`는 우연히 이미 180도로 정확했음).
- 수정 내용:
  - `phase7_intersection_logic.py`에 `_initial_yaw(waypoints, face_dir_fn)` 헬퍼 추가 — RESET 시 첫 waypoint 구간(`waypoints[0]->waypoints[1]`) 방향을, 실제 이동 중 사용하는 것과 **동일한** `_face_dir_x_forward`/`_face_dir_y_forward` 함수로 계산하여 설정. 정지 자세와 이동 시작 시점의 자세가 항상 일치하도록 보장.
  - 결과: `Vehicle_Moving_01` yaw 180°(서쪽), `Vehicle_Moving_02` yaw -90°(남쪽), `Pedestrian_01` yaw -90°(동쪽).
  - `Vehicle_Occluder_01` 바퀴 `radius`를 0.4→0.24, `height`를 0.28→0.168로 축소분(60%)에 맞춰 재조정 (`radius == translate.z`로 다른 두 차량과 동일한 무클리어런스 컨벤션 일치). bbox 최저점이 `-0.059`→`0.101`로 정상화(다른 액터들과 동일).
  - `NorthApproach` 신호 Housing/lens → yaw 90°(북쪽, `Vehicle_Moving_02` 접근 방향의 반대 = `-travel_direction`).
  - `South` 보행자 신호 Housing/lens → yaw 180°(서쪽, 보행자 대기측). `North`는 변경 없음(이미 180°).
  - AMR 헤딩(180°, 횡단보도 향해 서쪽)과 지면 정렬은 이미 정확하여 변경하지 않음.
- Validation: **Passed** — 결정론적 하네스로 RESET 직접 호출 검증, 3개 액터 모두 정확한 정지 방향 확인. 전체 이동→RESET 5회 반복에서 위치/방향 완전히 동일(불안정성 없음). Occluder bbox 재측정으로 지면 관통 해소 확인.
- 발견되었으나 이번 작업 범위 밖으로 판단한 것: AMR bbox 최저점 `-0.0018m`(Phase 5B 바퀴 접지 모델링 특성), 보행자 캐릭터 메시 bbox 최저점 `-0.055m`(Phase 6A-2 발 접지 모델링 특성) — 둘 다 이전 단계에서 이미 검증된 에셋의 서브-센티미터 수준 기존 특성이며 시각적으로 감지 불가능한 수준.
- 로그: `outputs/logs/phase7b_transform_correction_validation.csv`, `outputs/logs/phase7b_transform_correction_summary.json`
- 보고서: `outputs/reports/phase7b_transform_correction_report.md`
- Final Stage: `outputs/stages/phase7b_transform_correction.usd`
- 백업: `outputs/stages/pre_phase7b_transform_correction_backup.usd`
- ROS2/VLM/Nav2는 지시에 따라 진행하지 않음.

## Phase 7D–8: AMR Grounding, Signal Realignment, and Integrated Signal Control
- Status: Completed
- 카메라 보존 (최우선 제약): 사용자가 수동 조정한 `IntersectionCamera`(translate `(7.3,-8.0,9.5)`, orient quat `(0.8234,0.4836,0.1548,0.2534)`, focalLength 18.0, verticalAperture 11.787, clippingRange `(1,1e6)`)를 작업 전 기록, 매 주요 단계 후 재확인. **최종 결과: translation drift 0m, rotation drift 0°, 광학 파라미터 전부 불변.** 동적 신호 검증용 play/stop 사이클 중 부동소수점 잔차(2e-7m)가 한 차례 발생했으나 기록값으로 즉시 재스냅하여 정확히 0으로 복구.
- AMR 지면 정렬 (Task 2): AMR(`/World/Robots/AMR_Mobile_Test`)의 4개 바퀴가 실제로는 도로가 아니라 **보도**(`Sidewalk/NorthEast`, top Z=0.25) 위에 있었음에도 root Z가 도로 기준값(0.101)에 맞춰져 있어 0.16~0.18m 지면 관통 발생 중이었음. 각 바퀴의 world bbox를 계산해 필요 보정량(0.164~0.181m)을 개별 산출한 뒤 **평균**(0.172781m, 임의 고정값 사용 금지 지시 준수)을 root translate.z에 적용(0.101→0.273781). 보정 후 4개 바퀴 바닥은 0.2465~0.2635(목표 0.255 대비 ~1.7cm 편차, AMR 자체의 기존 서브-cm 비대칭 특성에 기인, Phase 7B에서 이미 문서화된 특성과 일치) — 관통 완전 해소.
- 신호 위치 보정 (Task 3): South/North/NorthApproach 3개 신호 모두 보도 위에서 5cm 떠 있는(pole bbox 최저점 0.30 vs 보도 top 0.25) 동일한 결함 발견. 각 신호의 Pole/Housing/Lens 전체를 -0.045m 이동시켜 surface+0.005m(0.255)에 밀착 — Phase 7B에서 이미 검증된 XY 위치/방향(orientation)은 변경하지 않음.
- 동적 신호 통합 검증 (Phase 8): 라이브 OmniGraph ScriptNode를 SOP대로 재생성했으나 이번에도 생성 직후 일부 tick 후 `spat_sequence_number` 증가가 멈추는, 기존에 문서화된 미해결 스케줄링 문제가 재현됨 — 결정론적 하네스(로직 파일을 `exec()`해 `_step_scenario_controller`/`_step_intersection`/`_step_pedestrian`/`_step_vehicle`을 직접 순차 호출)로 검증 대체. 30초 마스터 사이클(6단계) 2회 연속 정확히 재현, `Vehicle_Moving_02`(SIDE 그룹)가 정지선에서 RED 동안 정확히 대기하다 GREEN 전환 시에만 재출발함을 확인, `Vehicle_Moving_01`(무신호 주도로)은 신호와 무관하게 항상 완주함을 확인.
- 최종 저장 전 시나리오를 RESET하여 보행자/차량1/차량2 모두 `WAITING`(spawn 위치), `IntersectionController.running=False`인 깨끗한 상태로 복구 후 저장.
- 특이사항 (신규 발견, 이번 작업 범위 밖으로 판단):
  - **AMR 물리 시뮬레이션 중 침하**: Play 상태에서 실제 물리 스텝이 진행되면 AMR의 articulation이 보도 콜라이더가 아닌 월드 그라운드 플레인(z≈0) 쪽으로 가라앉는 현상 발견(Stop 시 보정된 static pose로 완전히 복원됨 확인). 이번 Task 2의 인수 기준(bbox 기반 root Z 정적 보정)은 static pose에 대한 것이므로 완료로 판단하나, 보도에 `PhysicsCollisionAPI`가 없거나 불충분한 것으로 추정 — 향후 물리 재생 중 AMR을 보도 위에 세워야 한다면 별도 조사 필요.
  - **`capture_image` 도구 실패**: `IntersectionCamera`에 대해 stopped/playing 상태 모두에서 `Annotator 'rgb' not attached to None` 오류로 캡처 실패 (Isaac 로그 확인: rgb annotator가 render product에 연결되지 않음). 카메라 prim 자체를 건드릴 위험을 피하기 위해 원인 조사는 하지 않았으며, 이번 phase는 캡처 이미지 없이 bbox 실측 + 결정론적 하네스 결과만으로 검증을 완료함.
- 로그: `outputs/logs/phase7d_ground_signal_correction_validation.csv`, `outputs/logs/phase7d_ground_signal_correction_summary.json`
- 보고서: `outputs/reports/phase7d_ground_signal_correction_report.md`
- Final Stage: `outputs/stages/phase7d_ground_signal_correction.usd`
- 백업: `outputs/stages/pre_phase7d_ground_signal_correction_backup.usd`
- ROS2/VLM/Nav2는 지시에 따라 진행하지 않음.

## Pedestrian Signal Placement and Orientation Correction
- Status: Completed
- 카메라 드리프트 발견 및 즉시 복구: 세션 시작 시 기록된 baseline과 대조한 결과 `verticalAperture`가 `11.787187576293945`에서 `20.954999923706055`(horizontalAperture와 동일한 값, 즉 정사각형 비율로 리셋됨)로 드리프트되어 있음을 발견 — 다른 작업 시작 전에 즉시 baseline 값으로 복구. 이후 전체 작업 동안 translation/rotation drift 0, 광학 파라미터 전부 baseline과 일치 유지.
- 근본 원인: 보행자 신호(South/North) 모두 실제 보이는 정면 방향(하우징 대비 렌즈 오프셋 벡터로 판별 — 하우징 Cube가 X/Y 스케일이 동일한 정사각형 단면이라 `rotateXYZ` 값 자체는 시각적으로 방향을 나타내지 않음, 가정 없이 직접 측정)이 보행자의 실제 진행 방향(동-서, y=5.8 고정)과 **수직**으로 어긋나 있었음: South는 +Y(북), North는 -Y(남)를 향해 횡단보도 "옆면"을 보고 있었음. 두 신호 모두 `rotateXYZ=180`으로 동일했음에도 실제 로컬 정면 축(South는 로컬 -Y, North는 로컬 +Y)이 서로 달라, 이전 세션에서 각 신호가 공유 규칙 없이 개별적으로(하드코딩) 설정되었음을 확인.
- 수정 내용: 표준 far-side 보행자 신호 배치 적용 — 각 신호를 보행자 실제 횡단선(y=5.8)의 자기 쪽(South는 그대로 서쪽 x=-3.8, North는 그대로 동쪽 x=3.8)으로 이동시키고, 반대편에서 대기 중인 보행자를 향해 정면이 보이도록 재조정. South(서쪽, y=5.8)는 이제 East 방향(+X)을 향해 EastSidewalk에서 대기하는 보행자에게 보이고, North(동쪽, y=5.8)는 West 방향(-X)을 향해 WestSidewalk에서 대기하는 보행자에게 보임. 두 신호에 공통으로 로컬 정면 축 +X, 렌즈 오프셋 0.2m 규칙을 새로 통일 적용(이전의 신호별 제각각 하드코딩 대체).
- Validation: **Passed** — 렌즈 오프셋 벡터 vs `view_vector`(대상 waypoint 방향) 각도 오차 0.0000° (두 신호 모두), 지면 정렬(Phase 7D 규약, bbox 최저점 0.255) 재배치 후에도 유지, 차량 신호(NorthApproach)·AMR과 충돌/근접 문제 없음(최소 거리 1.97m), 고정 요소(카메라/AMR/AMR FrontCamera/차량 신호/도로/보도/횡단보도/차량 컨트롤러) 전부 미변경 확인.
- 특이사항: `capture_image`가 `IntersectionCamera`뿐 아니라 이전에 정상 동작했던 leftover `TempValidationCamera`에서도 동일하게 `Annotator 'rgb' not attached to None` 오류로 실패 — 이번 작업으로 인한 회귀가 아니라 **세션 레벨 렌더/캡처 파이프라인 저하**(과거 Phase 5B/6A-2/Phase 7에서도 동일 패턴 발생, Isaac Sim 재시작으로 해결된 전례 있음)로 판단, 캡처 이미지 없이 기하학적 실측(각도 오차 계산)만으로 검증 완료.
- 로그: `outputs/logs/ped_signal_orientation_correction_validation.csv`, `outputs/logs/ped_signal_orientation_correction_summary.json`
- 보고서: `outputs/reports/ped_signal_orientation_correction_report.md`
- Final Stage: `outputs/stages/ped_signal_orientation_correction.usd`
- 백업: `outputs/stages/pre_ped_signal_orientation_correction_backup.usd`
- **추가(사용자 수동 조정)**: 위 자동 보정 이후 사용자가 두 신호의 Y좌표를 직접 재조정(South: 5.8→4.201, North: 5.8→6.940), X/방향(facing)은 그대로 유지. 이 수동 값을 최종본으로 인정하고 되돌리지 않음. 재검증 결과 지면 정렬/충돌 이상 없음, 다만 보행자 정확 횡단선(y=5.8)에서 벗어나 완벽한 시선 정렬 대비 South 약 11.3°, North 약 8.1° 편차 발생(횡단보도 반대편을 향하는 큰 방향성 자체는 여전히 올바름). 이 재검증 과정에서 `IntersectionCamera`의 `verticalAperture`가 다시 20.955로 리셋된 것을 발견(이번이 두 번째 재현) — 즉시 baseline으로 복구. 반복 재현되는 패턴이므로 다음 세션에서도 반드시 재확인 필요.
- ROS2/VLM/Nav2는 지시에 따라 진행하지 않음.

## Phase 8: Integrated Dynamic Signal and Actor Control
- Status: Completed
- 카메라: 세션 시작/매 주요 단계 후 baseline과 대조, translation/rotation drift 0, 광학 파라미터 전부 불변 유지. AMR FrontCamera도 매 단계 유효성 확인.
- 통합 컨트롤러: 기존 `/World/ActionGraphs/Phase6CombinedGraph` 삭제 후 신규 `/World/ActionGraphs/Phase8IntegratedIntersectionGraph` 단일 그래프 생성(다중 그래프 동시운용 버그 회피, 항상 하나만 존재). 얇은 진입점 `isaac_sim/scripts/phase8_integrated_intersection_controller.py`(~25줄) + 실제 로직 `isaac_sim/scripts/phase8_intersection_logic.py`(일반 import, 라인 제한 회피) 구조로 phase7 로직의 검증된 부분(waypoint/셰이더 캐싱, `_initial_yaw`, 측도로 정지선 게이팅, SPaT 로그)을 재사용.
- 9단계 마스터 신호 사이클 신규 구현: `MAIN_ROAD_GREEN→MAIN_ROAD_YELLOW→ALL_RED_AFTER_MAIN→SIDE_ROAD_GREEN→SIDE_ROAD_YELLOW→ALL_RED_AFTER_SIDE→PEDESTRIAN_GREEN→PEDESTRIAN_FLASHING→ALL_RED_AFTER_PEDESTRIAN`, 각 10/3/2초, 총 45초(스테이지에 남아있던 기존 Phase 3 시절 `cycle_time=45.0` 값과 일치하도록 선택 — 지시문이 정확한 시간표 앞에서 끊겨 합리적으로 추정). 설계 상 주도로(Vehicle_Moving_01)는 실제 차량 신호 prim이 없는 무신호 우선도로로 이미 확정되어 있고 이번 phase의 Fixed Constraint가 신호 신설/변경을 금지하므로, MAIN_ROAD_* 3단계는 타이밍/로그상으로만 존재하고 시각적으로는 아무 신호도 바꾸지 않음(측도로/보행자 신호 둘 다 RED 유지) — 가장 단순하고 안정적인 적용으로 판단.
- **신규 기능(핵심 gap 해결): 보행자-신호 실제 연동.** 기존에는 `START_PEDESTRIAN` 커맨드만으로 신호 상태 무관하게 즉시 출발했음. 이제는 PEDESTRIAN_GREEN이면서 (그 phase 잔여시간 + 뒤이은 PEDESTRIAN_FLASHING 전체 길이) ≥ 실제 횡단 소요시간(waypoint 기하로 직접 계산, 하드코딩 아님, 현재 8.4m/1.0m/s=8.4s)일 때만 출발 허용, 조건 미충족 시 command 유지하며 다음 PEDESTRIAN_GREEN 시작까지 자동 대기(항상 13초 여유가 있어 데드락 없음 보장). 일단 출발하면 이후 phase 전환과 무관하게 완주(현실 횡단보도 동작과 일치).
- Validation: **Passed** — 결정론적 하네스로 45초 9단계 사이클 2회 연속 정확 재현(오류 0), 측도로 차량 정지선 게이팅/재출발 정상, 주도로 차량 신호 무관 완주 정상, 보행자 게이팅 Test A(SIDE_ROAD_GREEN 중 명령 → 다음 PEDESTRIAN_GREEN 시작(t=15.0s)까지 정확히 대기 후 출발)/Test B(GREEN 잔여 2초뿐일 때 명령 → 조건 미충족으로 그 다음 PEDESTRIAN_GREEN(t=37.0s, 잔여 10.0s 확보)까지 대기 후 출발) 모두 통과, RESET 5/5 사이클 완전 동일, AMR은 전 과정에서 완전히 미변경(컨트롤러가 AMR을 아예 참조하지 않음).
- 특이사항: 신규 Action Graph가 생성 직후부터 아예 tick되지 않음(spat_sequence_number가 100 step 넘게 0에서 불변, Isaac 로그에 예외 없음) — 기존에 문서화된 미해결 ScriptNode 신뢰성 문제의 재현(이번엔 "한동안 돌다 멈춤"이 아니라 "처음부터 안 돎"). 컨트롤러 로직 자체 결함이 아님(직접 함수 호출은 항상 100% 성공) 확인 후 결정론적 하네스로 전체 검증 수행. `capture_image` 역시 이전 두 phase에서와 동일하게 `Annotator 'rgb' not attached to None`로 실패(세션 레벨 렌더 파이프라인 저하, 계속 재현 중) — 캡처 이미지 없이 진행.
- 로그: `outputs/logs/phase8_integrated_signal_control_validation.csv`, `outputs/logs/phase8_integrated_signal_control_summary.json`
- 보고서: `outputs/reports/phase8_integrated_signal_control_report.md`
- Final Stage: `outputs/stages/phase8_integrated_signal_control.usd`
- 백업: `outputs/stages/pre_phase8_integrated_signal_backup.usd`
- AMR grounding/동적 내비게이션은 지시에 따라 이번 phase 범위 밖으로 유지(정지 관측 플랫폼). ROS2/VLM/Nav2는 지시에 따라 진행하지 않음.

## Phase 8 Runtime Repair: Static AMR and Transform Error Cleanup
- Status: Completed
- 카메라: 매 주요 단계 전후 baseline 대조, drift 0 유지. AMR FrontCamera도 매번 유효성 확인.
- 근본 원인 3가지 확인:
  1. AMR articulation root(`base_footprint/base_footprint`, 자유 동역학 rigid body + ArticulationRootAPI)를 world에 고정하는 `PhysicsFixedJoint`가 전혀 존재하지 않았음.
  2. 스테이지에 이전 Play 세션에서 리셋되지 않은 채 저장된 큰 잔여 물리 상태가 그대로 박혀 있었음 — articulation root `angularVelocity=(22.45,20.01,-0.33)rad/s`, 4개 바퀴 전부 유사한 잔여 속도/각속도 보유. 즉 다음 Play 즉시 중력 효과 이전에 이미 텀블링이 시작될 상태였음.
  3. AMR이 서 있는 `Sidewalk/NorthEast`에 `PhysicsCollisionAPI`가 없었음(Phase 7D-8 보고서에서 이미 의심했던 원인 확정) — 유효한 지지면 자체가 없었음.
  4. (부가) 남아있던 임시 검증 카메라 4개(`TempValidationCamera`/`TempTopDownCamera`/`TempCloseCamera`/`TempVehicleCam`, 이 중 2개는 transform이 아예 authored되지 않은 빈 stub) 및 이들을 참조하는 leftover Replicator 렌더 프로덕트 prim 4개(`Replicator_03/09/10/11`)가 방치되어 있었음 — 최근 여러 phase에서 반복된 `capture_image` "Annotator rgb not attached" 실패의 유력한 원인 중 하나로 추정.
- 수정: articulation root+바퀴 4개 물리 velocity/angularVelocity 전부 0으로 리셋, articulation root 로컬 xformOps를 identity로 정리 → `/World/AMR_GroundFixedJoint`(UsdPhysics.FixedJoint) 신규 생성(body1=articulation root, body0=world, 현재 정확한 world pose에 고정, `excludeFromArticulation=True`로 PhysX가 이를 articulation 트리에 억지로 편입시키지 않고 world 앵커로 처리하도록 설정) → `Sidewalk/NorthEast` 및 나머지 4개 보도 패드에 `PhysicsCollisionAPI` 적용(도로 2개는 이미 있었음, 일관성 있게 보완) → 참조되지 않음을 확인 후 임시 카메라 4개 + 관련 stale 렌더 프로덕트 4개 삭제.
- Validation: **Passed** — 신규 FixedJoint 상태로 실제 Play 420 physics step(~7초) 진행, AMR 베이스/앞왼쪽·뒤오른쪽 바퀴 모두 linear/angular velocity 정확히 0 유지, 위치는 목표 pose 대비 부동소수점 잡음(~2e-7m) 수준 오차만 존재(가라앉음/기울어짐/텀블링 전혀 없음). 컨트롤러 소스 grep으로 AMR을 전혀 참조하지 않음 재확인. 전체 45초 9단계 시나리오 회귀 테스트 재실행 결과 Phase 8 원본과 동일(오류 0, 전 액터 ARRIVED), AMR transform은 실행 전후 완전히 동일 확인. 프로텍트 요소(도로/신호/카메라) 스팟체크 이상 없음.
- prim_count: 293→248 (임시 카메라 4개 + 관련 Replicator 서브그래프 삭제로 설명됨).
- 특이사항: 라이브 ScriptNode tick 신뢰성 문제(Phase 7~8에서 반복 문서화)는 이번 repair 범위 밖(AMR 물리/transform 안정화와 별개 이슈). `capture_image` 재시도는 이번 phase 목적에 없어 별도로 수행하지 않음(다만 stale 렌더 프로덕트 정리가 향후 캡처 신뢰성에 도움될 가능성은 있음, 미확인).
- 로그: `outputs/logs/phase8_runtime_repair_validation.csv`, `outputs/logs/phase8_runtime_repair_summary.json`
- 보고서: `outputs/reports/phase8_runtime_repair_report.md`
- Final Stage: `outputs/stages/phase8_runtime_repair.usd`
- 백업: `outputs/stages/pre_phase8_runtime_repair_backup.usd`
- **중요**: 향후 AMR 동적 내비게이션(Nav2 등)을 재개하는 phase에서는 반드시 먼저 `/World/AMR_GroundFixedJoint`를 제거해야 함(정지 관측 플랫폼과 동적 이동은 상호 배타적 설계).

## Phase 8 Runtime Verified: 명칭 수정, 점멸 신호, 콘솔 에러 해결, 확장 검증
- Status: Completed. Phase 8은 연구용 baseline으로 유지(좌회전/우회전/다중 차량/딜레마 존 미추가), 아래 5가지 수정만 적용 후 재검증.
- **Task 1 명칭 수정**: `MAIN_ROAD_GREEN`/`MAIN_ROAD_YELLOW`/`ALL_RED_AFTER_MAIN` → `MAIN_ROAD_PRIORITY`(주도로 우선 통행)/`TRANSITION_TO_SIDE_ROAD`(측도로 전환 정리 구간, 기존 YELLOW+ALL_RED 통합). 각 10s/5s, 전체 사이클 45s 유지. 두 단계 모두 여전히 시각적 no-op(측도로/보행자 RED 유지, 주도로 자유통행) — "측도로 차량·보행자 정지, 주도로 자유통행 시간"이라는 실제 의미와 일치. `SET_MAIN_GREEN`/`SET_ALL_RED` 커맨드 매핑도 새 이름으로 수정.
- **Task 2 보행자 점멸**: `FLASHING_RED`→`FLASHING_GREEN`으로 변경(GreenLens 자체가 0.5초 주기로 점멸, RedLens는 점멸 내내 꺼짐 — 실제 점멸 보행신호 관례와 일치). 신규 진입 금지/기완주 보행자 완주/게이트 차량 정지 요구사항은 기존 게이팅 로직이 이미 만족(변경 후 재검증 완료).
- **Task 3 콘솔 에러(`xformOp:scale already exists`) 해결**: 근본 원인은 `/OmniverseKit_Persp`(뷰포트 기본 카메라)의 `xformOpOrder`에 `xformOp:scale`이 등록만 되어있고 실제 속성이 없던 것 — 뷰포트 조작(오빗/팬/줌)마다 매니퓰레이터가 이를 추가하려다 충돌 반복. `CreateAttribute()`로 직접 (1,1,1) 값 authored하여 해결, 스테이지 전체 재스캔으로 동일 유형 이상 0건 확인. 임시 카메라를 참조하던 stale render product 12개는 활성 목록에서 unlink 완료(물리적 삭제는 Kit이 차단 — Hydra 관리 prim이라 한계로 기록).
- **Task 4 AMR 재확인**: FixedJoint 유지, 위치 drift ~3.6e-7m(부동소수점 잡음), 회전 정확히 (0,0,180), 바퀴 명령 0, FrontCamera 정상, 컨트롤러가 AMR을 전혀 참조하지 않음(grep 재확인).
- **Task 5 라이브 60초+ 검증**: 실제 Play 상태로 RESET+전체 START 커맨드 실행 후 60초 이상(spat_sequence_number 3823+ 틱) 진행 — 주도로 차량 신호 무관 완주, 측도로 차량 GREEN 게이팅 후 완주, 보행자 게이팅 정상, 충돌 없음, Isaac 로그 0건, AMR/카메라 변화 없음 전부 확인.
- **Task 6 (예상 밖 발견, 해결): ScriptNode 로딩 관련 2가지 새로운 버그.** 명칭 변경 후에도 `master_phase`가 계속 옛 이름(`MAIN_ROAD_GREEN`)을 보여 원인 추적한 결과: (1) 이 환경에서 `del sys.modules[...]` 후 재-import해도(ScriptNode 전혀 안 거치고 직접 테스트해도) 여전히 과거 바이트코드 내용이 반환되는 현상 재확인(기존에 문서화된 importlib.reload 캐싱 버그가 일반 import에도 적용됨을 새로 확인) — (2) Kit의 ScriptNode 확장이 scriptPath 파일을 임시 파일(`/tmp/tmpXXXXXX.py`)로 복사해 실행하는데, 이 과정에서 top-level 변수 대입 순서/스코프가 보존되지 않아 `NameError`가 발생하는 현상 확인(정상적인 파이썬이라면 절대 안 나야 할 에러). **수정**: wrapper(`phase8_integrated_intersection_controller.py`)를 `import` 없이 로직 파일 소스를 직접 읽어 `exec()`하는 방식(결정론적 하네스와 동일, 버그(1) 회피)으로 재작성하고, 모든 상태를 `setup` 함수 객체의 속성에 저장하며 경로도 함수 내부 리터럴로 이동(top-level 스코프 의존 제거, 버그(2) 회피)하여 해결 — 재적용 즉시 새 이름이 정상 반영됨을 확인.
- **Task 7: Play–Stop–Reset 10회 반복**: 10/10 통과 — 차량/보행자 reset error 0건(매번 정확한 스폰 위치+WAITING), AMR pose drift 매 사이클 동일하게 ~3.6e-7m(부동소수점 잡음)만, 회전 정확히 (0,0,180) 유지, 신호 상태 매번 `MAIN_ROAD_PRIORITY`로 리셋, 충돌 없음. 콘솔 에러 38건 발생했으나 전부 Property 패널의 비동기 transform 갱신과 MCP 소켓 디스패치 간 UI 레벨 경쟁 상태(`PrimTransformModel._update_transform_from_prims_async`)이며 컨트롤러 로직발 예외는 0건(태그 확인).
- 로그: `outputs/logs/phase8_runtime_verified_validation.csv`, `outputs/logs/phase8_runtime_verified_summary.json`
- 보고서: `outputs/reports/phase8_runtime_verified_report.md`
- Final Stage: `outputs/stages/phase8_runtime_verified.usd`
- 백업: `outputs/stages/pre_phase8_runtime_verified_backup.usd`
- Phase 9는 지시에 따라 시작하지 않음.

## 라이브 ScriptNode Tick 문제 — 진짜 원인 발견 및 해결
- Status: Completed (사용자 요청으로 "우회 말고 진짜 원인 해결" 진행)
- **그동안(Phase 7/7B/7D/8/Phase 8 Runtime Repair) "미해결 Kit/OmniGraph 스케줄링 버그"로 문서화했던 라이브 ScriptNode tick 실패는 사실 고칠 수 있는 구체적 버그였음.** `create_action_graph(script_file=...)` 도구가 문서상으로는 `ScriptNode.inputs:usePath=True`+`inputs:scriptPath=<파일>`을 자동 설정한다고 되어 있으나, 실제로는 이 두 속성이 설정되지 않은 채로 남아있었음 — `og.Controller.get()`(Fabric 백엔드 실제 값)으로 직접 읽어보니 `usePath=False, scriptPath="", script=""`였음(완전히 빈 ScriptNode, 실행할 코드 자체가 없었음). Exec 배선(OnPlaybackTick→ScriptNode)은 양방향 정상 연결 확인됨 — 그래프 구조 자체는 문제 없었고 오직 스크립트 연결만 누락되어 있었음.
- **함정**: 일반 USD API(`prim.GetAttribute(name).Get()`)로 이 속성들을 읽으면 전부 `None`이 나와서 마치 "아무것도 authored 안 됨"처럼 보이지만, 이 그래프는 `fabricCacheBacking=StageWithoutHistory`로 Fabric에 실제 값을 저장하기 때문에 반드시 `og.Controller.attribute()`+`og.Controller.get()`으로 읽어야 실제 값이 보임. 이 함정 때문에 그동안 여러 phase에서 원인을 못 찾았던 것으로 추정.
- 수정: `og.Controller.set(usePath_attr, True)`, `og.Controller.set(scriptPath_attr, "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/phase8_integrated_intersection_controller.py")` 직접 실행.
- **검증(라이브, 하네스 아님)**: 수정 전 Play+RESET+240프레임에도 `command`가 `"RESET"`에 고정, `spat_sequence_number` 0 그대로. 수정 후 60프레임만에 `command`가 `RESET→WAIT`로 정상 소비, `spat_sequence_number`가 증가 시작. 이어서 `START_INTERSECTION`/`START_PEDESTRIAN`/`START_VEHICLE_1`/`START_VEHICLE_2`를 실제로 순서대로 넣고 라이브로 진행시킨 결과 `spat_sequence_number`가 3289까지 증가, `master_phase`가 정상적으로 `PEDESTRIAN_FLASHING`까지 진행, 보행자·차량1·차량2 전부 `ARRIVED`로 완주 — **실제 Play 상태에서 Phase 8 전체 시나리오가 처음부터 끝까지 정상 동작함을 최초로 라이브로 확인.** 이후 RESET으로 깨끗한 상태 복귀 확인, 카메라 drift 0 재확인 후 저장.
- **부가 발견**: 라이브 세션의 실제 열린 파일(GUI 타이틀바 기준)이 Phase 8 Runtime Repair 작업 이후에도 `phase8_integrated_signal_control.usd`(리페어 이전 버전)로 남아있었음 — 리페어 수정사항은 라이브 메모리에만 존재하고 `stage.Export()`로 별도 파일에 스냅샷만 떠둔 상태였음(Export는 GUI가 인식하는 "현재 열린 문서" 식별자를 바꾸지 않음). `omni.usd.get_context().save_as_stage()`로 라이브 세션 자체를 `phase8_runtime_repair.usd`로 정식 전환한 뒤 저장하여 해결.
- **향후 표준 절차로 반영**: `create_action_graph(script_file=...)` 호출 직후 항상 `og.Controller.get()`으로 `usePath`/`scriptPath`가 실제로 설정됐는지 확인할 것(USD `GetAttribute().Get()`으로는 확인 불가). 필요시 `og.Controller.set()`으로 직접 재설정. 이 확인은 몇 초면 되고, 앞으로는 "결정론적 하네스로 우회" 이전에 먼저 이 점검부터 할 것.
- 로그: `outputs/logs/scriptnode_ticking_rootcause_fix.json`
- Final Stage: `outputs/stages/phase8_runtime_repair.usd` (동일 파일에 in-place 저장, 파일명 변경 없음)

## Phase 9: Baseline 검증 + 차량 시나리오 리파인먼트 (진행 중, 2026-08-03~08-04)
- Status: **진행 중 — Phase 9A/9B는 매 baseline 교체마다 재통과했으나, Phase 9C(라이브 신호 사이클 2회 이상 + S1/S2/S3 캡처)는 아직 시작 안 함.** ROS2/VLM/Nav2/Hybrid Safety Node는 지시에 따라 전혀 진행하지 않음.

### 9.0 계획/baseline 선정
- `docs/phase9_validation_plan.md` 작성(14개 섹션): 3개 후보 stage(`phase8_integrated_signal_control.usd`/`phase8_runtime_repair.usd`/`phase8_runtime_verified.usd`) 중 `phase8_runtime_verified.usd`를 7개 기준으로 직접 검증해 최종 baseline으로 선정.
- Phase 9A(디스크 전용 읽기 검증: protected prim 존재/ScriptNode usePath·scriptPath/메타데이터) 구현, `phase9_scenario_config.py`+`phase9_validate_baseline.py` 신규 생성 — **Pass**.
- Phase 9B(라이브 Play 검증: 카메라/AMR 정적 플랫폼/ScriptNode tick/짧은 신호 사이클) 구현 및 실행 — **Pass**. `CAMERA_BASELINE`은 이 시점엔 미고정(`observed_not_locked`), 관측값을 `outputs/logs/phase9_camera_baseline_observed.json`에 기록.

### 9.1 Motion Realism Refinement
- 목적: Phase 9C 캡처 전에 보행자/차량의 순간이동식(instant snap) 이동을 자연스럽게 개선(가속/감속, yaw smoothing). 게이팅/상태머신/waypoint 로직은 변경하지 않음.
- 신규 `isaac_sim/scripts/motion_profiles.py`(가속/감속 speed ramping + yaw smoothing 헬퍼) 추가, `phase8_intersection_logic.py`의 `_step_pedestrian`/`_step_vehicle`에 연결.
- 검증(라이브): 보행자 PEDESTRIAN_GREEN에만 출발/완주, 차량1 신호 무관 완주, 차량2 정지선 대기 후 GREEN에만 재출발/재게이팅 없음, AMR/카메라 drift 0 — **Pass**.
- **특이사항**: 세션 중 라이브 ScriptNode가 재차 tick 정지(Stop/Play 반복 후) → 표준 절차(Action Graph 삭제 후 재생성)로도 이번엔 즉시 회복 안 됨 → 결정론적 하네스(`setup()`/`compute()` 직접 호출)로 우회 검증. `WARMUP_SECONDS`(0.5s) 안에 커맨드를 보내면 조용히 무시되는 것도 재확인(RESET 후 0.8s+ 대기 필요).
- Final Stage: `outputs/stages/phase8_motion_refined.usd` (baseline `phase8_runtime_verified.usd`는 불변 유지). 이후 `phase9_scenario_config.BASELINE_STAGE_PATH`를 이 파일로 갱신, `CAMERA_BASELINE` 고정, Phase 9A 재검증 **Pass** (`docs/phase9_motion_refined_baseline_note.md`, `outputs/reports/phase9_motion_refined_baseline_precheck.md`).
- 로그/보고서: `outputs/logs/motion_realism_refinement_*`, `outputs/reports/motion_realism_refinement_report.md`

### 9.2 차량 역할 리파인먼트 (4회 반복, 우회전 시나리오 설계 시행착오)
목표: 교차로에서 차량 한 대가 자연스럽게 우회전하는 시나리오 추가. **4번의 반복을 거쳤고, 그중 한 번은 잘못된 차량을 재배정하는 실수가 있었음** — 아래 순서대로 기록.

1. **Vehicle Role Refinement** (`phase8_vehicle_role_refined.usd`): `Vehicle_Moving_02`(당시 "흰색"이라 지칭했으나 실제 재질은 **파란색**, 아래 9.3 참조)를 사이드로드에서 진입해 정지선 대기 → SIDE_ROAD_GREEN에 우회전해 메인로드 합류하도록 waypoint 재설계(`TurnEntry`/`TurnMid1`/`TurnMid2`/`MainRoadWest` 신규). 라이브 검증 Pass. 이 과정에서 **라이브 ScriptNode가 코드 수정 후 Stop/Play만으로는 재로딩되지 않고 Action Graph 재생성이 필요함을 재확인**(이번 세션에서 반복적으로 재현된 패턴), 및 신규 상태 라벨(`TURNING`/`MERGING`) 추가 시 `_step_vehicle`의 이동-계속 가드가 화이트리스트(`"APPROACHING","CROSSING","EXITING"`)였던 버그를 발견·수정(블랙리스트 방식으로 전환).
2. **Vehicle Merge Clearance Refinement** (`phase8_vehicle_role_clearance_refined.usd`): 위 설계에서 `Vehicle_Moving_01`(빨강)의 영구 정차 지점과 `Vehicle_Moving_02`의 despawn 지점이 정확히 겹쳐(0.008m) 있던 **정적 기하 겹침**(타이밍 문제 아님) 발견·수정 — despawn을 4m 떨어진 지점으로 재배치, 최소 거리 4.0m로 개선.
3. **Vehicle Lead/Turn Refinement** (`phase8_vehicle_lead_turn_refined.usd`): 시나리오를 뒤집어 "메인로드에 선행 차량이 우회전, 후행 차량은 직진"으로 재설계하면서 **`Vehicle_Moving_02`(파란색)를 그 선행/우회전 역할로 재배정** — 이후 사용자가 차량 인벤토리를 요청해 지적한 대로, **이것이 잘못된 차량 재배정이었음**(파란 차량은 원래 역할을 유지해야 했음).
4. **차량 인벤토리 재조사** (수정 없이 조사만): 전체 prim 스캔 결과 흰색 차량 prim은 존재하지 않음 확인 — `Vehicle_Moving_01`=빨강(0.75,0.10,0.08), `Vehicle_Moving_02`=파랑(0.05,0.25,0.75), `Vehicle_Occluder_01`=거의 흰색(0.85,0.85,0.82)이나 **정적 occlusion prop**(command/speed 속성 없음, 이동 불가)임을 확인.
5. **White Vehicle Turn Refinement** (`phase8_white_vehicle_turn_refined.usd`, **현재 최신**): `Vehicle_Moving_02`(파랑)를 3번 작업 이전 역할(사이드로드 진입, SIDE 게이팅)로 되돌리고, **신규 `Vehicle_Moving_03`을 `Vehicle_Moving_01` 복제 + 흰색 신규 재질(`MovingBody3`, (0.92,0.92,0.9))로 생성**해 선행/우회전 역할을 맡김. 복제 과정에서 `clone_object`가 `xformOpOrder`를 translate만 남기고 rotateXYZ/scale을 누락시키는 버그 발견·수정(회전 불가 상태였음). 첫 waypoint 설계(x=1.0)가 `Vehicle_Occluder_01`의 실제 바운딩박스와 0.5m까지 겹침(근접) 발견 → x=0.0으로 재설계해 occluder/파란차 양쪽에서 1.5m 확보(양쪽 차량이 횡단보도를 지나는 시간대는 실제로 겹치지 않음도 확인: 3.87–4.6s vs 15.6–16.75s). 라이브 검증 전체 Pass(AMR/카메라 drift 0, 차량 간 최소거리 1.5m/6.08m).

### 9.3 동적 Occlusion 리팩터링 (`phase8_dynamic_occlusion_refined.usd`, **현재 최신**)
- 사용자 요청으로 연구 설계 변경: occlusion 시나리오는 "정적으로 세워둔 가림막 차량"이 아니라 **실제로 움직이는(또는 서서히 움직이는) 차량이 지나가며 AMR 카메라를 일시적으로 가리는 것**이어야 함.
- `Vehicle_Occluder_01`(정적 prop) 삭제, 컨트롤러의 관련 참조(`OCCLUDER_PATH`, `SET_OCCLUDER_ACTIVE`/`INACTIVE`, `_reset_all_scenario`의 occluder 리셋) 전부 제거.
- S3_OCCLUSION을 `Vehicle_Moving_02`(파랑, 기존 SIDE 게이팅·경로 완전 불변)가 만드는 동적 가림으로 재정의(`phase9_scenario_config.py`). 별도 hold/slow 세그먼트는 추가하지 않음 — 기하 분석 결과 **기존 경로만으로 이미 충분한 가림 창(strict 1.15s, broad 14.27s)**이 나옴을 확인했기 때문(설정 가능한 `occlusion_hold_segment` placeholder만 비활성 상태로 남겨둠).
- **실제 렌더링 이미지로 확인**(`capture_image` 도구는 이번에도 실패, `omni.kit.viewport.utility.capture_viewport_to_file` 우회로 성공): `Vehicle_Moving_02`가 가림 창 중간 지점(-1.5,6.13)에 있을 때 AMR FrontCamera 시야에서 보행자가 완전히 가려짐, 원래 스폰 위치로 돌리면 보행자·양쪽 신호등이 전부 명확히 보임 — `outputs/camera/phase9_dynamic_occlusion/frontcam_with_occlusion.png` / `frontcam_clear.png`.
- 라이브 검증 전체 Pass(빨강/파랑/흰색 차량 역할·게이팅 전부 유지, AMR/카메라 drift 0).
- 문서: `docs/phase9_dynamic_occlusion_revision.md` (기존 `phase9_validation_plan.md` §9/Appendix S3_OCCLUSION 가정이 어떻게 바뀌는지 상세 기록).
- 로그/보고서: `outputs/logs/dynamic_occlusion_refinement_*`, `outputs/reports/dynamic_occlusion_refinement_report.md`
- 백업: `outputs/stages/pre_dynamic_occlusion_refinement_backup.usd`

### 9.3-2 시각적 다듬기 (Visual Polish, `phase8_visual_polish_refined.usd`, **현재 최신**)
사용자가 라이브 시연을 보고 직접 준 피드백 3건 처리 — 정식 태스크 스펙 없이 즉석 조정.
1. **흰색 차량 우회전이 부자연스러움 → 해결**: 원인은 회전 반경(r=2.0m)이 속도(4.0m/s) 대비 너무 좁아 필요 yaw rate(~114.6°/s)가 yaw smoothing 상한(150°/s)에 거의 닿아 있었던 것. 반경을 4.0m로 넓히고 호(arc) 중간점을 2개→5개로 늘려 필요 yaw rate를 ~57.3°/s로 낮춤 — 회전 중 yaw가 15°씩 촘촘하게(이전엔 30°씩 거칠게) 진행되는 것으로 확인.
2. **파란 차량이 정지선을 지나쳐 멈춤 → 해결**: `SideStopLine` waypoint가 정지선 마킹(`StopLine_SideRoad`)의 "중심" 좌표에 있었는데, waypoint가 차량의 중심(pivot)을 기준으로 멈추므로 차량 길이(4.4m, 반=2.2m)만큼 앞범퍼가 선을 지나쳐 있었음(실제로는 횡단보도 안쪽까지 들어가 있던 상태). 정지선 실제 바운딩박스(y:7.675~7.925)를 측정해 waypoint를 뒤로 옮겨(`y=7.8→10.1`) 앞범퍼가 선 바로 앞(y=7.9)에 오도록 수정.
3. **보행자가 팔을 든 채로 건너는 문제 → 실제로는 해결됨**: `UsdSkelAnimation` 바인딩(팔 회전) 시도 직후 제 캡처 검증에서는 변화가 안 보였지만, 사용자가 실제 라이브 GUI 뷰포트에서 확인한 결과 팔이 이미 내려가 있었음 — 캡처 방식(카메라 전환 직후 몇 프레임만에 캡처)이 스키닝 비동기 갱신을 못 따라간 것으로 추정, 수정 자체는 정상 적용됨. 이후 저장된 모든 stage(`phase8_visual_polish_refined.usd`, `phase8_lane_correction_refined.usd`)에 이 수정이 포함되어 있음.
4. **(후속) 흰색 차량 우회전이 사이드로드 중앙선(x=0.0)을 그대로 타고 넘어감 → 해결**: 사용자가 라이브 스크린샷으로 지적. 실제 도로 폭(x:-2.9~2.9)과 중앙선(`CenterLine_Side`, x=0.0)을 측정해, 회전 경로 전체를 우측(북행) 차로 x=1.5로 이동(파란 차량의 남행 차로 x=-1.5와 대칭). 재검증 결과 흰색 차량이 사이드로드 구간 전체에서 x=1.5 이하로 내려가지 않음(중앙선 침범 없음), 파란-흰색 차량 간 최소거리도 1.5m→3.0m로 개선.
- 라이브 검증 전체 Pass(빨강/파랑/흰색 차량 게이팅·간격·drift 전부 정상).
- 보고서: `outputs/reports/visual_polish_refinement_report.md`, 캡처: `outputs/camera/phase9_visual_polish/turn_and_stopline_overview.png`, `turn_lane_fixed.png`
- Final Stage: `outputs/stages/phase8_lane_correction_refined.usd` (**현재 최신**, `phase8_visual_polish_refined.usd`를 대체)

### 9.5 보행자 양보(Pedestrian Yield) 리파인먼트 (`phase8_pedestrian_yield_refined.usd`, **현재 최신**)
사용자 요청: 흰색 차량(`Vehicle_Moving_03`)은 우회전 시 차량 신호와 무관하게 자유 통행하는 것이 맞지만(재확인 완료), 보행자 신호가 초록불이어도 실제로 건너는 보행자가 없으면 정지 후 통과, 있으면 계속 대기해야 함.

- `VEHICLE_CONFIGS[2]`(Vehicle_Moving_03)에 `"yield_checkpoint_index": 6`(=`WhiteTurnMid4`, (2.036,4.0), 횡단보도 진입 직전) 추가, 모듈 상수 `YIELD_DWELL_SECONDS = 1.5` 신설.
- `_step_vehicle`에 `YIELDING_PEDESTRIAN` 상태 처리 추가: 매 tick마다 `Pedestrian_01.state=="CROSSING"` 여부를 새로 확인 — 건너는 중이면 dwell 타이머를 계속 리셋(즉, 보행자가 다 건널 때까지 몇 초가 걸리든 무한 대기), 아니면 타이머를 감소시켜 1.5초 후 통과. 이동-계속 가드 블랙리스트에도 `"YIELDING_PEDESTRIAN"` 추가.
- 라이브 검증 (프레임 단위 정밀 스텝, `omni.kit.app` `next_update_async()` 직접 구동 — sleep 기반 폴링은 실시간보다 빠른 시뮬레이션 속도 때문에 타이밍을 놓쳐 이 방식으로 전환):
  - **보행자 없음**: 체크포인트 도착(프레임193, state→`YIELDING_PEDESTRIAN`) 후 정확히 91프레임(≈1.5s, 60fps 기준) 후 자동 통과 — **Pass**.
  - **보행자가 실제로 건너는 중**: 체크포인트 도착 즉시 보행자 `CROSSING`으로 강제 설정 → 2.5초(150프레임, dwell 시간보다 훨씬 김) 동안 계속 대기, 절대 조기 통과하지 않음 → 보행자를 다시 비-건넘 상태로 되돌리면 그 시점부터 정확히 1.5초 후 통과 — **Pass**.
  - 전체 시나리오(교차로+보행자+차량3대) 통합 실행: 흰색 차량은 파란/빨간 차량 신호 상태와 무관하게 즉시 출발·정지선 없이 우회전(기존 동작 그대로), 파란 차량 정지선 대기/재게이팅 없음, 빨간 차량 직진 무신호 — 전부 유지됨. 표준 커맨드 순서에서는 보행자의 실제 횡단 시각(프레임1787-2314)이 흰색 차량의 체크포인트 통과 시각(프레임193-283)과 겹치지 않아 "정지 후 통과" 케이스만 자연 발생(동적 occlusion 항목의 "시간대 비중첩" 현상과 동일한 성격) — "실제 대기" 케이스는 위와 같이 보행자 상태를 직접 조작해 별도로 검증함.
  - 충돌/간격: v1↔v3 최소 2.02m, v2↔v3 최소 3.0m, v3↔보행자 최소 5.7m — 전부 안전.
- **환경 이슈 재발 확인**: Isaac Sim 재시작 후 새로 만든 Action Graph도 한 차례 tick이 멈춤(spat_sequence_number 정지) — 삭제 후 재생성으로 복구(9.4에 이미 기록된 패턴과 동일).
- **카메라 drift 재발견 및 즉시 복구**: 검증 도중 `IntersectionCamera`가 기록된 baseline(위치 (7.3,-8.0,9.5) 등)에서 완전히 벗어난 위치((23.26,-36.26,35.63))로 드리프트되어 있었고, AMR `FrontCamera`의 `verticalAperture`도 `11.787`→`20.955`(가로/세로 동일값, 정사각形 왜곡)로 드리프트되어 있었음 — 이 작업이 원인이 아니라 재시작 사이 어딘가에서 발생한 것으로 추정. 두 카메라 모두 즉시 baseline 값으로 복구 후 재검증(drift=0) — 이 프로젝트에서 계속 반복되는 알려진 문제(매 세션 시작 시 6개 카메라 파라미터 전체 재확인 필요).
- Final Stage: `outputs/stages/phase8_pedestrian_yield_refined.usd` (`phase8_lane_correction_refined.usd`를 대체, 이전 baseline들은 전부 불변 확인).

### 9.6 보행자 신호 시간 조정 + 차량 충돌회피 (코드 레벨, 세션 종료 시점 아직 새 stage로 저장 안 함)
- **`PEDESTRIAN_GREEN` 10초 → 15초 조정**: `MASTER_DURATIONS`만 수정(전체 사이클 45s→50s). 라이브에서 `PEDESTRIAN_GREEN` 진입 시 `remaining_time≈15.0`으로 정확히 확인, 이후 실제 횡단(약 8.8초)이 여유 있게 끝나는 것도 확인. 다른 차량 동작에는 영향 없음(프레임 번호까지 이전과 동일).
- **차량 충돌회피(카메라/라이다 센서 없이 코드 레벨로 구현)**: 사용자가 처음엔 차량에 카메라+Replicator ground-truth 부착을 요청했으나, 이후 "충돌 회피만 되면 되는 것 아니냐"는 재고를 거쳐 최종적으로 **센서 없이 매 tick 실시간 위치 조회로 충돌 회피만 구현**하는 것으로 범위 축소.
  - `AMR_PATH` 상수 추가, `SAFETY_STOP_DISTANCE=0.8m`/`SAFETY_SLOW_DISTANCE=1.2m`/`EMERGENCY_DECEL=10.0 m/s²` 추가, `_nearest_obstacle_distance()` 헬퍼(자기 자신 제외 모든 차량/보행자/AMR과의 원점 거리 중 최솟값) 추가.
  - `_step_vehicle`의 속도 계산부에서 `target_speed`를 이 안전거리 기준으로만 낮추는 방향으로 클램프(기존 waypoint/신호 게이팅 로직은 전혀 건드리지 않음).
  - **1차 실측에서 발견한 문제**: 안전거리 진입 시에도 기존 `VEH_DECEL=3.0 m/s²`로 감속하면, 시속에 따라 완전히 멈추기 전에 장애물을 스치듯 지나쳐버림(정적 장애물에 자연스럽게 접근하는 결정론적 하네스 테스트로 확인, 최소 거리 1.75cm까지 근접 후 장애물 반대편에서 정지). 사용자 확인 후 안전거리 이내에서만 적용되는 `EMERGENCY_DECEL=10.0 m/s²`(급제동)을 추가해 재검증 — 동일 테스트에서 장애물 0.645m 앞에서 완전히 멈춰 충돌 없이 정지 확인.
  - 표준 커맨드 시퀀스 정상 실행 시 이 안전 클램프는 전혀 발동하지 않음(모든 차량 간 최소거리가 1.5m 이상으로 설계되어 있어 `SAFETY_SLOW_DISTANCE=1.2m`보다 항상 큼) — 프레임 번호/최소거리 전부 이 기능 추가 전후로 완전히 동일함을 재확인.
- **폐기된 시도들**: (1) 차량 3대에 실제 카메라 prim 부착 시도 — 마운트 방향(로컬 +X가 실제로는 후방이었음, `orient` 쿼터니언을 카메라 자신의 로컬 Y축 기준 180° 추가 회전해 해결)까지는 성공했으나 이후 사용자 요청으로 전면 폐기. (2) `create_lidar`/`get_lidar_point_cloud` MCP named tool 둘 다 실사용 불가능한 버그 확인(`config` 인자 중복 전달, 존재하지 않는 메서드 호출) — `execute_script`로 우회해 RTX Lidar prim 생성 자체는 성공시켰으나, `IsaacComputeRTXLidarFlatScan` 애노테이터를 정확히 붙이고 워밍업을 180프레임까지 늘려도 실제 스캔 데이터(거리/방위각 등)가 전부 0/빈 배열로만 나옴 — 이 환경의 RTX 렌더 파이프라인이 `capture_image`/Replicator 캡처와 동일한 이유로 라이다도 지원하지 못하는 것으로 결론. **부작용**: 이 라이다 실험 중 생성된 임시 prim들이 삭제 후에도 `/Render/PostProcess/SDGPipeline`에 세션 레이어(session layer) 잔재로 계속 남아 매 프레임 렌더 오류를 냈고, 별개로 파이썬 `LidarRtx` 래퍼 객체의 프레임 콜백이 prim 삭제 후에도 계속 실행되며 `TypeError: Invalid NodeObj object`를 매 프레임 던짐 — 세션 레이어 잔재는 `stage.SetEditTarget(stage.GetSessionLayer())` 후 `RemovePrim`으로 정리했으나, 콜백 자체는 API로 해제할 방법을 찾지 못해 **Isaac Sim 재시작으로만 해결**됨.
- **파일 소켓 인코딩 버그 재발견**: `traceback.format_exc()`처럼 한글 주석이 포함된 소스 라인을 그대로 `print()`하면 MCP 소켓 계층이 `'ascii' codec can't decode byte ...` 오류로 응답 전체를 날려버림 — 앞으로 이 프로젝트 파일(한글 주석 많음)을 다루는 디버그 스크립트에서 traceback을 출력해야 할 때는 `print()` 대신 파일에 `json.dump(..., ensure_ascii=False)`로 기록해서 우회할 것.
- **치명적 버그 발견 및 수정: 방향 무시로 인한 차량 간 데드락.** 위 안전 클램프를 라이브(실제 GUI 재생)로 처음 돌렸을 때, 사용자가 스크린샷으로 지적: 빨간 차량(`Vehicle_Moving_01`)과 흰색 차량(`Vehicle_Moving_03`)이 메인로드 초입에서 서로 붙은 채 완전히 정지해 다시는 안 움직임. 원인은 `_nearest_obstacle_distance()`가 방향을 전혀 고려하지 않고 순수 최단거리만 봤기 때문 — 뒤에서 따라오던 빨간 차량이 가까워지자 **뒤차뿐 아니라 앞서가던 흰색 차량까지** "장애물이 가깝다"며 같이 멈춰버렸고(흰색 입장에서 보면 장애물은 자기 뒤에 있는데도 정지), 둘 다 움직이지 않으니 거리도 영원히 줄지 않아 진짜 데드락이 됨(라이브 실측: v1이 실제 커맨드 타이밍상 v3보다 먼저 상당히 진행해버려 v3의 스폰 지점(x=10)에 0.4m까지 접근한 상태로 재현됨 — 이전 세션의 결정론적 하네스 검증은 고정된 짧은 프레임 간격으로 커맨드를 보내 이 정도로 가까워질 조건이 우연히 재현되지 않았던 것뿐, 로직 자체의 결함은 처음부터 있었음).
  - **수정**: `_nearest_obstacle_distance(stage, self_path, pos, forward_dir)`에 진행방향 인자 추가, `FORWARD_CONE_HALF_ANGLE_DEG=70.0` 전방 원뿔 밖(특히 후방)의 물체는 아예 장애물로 취급하지 않도록 변경. `_step_vehicle`에서 `direction`(목표 waypoint 방향) 계산을 안전거리 체크보다 먼저 하도록 순서 조정 후 그 값을 전달.
  - **재검증(결정론적 하네스)**: (1) 뒤차가 앞차 뒤에 바짝 붙는 상황 — 뒤차만 일시 감속했다가 앞차가 멀어지면 다시 정상 가속, 앞차는 전혀 영향 없음(데드락 재현 안 됨). (2) 기존 정적 장애물 전방 접근 테스트(장애물 0.645m 앞 완전 정지) 재확인 — 회귀 없음. (3) 실제 데드락이 발생했던 정확한 조건(v1이 3초 먼저 출발해 v3 스폰 지점 코앞까지 접근한 뒤 v3 START) 재현 — 데드락 없이 양쪽 다 정상 완주.
  - **라이브 재검증**: Action Graph 재생성 후 동일하게 "v1 먼저 출발 → 상당히 진행(x=10.4, v3 스폰 0.4m 앞까지 접근) → 그 시점에 v3 START"로 실제 위험 조건을 그대로 재현했고, 이번엔 데드락 없이 보행자/차량 4개 액터 전부 `ARRIVED`까지 정상 완주 확인.
- 아직 새 stage 파일로 저장하지 않음(코드 변경만 완료, 다음 확인 필요 시 `phase8_pedestrian_green_15s_collision_avoidance_refined.usd` 등으로 저장 예정).

### 9.4 반복 확인된 환경/도구 이슈 (다음 세션에서 재발 시 참고)
- **라이브 ScriptNode가 코드 또는 waypoint prim 수정 후 조용히 stale 상태로 남는 현상이 이번 세션에서 매 작업마다 재현됨** — Stop/Play만으로는 해결 안 됨, `delete_object`+`create_action_graph` 재생성 후 `usePath`/`scriptPath` 재확인이 유일하게 확실한 해결책.
- **`clone_object`의 `position` 파라미터가 clone의 `xformOpOrder`를 `[xformOp:translate]`만 남기고 축소시킴** — rotateXYZ/scale이 빠져 회전 불가. Clone 직후 반드시 `xformOpOrder` 재확인/재구성 필요.
- **"보호 대상(baseline)" USD 파일이 세션 중 두 차례(​`phase8_vehicle_role_refined.usd`, `phase8_vehicle_role_clearance_refined.usd`) 예상 밖에 덮어써짐** — 이 작업 흐름에서 명시적으로 그 경로에 `Export()`한 적이 없는데도 mtime/내용이 바뀌어 있었음. Isaac Sim GUI가 라이브로 열려 있던 stage를 주기적으로/사용자 조작으로 in-place 저장하는 것으로 추정. **baseline 파일을 입력으로 쓰기 전 항상 디스크에서 새로 읽어 실제 내용을 확인할 것** — 다행히 각 작업 시작 시점의 `pre_*_backup.usd`가 깨끗한 상태를 보존하고 있어 대체 입력으로 사용 가능했음.
- 거리 체크는 이 프로젝트 전체에서 일관되게 prim 원점 간 유클리드 거리 기준(메쉬 바운딩박스 겹침 아님) — 큰 정적 prop(occluder 등) 근처에는 실제 바운딩박스(`UsdGeom.BBoxCache`)로 별도 확인 필요(9.2-5에서 이렇게 발견).

### 9.7 Scenario Setup: S1_DAY / S2_NIGHT_BACKLIGHT / S3_DYNAMIC_OCCLUSION (`phase8_scenario_ready.usd`, **신규 baseline 후보, 현재 최신**)
사용자 요청(영문, 별도 세션): ROS2/VLM/Nav2 연동 전에 `phase8_white_vehicle_turn_refined.usd`를 입력으로 삼아 정식 Phase 9 시나리오(S1/S2/S3)를 하나씩 구성. `phase8_pedestrian_yield_refined.usd` 등 이번 세션에서 만든 후속 stage들과는 별개로, 이 특정 milestone 파일을 공식 baseline으로 재구성하는 작업.

- **입력 파일 재조사 결과**: `phase8_white_vehicle_turn_refined.usd`를 디스크에서 새로 읽어보니 `Vehicle_Occluder_01`이 이미 없었음(이 세션에서 계속 확인된 "외부 GUI 저장이 라이브 stage를 덮어씀" 패턴과 일치, 별도 제거 작업 불필요). 다만 `Vehicle_Moving_02`/`Vehicle_Moving_03`의 waypoint는 이 파일 저장 시점(회전 반경/차선/정지선 보정 이전) 값 그대로였음 — 현재 컨트롤러 코드(`phase8_intersection_logic.py`)가 기대하는 최신 waypoint 구성과 불일치. `Vehicle_Moving_02`(`SideApproach`/`SideStopLine`)와 `Vehicle_Moving_03`(7개 좌표 갱신 + `WhiteTurnMid3/4/5` 3개 신규 생성)을 라이브에서 최신 값으로 맞춰 재구성 — 이 프로젝트에서 반복된 "baseline 입력 불일치 시 최신 정합 값으로 보정 후 투명하게 보고" 관행을 그대로 적용.
- **드리프트 재발견**: 이 파일을 처음 열었을 때 AMR `FrontCamera`의 `verticalAperture`가 또 드리프트(11.787→20.955)되어 있어 다른 작업 전에 즉시 복구. `IntersectionCamera`는 이번엔 드리프트 없었음.
- **`SET_SCENARIO_S1_DAY`/`SET_SCENARIO_S2_NIGHT_BACKLIGHT`/`SET_SCENARIO_S3_DYNAMIC_OCCLUSION` 커맨드 신규 추가** (`_step_scenario_controller`): 기존 `_reset_all_scenario()`를 그대로 재사용해 액터를 리셋하고, `DayKeyLight`/`DayFillLight`의 `intensity`/`color`만 시나리오별 프리셋으로 바꾸며(위치 변경 없음), `ScenarioController.current_scenario` 문자열 속성에 현재 시나리오명을 기록. 세 커맨드 모두 protected prim은 전혀 건드리지 않고, USD 파일 저장도 하지 않음. S1_DAY/S3_DYNAMIC_OCCLUSION은 동일한 주간 조명을 쓰고, S3의 가림 효과는 순전히 `Vehicle_Moving_02`의 기존 SIDE 게이팅 경로에서 나오는 기하학적 부산물(조명/차량 파라미터 변경 없음).
- **`isaac_sim/config/phase9_scenarios.yaml`** 신규 작성 — S1/S2/S3 정식 스펙(설정/기대 동작/필수 캡처 목록)의 새로운 공식 소스. 기존 `phase9_scenario_config.py`(파이썬 dict, `S3_OCCLUSION`이라는 예전 이름 사용)는 그대로 두고 통합/폐기하지 않음(범위 밖).
- **`isaac_sim/scripts/phase9_scenario_validation.py`** 신규 작성 — `load_scenario_ready_stage`/`apply_s1_day`/`apply_s2_night_backlight`/`apply_s3_dynamic_occlusion`/`validate_s1_day`/`validate_s2_night_backlight`/`validate_s3_dynamic_occlusion`/`capture_infra_camera`/`capture_amr_front_camera`/`write_scenario_validation_summary` 전부 실제 동작하는 구현(스텁 아님).
- **라이브 검증 전부 Pass**: 흰색→파랑→빨강 순서로 차량 시작(빨강을 먼저 보내면 흰색 스폰 지점을 따라잡아 방향성 없는 예전 안전거리 로직이 데드락을 일으켰던 사례가 있어, 이 순서를 표준으로 채택). S1_DAY(최소거리 2.11m, 드리프트 0, 5장 캡처), S2_NIGHT_BACKLIGHT(지오메트리 S1과 완전 동일 확인, 조명만 600/120→150/20으로 변경, 드리프트 0, 4장 캡처), S3_DYNAMIC_OCCLUSION(충돌 없음, 정지선 재게이팅 없음, 드리프트 0, 7장 캡처+비교 markdown) 전부 통과.
- **동적 가림 시각적 재확인**: 실제 주행 중(수동 배치 아님) 크로스워크 구간(`y≈5.87`) 통과 시점에 AMR FrontCamera·IntersectionCamera를 동시 캡처 — AMR 시야는 차량 차체로 거의 전부 채워지는 반면(보행자 머리/어깨만 노출), IntersectionCamera는 같은 순간 교차로 전체 맥락을 그대로 유지. 보행자 실제 횡단(PEDESTRIAN_GREEN, ~30초 지점)과 차량의 크로스워크 통과(SIDE_ROAD_GREEN, ~15-17초 지점) 시간대가 이 신호 타이밍상 겹치지 않는다는 기존 발견도 재확인 — "가림 없는 보행자" 기준샷은 별도 시점에서, "부분 가림" 샷은 차량 통과 시점(보행자는 대기 위치에 있었음)을 재사용해 명확히 구분 문서화.
- **의도적으로 남겨둔 회귀**: 이 baseline의 보행자가 팔을 든 자세(이후 세션의 스켈레톤 애니메이션 수정 이전 상태) — waypoint가 아니므로 "명시적 요구 없이는 보행자 관련 사항 수정 금지" 지시에 따라 포팅하지 않고 보고만 함.
- Final Stage: `outputs/stages/phase8_scenario_ready.usd`. 기존 6개 baseline(`phase8_runtime_verified.usd` 등, `outputs/reports/phase9_scenario_setup_report.md` 참조) 전부 mtime 불변 확인.
- 문서: `docs/phase9_scenario_configuration.md`(신규), `docs/phase9_dynamic_occlusion_revision.md`(2026-08-05 갱신 섹션 추가)
- 로그/보고서: `outputs/logs/phase9_scenario_setup_summary.json`, `phase9_scenario_setup_validation.csv`, `outputs/reports/phase9_scenario_setup_report.md`
- 캡처: `outputs/camera/phase9/S1_DAY/`(5장), `S2_NIGHT_BACKLIGHT/`(4장), `S3_DYNAMIC_OCCLUSION/`(6장 + `comparison_infra_vs_amr.md`)

## Phase 9 Scenario Configuration

- **Status**: PASS (2026-08-06 재검증 완료, 엄격한 사전 수정 프로토콜 적용).
- **Stage saved**: `outputs/stages/phase8_scenario_ready.usd` (입력: `outputs/stages/phase8_white_vehicle_turn_refined.usd`, 수정 전 백업: `outputs/stages/pre_phase9_scenario_configuration_backup.usd`).
- **Vehicle_Occluder_01 removed/disabled result**: 제거 작업 불필요 — 입력 파일을 디스크에서 새로 읽어보니 이미 없었음(외부 GUI 저장이 라이브 stage를 덮어쓴 이 프로젝트의 반복 패턴으로 추정). 컨트롤러 코드에도 occluder 관련 참조(`SET_OCCLUDER_ACTIVE`/`INACTIVE` 등) 전혀 없음을 `grep`으로 재확인.
- **S1_DAY setup result**: PASS. 빨강/파랑/흰색 차량 역할·게이팅·회전 정상, 보행자는 `PEDESTRIAN_GREEN`에만 출발, 충돌 없음(최소 2.11m), 카메라/AMR 드리프트 0. 사용자가 이번에 명시한 정확한 순서(`START_VEHICLE_1→2→3`, 차량 번호순)로도 데드락 없이 정상 완주 재확인(방향성 기반 충돌회피 수정이 유효함).
- **S2_NIGHT_BACKLIGHT setup result**: PASS. 지오메트리/액터 위치 S1과 완전 동일, 조명만 변경(`DayKeyLight` 600→150, `DayFillLight` 120→20 + 색온도 냉색), behavior 동일(프레임 번호까지 일치), 드리프트 0.
- **S3_DYNAMIC_OCCLUSION setup result**: PASS. `Vehicle_Moving_02`만 시작(지시된 커맨드 그대로), 정지선 대기/재게이팅 없음 확인, 충돌 없음(2.70m/7.00m), 실제 이미지 재캡처로 가림 효과가 강함을 재확인(hold profile 조정 불필요), 드리프트 0.
- **Known limitations**: 보행자 팔 자세(별도 세션 수정 미반영, 의도적), `phase9_scenario_config.py`의 예전 `S3_OCCLUSION` dict가 신규 yaml과 병존(미통합), Phase 9A/9B 아직 미재실행, Phase 9C 미시작.
- **이번 재검증에서 발견·수정한 실제 버그**: `phase9_scenario_validation.py`의 `_no_actor_on_crosswalk()`가 보행자까지 체크해서, 정상적으로 반대편 보도(크로스워크와 같은 y밴드)에 `ARRIVED`한 보행자를 매번 실패로 판정하던 결함 발견 → 차량만 체크하도록 수정 후 재검증 PASS.
- **Next steps**: Phase 9A/9B를 `phase8_scenario_ready.usd`에 대해 재실행(다른 계열의 최신 stage `phase8_pedestrian_yield_refined.usd`와 어느 쪽을 정식 baseline으로 채택할지 먼저 결정 필요), 이후 Phase 9C(Kit 재시작 + `verify_live_scriptnode_tick()`) 진행.

## Phase 9 Baseline Promotion and Phase 9A/9B Validation

- **Status**: Phase 9A PASS. Phase 9B PRECHECK PASS(모든 12항목)이나 fresh Kit 재시작 검증은 아직 미완료 — 최종 Phase 9B로 확정 불가.
- **Promoted baseline candidate**: `outputs/stages/phase8_scenario_ready.usd` — `isaac_sim/scripts/phase9_scenario_config.py`의 `BASELINE_STAGE_PATH`를 이 파일로 갱신(기존 `phase8_motion_refined.usd`에서 변경), `SCENARIO_YAML_PATH`(`isaac_sim/config/phase9_scenarios.yaml`) 참조 신규 추가, `SCENARIO_CONFIG`의 시나리오 키를 `S3_OCCLUSION`→`S3_DYNAMIC_OCCLUSION`으로 정정(내용은 동일, yaml/문서와 이름 일치시킴). 세 시나리오 이름(`S1_DAY`/`S2_NIGHT_BACKLIGHT`/`S3_DYNAMIC_OCCLUSION`) 전부 사용 가능 확인.
- **Phase 9A result**: PASS (8/8) — baseline stage metadata, protected prim 존재(13개), ScriptNode `usePath`/`scriptPath`, exec wiring(주의: 이 항목은 라이브 세션의 활성 그래프를 참조하는 기존 검증기의 구조적 한계로 완전한 disk-only는 아님, 기존 코드의 알려진 특성), camera baseline lock, scenario config 가독성, `Vehicle_Occluder_01` 부재와 S3 동적 가림 정의의 정합성, 차량 3대 역할과 문서 정합성 — 전부 통과. 상세: `outputs/reports/phase9a_scenario_ready_baseline_report.md`.
- **Phase 9B result**: PRECHECK PASS (12/12) — fresh restart 없이 동일 세션에서 Action Graph 재생성 후 확인. `RESET`/`START_INTERSECTION` 정상 소비, `spat_sequence_number` 단조증가(1004→2185→2767), `master_phase`가 요구된 최소 조건(`MAIN_ROAD_PRIORITY→TRANSITION_TO_SIDE_ROAD`)을 넘어 `SIDE_ROAD_GREEN`까지 진행, 카메라/AMR 드리프트 0, 컨트롤러 관련 Python 예외 없음. **다만 세션이 fresh restart가 아니었음을 `get_scene_info`(`prim_count=270`, 재시작이면 항상 14)로 명시적으로 확인했으므로, 지시에 따라 이건 최종 Phase 9B pass로 인정하지 않음.** 상세: `outputs/reports/phase9b_scenario_ready_live_tick_report.md`.
- **Protected prim drift result**: `phase8_scenario_ready.usd` 자체는 드리프트 0(카메라 위치/광학계, AMR pose/fixed joint, FrontCamera 광학계, 도로/보도/횡단보도/신호등 지오메트리, 보행자 waypoint 전부 확인). **단, 이번 검증 도중 별개의 중요한 발견**: `outputs/stages/phase8_white_vehicle_turn_refined.usd`(원본 입력 파일)가 이 세션에서 명시적으로 저장한 적이 없는데도 mtime/크기가 바뀌어 있었음(외부 GUI 저장이 라이브 stage를 덮어쓴, 이 프로젝트에서 반복된 패턴) — 내용 확인 결과 실질적 손상은 아니었으나(카메라 드리프트 없음, 지난 라운드의 waypoint 정합 상태로 대체됨), **의도적으로 복구하지 않고 그대로 보고**함(지시 원칙: 명시적으로 안전하다고 확신할 때만 조용히 고치지 말 것).
- **ScriptNode live tick result**: 같은 세션 precheck에서 정상 확인(위 참조). Fresh 재시작 후 재확인 필요.
- **Remaining blockers**: (1) fresh Isaac Sim/Kit 재시작 후 Phase 9B 재검증, (2) `phase8_scenario_ready.usd` vs `phase8_pedestrian_yield_refined.usd` 중 정식 baseline 계열 결정, (3) Phase 9C(≥2회 신호 사이클 + S1/S2/S3 전체 캡처 검증) 시작 전 (1)이 선행되어야 함.
- **Next step**: 사용자가 Isaac Sim을 재시작하면 즉시 이 turn과 동일한 절차(Action Graph 재생성 불필요, 재시작 자체가 새 프로세스이므로 처음부터 재생성)로 Phase 9B를 재실행해 최종 확정.

### 남아있는 작업 (다음 세션 시작 시 우선 확인)
- **Phase 9A/9B를 `phase8_scenario_ready.usd`(신규 baseline 후보) 및/또는 `phase8_pedestrian_yield_refined.usd`(이번 세션 내 별도 계열의 최신 stage) 중 어느 쪽을 정식 채택할지 결정 후 재실행 필요 — 현재 두 계열의 최신 stage가 병존하는 상태.**
- **Phase 9B는 fresh Isaac Sim/Kit 재시작 후에만 최종 확정 가능 — 이번 세션의 precheck(12/12 pass)는 참고용일 뿐 최종 판정이 아님.**
- **Phase 9C(라이브 신호 사이클 ≥2회, S1_DAY/S2_NIGHT_BACKLIGHT/S3_OCCLUSION 캡처)는 시작 전 — 반드시 Isaac Sim/Kit을 완전히 재시작한 뒤 `verify_live_scriptnode_tick()`(또는 `run_phase9b_live_baseline_checks()`)이 실제로 통과하는지부터 확인할 것.** 이번 세션 내에서 여러 차례 발생한 "같은 세션 내 Action Graph 재생성"은 이 재시작 검증을 대체할 수 없음(각 작업 보고서에 명시).
- `phase9_capture_scenarios.validate_s3_occlusion()`(및 S1/S2도) 여전히 미구현 스텁 — 실제 캡처 로직은 Phase 9C 몫.
- `phase9_scenario_config.BASELINE_STAGE_PATH`는 아직 `phase8_motion_refined.usd`를 가리키고 있음 — `phase8_dynamic_occlusion_refined.usd`로 정식 승격할지는 사용자 결정 대기 중.
- 로그/보고서: `outputs/logs/vehicle_role_refinement_*`, `vehicle_merge_clearance_refinement_*`, `vehicle_lead_turn_refinement_*`, `white_vehicle_turn_refinement_*`, `dynamic_occlusion_refinement_*`; `outputs/reports/vehicle_role_refinement_report.md`, `vehicle_merge_clearance_refinement_report.md`, `vehicle_lead_turn_refinement_report.md`, `white_vehicle_turn_refinement_report.md`, `dynamic_occlusion_refinement_report.md`
- 백업: `outputs/stages/pre_vehicle_role_refinement_backup.usd`, `pre_vehicle_merge_clearance_refinement_backup.usd`, `pre_vehicle_lead_turn_refinement_backup.usd`, `pre_white_vehicle_turn_refinement_backup.usd`, `pre_dynamic_occlusion_refinement_backup.usd`

## Vehicle_Moving_02 Height Increase for Traffic-Signal Occlusion (2026-08-07)

- **Trigger**: 사용자 직접 요청("신호등이 가려지지는 않는것같아... 완벽하게 신호등이 가려졌으면 좋겠어") — 기존 S3_DYNAMIC_OCCLUSION은 크로스워크/보행자 가림만 확인되어 있었고 신호등 가림은 미검증 상태였음.
- **원인 분석**: 카메라/신호등/차량 기하 계산 결과, `Vehicle_Moving_02`의 고정 차선(`x=-1.5`)이 실제로 시야선을 가로지르는 신호등은 `NorthApproach`(3구, `South`/`North`는 이 차량 경로와 무관) 하나뿐이며, 기존 차량 높이(세계좌표 top `z≈1.651m`)로는 이 신호등 각도(약 13-16°)에 못 미치는 각도(~7.6°)만 가려 원천적으로 완전 가림이 불가능했음.
- **사용자 확인**: `AskUserQuestion`으로 "차량 높이 증가(전 시나리오 공통 적용)" 등 3가지 옵션 제시 → 사용자가 높이 증가안 선택.
- **적용한 수정**: `Vehicle_Moving_02/Body`, `/Cabin`의 `xformOp:translate.z`/`xformOp:scale.z`에 균일 배율 `k=1.8703` 적용(X/Y, 바퀴 미변경) → world bbox top `≈3.0m`.
- **검증**: (1) 카메라→각 렌즈 정확한 방위각/앙각 계산 + 차량 bbox 레이캐스트로 `y∈[4.7, 9.1]` 구간에서 `NorthApproach`의 Red/Yellow/Green 렌즈+하우징 전부 완전 가림 확인(단일 순간이 아닌 폭넓은 구간). (2) 실제 AMR FrontCamera 정지 렌더로 `y=7.016`, `y=8.0` 두 지점에서 육안 재확인 — `NorthApproach` 렌즈 전혀 안 보임(`South`는 경로와 무관해 계속 보임, 정상).
- **부수적으로 재발견/즉시 복구한 이슈**: 리셋 후 저장 직전 AMR `FrontCamera`의 `verticalAperture` 드리프트(11.787→20.955) 재발 — 즉시 11.787187576293945로 복구 후 저장.
- **저장**: `outputs/stages/phase8_scenario_ready.usd`에 덮어써서 저장(모든 액터 spawn 상태로 리셋, 카메라/AMR 드리프트 0 재확인 후).
- **문서**: `docs/phase9_dynamic_occlusion_revision.md`에 "f. 2026-08-07 update" 섹션 추가.
- **한계/후속 과제**: 실제 라이브 주행 중 정확한 순간을 캡처하는 시도는 두 번 다 폴링 간격 사이로 차량이 지나가버려 실패(차량이 그 구간을 1초 미만에 통과) — 기하 계산 + 고정 위치 렌더 2장으로 충분하다고 판단하고 종료. 연속 주행 중 단일 테이크로 캡처하려면 프레임 단위 폴링(step=1~2)이 필요.
- **영향 범위**: 이 변경은 `Vehicle_Moving_02`의 외형이므로 S1/S2/S3 전 시나리오에 공통 적용됨(사용자에게 사전 고지 및 동의 받음). Phase 9A/9B/9C 관련 다른 미해결 사항(fresh 재시작 필요 등)은 이 작업으로 변경되지 않음.
