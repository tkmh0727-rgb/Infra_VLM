# Infra-VLM Isaac Sim — 시스템 개요 (2026-09-07 정리)

> 프로젝트 내 마크다운 문서(README, SYSTEM_PROMPT, PHASE_PROGRESS, docs/*)를 종합해서
> 정리한 것. Notion 연결이 끊겨서 임시로 이 파일에 정리해둠 — 재연결되면 옮길 것.

## 1. 연구 목표 (README.md / SYSTEM_PROMPT.md / docs/architecture.md)

**한 줄 요약**: 로봇 자체 센서만으로는 파악할 수 없는 교차로 상황(사각지대, 신호 상태,
다가오는 보행자/차량)을, **교차로 인프라에 설치된 단일 카메라 + VLM**으로 이해해서
AMR의 횡단 안전성을 높이는 시스템.

**중요 설계 원칙**: VLM은 로봇을 직접 제어하지 않는다. VLM은 구조화된 `scene_context`
JSON만 생성하고, 최종 속도 명령은 **규칙 기반(rule-based)의 결정론적 `Hybrid
Decision / Safety Node`**가 만든다 (안전성·설명가능성·재현성 확보 목적).

### 전체 데이터 흐름 (설계 스펙)

```text
Isaac Sim 교차로 환경
        ↓
단일 인프라 카메라 (신호등/교차로 코너 폴에 고정 설치)
        ↓
교차로 이미지 → VLM 기반 장면 이해
        ↓
scene_context (robot_visible, crosswalk_occupied, pedestrians_present,
               approaching_vehicle, occlusion_present, scene_risk,
               recommended_action, ...)

SPaT(신호 상태/잔여시간) → spat_state (current_signal_phase, remaining_time,
                                        crossing_feasibility)

Nav2 → 명목상의 /cmd_vel_nav2

scene_context + spat_state + /cmd_vel_nav2 + /robot_state
        ↓
Hybrid Decision / Safety Node (결정론적 rule 기반)
        ↓
/safe_cmd_vel → AMR 구동
```

### ROS2 노드/토픽 설계 (docs/architecture.md, docs/topic_spec.md 기준)

| 노드 | 역할 |
|---|---|
| `infra_camera_node` | Isaac Sim 인프라 카메라 → `/infra_camera/image_raw` |
| `spat_simulator_node` | 신호 phase/잔여시간 → `/spat_state` |
| `vlm_scene_context_node` | 이미지 → `/scene_context` (JSON) |
| `nav2_cmd_source` | Nav2 명목 속도 → `/cmd_vel_nav2` |
| `hybrid_safety_node` | 위 세 입력 + `/robot_state` → `/safe_cmd_vel`, `/decision_log` |
| `experiment_logger_node` | 전체 로그 기록 |

**Hybrid Safety 판단 우선순위**: 정지 신호/UNKNOWN → 잔여 GREEN 시간 부족 →
crosswalk 점유/고위험 → 접근 차량/폐색 시 감속 → 그 외 Nav2 명령 그대로 통과.

**MVP 진행 순서(설계상)**: MVP1(더미 입력으로 Safety Node만 검증) → MVP2(Isaac Sim
카메라 브릿지) → MVP3(실제 VLM 연결) → MVP4(Nav2+AMR 실동작).

**→ 현재 상태: 이 ROS2/VLM/SPaT/Hybrid-Safety 파이프라인은 설계 문서만 존재하고
아직 코드로 구현되지 않았다.** PHASE_PROGRESS.md 전체에 걸쳐 "ROS2/VLM/Nav2는
지시에 따라 진행하지 않음"이 반복적으로 명시되어 있음 — 지금까지는 Isaac Sim
쪽 시나리오/환경 구축에만 집중해왔다.

---

## 2. Isaac Sim 시나리오 구축 이력 (PHASE_PROGRESS.md)

Phase 1~9로 진행된 **"AMR" 트랙** (URDF 기반 별도 로봇, `/World/Robots/AMR` 또는
`AMR_Mobile_Test`):

1. **Phase 1-2**: 물리 씬, 도로/보도/횡단보도 (처음엔 4-way 교차로)
2. **Phase 3**: 보행자 신호등 (South/North, 대각선 배치)
3. **Phase 4**: 인프라 카메라(`IntersectionCamera`) 생성·pose 확정·조명/재질 튜닝
4. **Phase 5/5B**: AMR URDF(CASSIS) import — **바퀴 구동 검증은 실패/보류** (강성
   position-hold drive + fixed joint로 정적 고정된 상태였음, free-base 안정성도
   실패)
5. **Phase 6A/6A-2**: 보행자 추가 (처음 primitive → Reallusion 계열 리얼리스틱
   캐릭터, 걷기 애니메이션은 스켈레톤 비호환으로 미해결)
6. **Phase 6B/6C**: 차량 + 폐색 차량(occluder) 추가, occlusion 시나리오 검증
7. **Phase 7**: 동적 신호(SPaT) 최초 시도 — **4-way 설계 자체를 폐기**하고 T자
   교차로(우선도로 + 사이드로드 + 횡단보도)로 전면 재설계
8. **Phase 7B/7D**: 정지 자세 방향 보정, 지면 정렬(AMR·신호등이 보도 위에 떠
   있거나 파묻히는 문제) 수정
9. **Phase 8/8 Runtime Repair/Verified**: 통합 신호 컨트롤러(9단계 45초 사이클:
   주도로/사이드로드/보행자 순환), AMR을 `/World/AMR_GroundFixedJoint`로 월드에
   완전히 고정(**정지 관측 플랫폼**으로 확정 — 동적 내비게이션은 이후 별도 phase)
10. **Phase 9**: 시나리오 설정 통합(S1_DAY/S2_NIGHT_BACKLIGHT/S3_DYNAMIC_OCCLUSION)

**최종 시나리오 구조** (`docs/phase9_scenario_configuration.md` 등):
- T자 교차로: 무신호 우선도로(동-서) + 신호 있는 사이드로드(북쪽 진입) + 사이드로드
  위 횡단보도
- 액터: 보행자 1명(동-서 횡단), 차량 2대(주도로 무신호 완주 / 사이드로드 정지선
  게이팅), occluder 차량 1대
- 컨트롤러: `isaac_sim/scripts/phase8_intersection_logic.py` (실제 로직) +
  `phase8_integrated_intersection_controller.py` (얇은 ScriptNode 진입점)
- AMR: 현재 물리적으로 월드에 고정된 정지 카메라 플랫폼 — Nav2 붙이려면 먼저
  `AMR_GroundFixedJoint` 제거 필요

---

## 3. Delivery Robot / SLAM / Nav2 트랙 (docs/isaacsim_delivery_robot_fastlio_mcp_handoff.md + 이번 세션)

Phase 1~9와 **별도로 진행된 실제 로봇 재현 트랙**. Phase1-9의 "AMR"과는 다른
로봇(`/World/Delivery_Robot`)이며, 실제 Delivery Robot 하드웨어의 ROS2 인터페이스를
그대로 재현하는 것이 목적:

```text
Ouster OS1 LiDAR → isaac_ouster_lio_bridge(ring/timestamp 복원, self-hit 필터)
  → FAST-LIO2(SLAM) → /odom, /cloud_registered, /Laser_map
    → tf_relay_isaacsim.py → Nav2 → /cmd_vel
      → Differential Controller → [L,R,L,R] → Articulation Controller → 4륜 구동
```

- `teleop_twist_keyboard` → `/cmd_vel` 수동 구동까지 확인됨
- FAST-LIO2 SLAM 맵 제작 완료(사용자가 별도로 map 생성)
- Nav2 5-터미널 실행 절차 확립 (`docs/2026-09-07_dero_test_nav2_operating_procedure.md` 참고)
- ZED2i 스테레오 카메라는 존재하지만 GPU 부하 때문에 현재 비활성화 상태

---

## 4. 두 트랙의 합류 (이번 세션)

원래 두 트랙은 별개의 USD 파일에서 진행되던 것으로 보이나, 이번 세션에서 다음과
같이 합쳐졌다:

- **`dero_in_vlm_scenario.usd`**: Phase 1-9 교차로 시나리오(신호등/보행자/도로/
  인도/나무 등)를 담고 있던 무거운 파일. Delivery Robot도 함께 들어있었으나,
  세션 내내 반복된 편집/재시작을 거치며 **RTX 렌더 파이프라인(Hydra)이 근본적으로
  고장나서 라이다 센서 데이터가 전혀 발행되지 않는 상태**가 됨 (그래프/노드 레벨은
  전부 정상으로 보이는데 `PostProcessDispatcher`가 절대 실행되지 않음 — 원인 특정
  실패, USD/OmniGraph 스크립팅으로 해결 불가 확인).
- **`dero_test_nav2.usd`**: 원래 벽/기둥/원뿔로 된 단순 SLAM 테스트 코스였던
  파일. 센서 파이프라인이 안정적으로 동작함이 확인되어, 여기에 `dero_in_vlm_
  scenario.usd`의 교차로 콘텐츠(Infrastructure/Environment/Scenario/ActionGraphs/
  Actors)를 그대로 복사해 넣고, 기존 테스트 코스는 삭제함.
- **현재 작업 파일은 `dero_test_nav2.usd`** — 교차로 시나리오(신호등 phase 전환,
  보행자 횡단 로직 포함) + 정상 동작하는 Delivery Robot(라이다/IMU/오도메트리/
  cmd_vel) + FAST-LIO2/Nav2 파이프라인이 한 파일 안에 공존.

---

## 5. 알려진 반복 이슈 (양쪽 트랙 공통)

| 이슈 | 내용 |
|---|---|
| **ScriptNode 조용한 정지** | Action Graph의 ScriptNode가 예외 없이 tick을 멈추는 현상이 Phase 6~9 전 구간에서 반복 발생. 원인 미해결(Kit/OmniGraph 스케줄링 레벨로 추정). 회피책: 결정론적 하네스(함수 직접 호출)로 검증하거나, Fabric 리셋(`usePath`/`scriptPath` 재설정, 이번 세션에 `reset_script_nodes.py`로 자동화)으로 복구. |
| **`capture_image` 실패** | 세션 전체에 걸쳐 `Annotator 'rgb' not attached to None` 류 오류로 지속 실패. 인프라 카메라의 실제 VLM 입력 이미지 캡처가 **한 번도 성공적으로 검증된 적 없음** — Infra-VLM 파이프라인 구현 시 반드시 먼저 해결해야 할 항목. |
| **카메라 pose/속성 drift** | `IntersectionCamera`의 `verticalAperture` 등이 세션 중 원인불명으로 리셋되는 현상 반복 확인 — 매 세션 baseline과 대조 필요. |
| **RTX 렌더 파이프라인 손상** | `dero_in_vlm_scenario.usd`에서 확인된, 위와 별개의 더 심각한 증상(SDG 전체가 안 돎). 오래 편집된 파일 특유의 문제로 추정. |
| **물리 접지 문제** | AMR/신호등이 보도(Sidewalk)가 아닌 도로 기준 Z값으로 배치되어 파묻히거나 뜨는 문제가 여러 phase에서 반복 발견·수정됨. |

---

## 6. 현재 갭 (설계 대비 미구현)

1. **VLM/SPaT/Hybrid Safety Node ROS2 파이프라인 자체가 아직 코드로 없음** — 지금까지는
   전부 Isaac Sim 씬/시나리오 구축이었고, `docs/architecture.md`에 정의된 MVP1(더미
   노드로 Safety Node 검증)조차 아직 시작 안 함.
2. **인프라 카메라 이미지 캡처가 한 번도 성공 못 함** (`capture_image` 고장) —
   MVP2(카메라 브릿지)의 전제 조건이 아직 안 갖춰짐.
3. **AMR(Phase1-9 트랙)과 Delivery Robot(SLAM 트랙)이 같은 로봇이 아님** — 어느
   쪽을 최종 "주인공" 로봇으로 쓸지, 혹은 둘을 어떻게 통합할지 정리 필요.
4. **AMR은 현재 월드에 고정된 정지 카메라 플랫폼** — Nav2로 실제 이동시키려면
   `/World/AMR_GroundFixedJoint` 제거부터 시작해야 함.
5. **`map↔base_link` TF 연결**이 예전 세션에서 끊긴 이력 있음 — Nav2 실동작
   검증 시 재확인 필요.
