# 실제 로봇 적용 인수인계: 인프라 카메라 + VLM 횡단 진입 판단

작성 2026-11-05. 실제 로봇 운용을 위해 새로 시작하는 세션이 처음 읽는 문서다.
시뮬레이션(Isaac Sim) 실험에서 정한 시스템 설계와 그 이유, 실제 장비로 옮길 때 바꿔야 할 것을 정리한다.
실험 설계 전체(연구 질문, 셀, 통계)는 `docs/experiment_design.md`, VLM 입력 설계 배경은 `docs/vlm_model_design.md`에 있다.
이 문서와 코드가 다르면 코드가 맞다. 확인 후 이 문서를 고친다.

## 1. 시스템 한 줄 요약

교차로에 설치한 인프라 카메라 영상과 신호 정보(SPaT)를 보고, 배송 로봇이 보행자 녹색 동안 횡단보도에 **진입해도 되는지**를
결정한다. 진입 후 주행(경로 추종, 장애물 회피, 횡단 중 양보)은 모든 방식이 같은 Nav2 스택을 쓴다.
연구 질문은 "VLM을 어디에 둘 것인가"이고 비교 방식은 다음과 같다.

| 방식 | 실행 이름 | VLM 위치 | 위험 판단 | 진입 규칙 |
|---|---|---|---|---|
| N | `N` | 없음 | 없음 (신호만) | SPaT 규칙 |
| G | `G` | 없음 | 정답 차량 정보 (시뮬 전용) | SPaT 규칙 |
| M2+ | `M2P` | 없음 | Grounding DINO Tiny 검출 + 지면 투영 + 추적 + 점유 예측 | SPaT 규칙 |
| M4 | `M4` | 판단자 | VLM이 영상 + SPaT를 보고 GO/WAIT 제안 | Safety Shield가 SPaT·신선도 재검사 |
| M6 | `M6` | 인식기 | VLM이 SPaT 없이 HAZARD/CLEAR/UNKNOWN 보고 | SPaT 규칙 (판단은 규칙이 함) |

실제 현장에서 G는 쓸 수 없다(정답 차량 정보가 없음). 실제 주행 비교 대상은 M2+, M6(필요 시 M4)이다.

## 2. 구성 요소와 데이터 흐름

```
[인프라 카메라] --/infra/camera/image--> [인식 노드: infra_detector_node(M2+) 또는 vlm_decision_node(M4/M6)]
                                              |  ^ HTTP              |
[신호 정보 SPaT] --/infra/spat---------------+  [GPU 서버: llama-server :8080 (VLM), det_server :8090 (검출기)]
                                              |
[로봇 FAST-LIO] --TF map->base_footprint------+--> 위험 정보 /infra/{det,vlm}/hazard 또는 판단 /infra/vlm/decision
                                                          |
                                         [crossing_manager.py] --Nav2 목표/취소--> [Nav2] --/cmd_vel--> 로봇
                                              ^ /crossing_signal/state (로봇 카메라 보행자 신호 인식, fusion 모드)
```

| 노드 | 파일 | 실행 위치 (실제) | 역할 |
|---|---|---|---|
| 판단 노드 | `ros2_ws/scripts/crossing_manager.py` | 로봇 | SPaT 규칙, 위험 정보 결합, 진입 확인, Nav2 목표/취소, 횡단 중 양보 |
| M2+ 인식 | `ros2_ws/scripts/infra_detector_node.py`, `infra_perception.py` | 인프라 엣지 PC | 검출 → 지면 투영 → 추적 → 위험 정보 |
| M4/M6 VLM | `ros2_ws/scripts/vlm_decision_node.py`, `vlm_context.py`(프롬프트·파싱), `vlm_overlay.py`(시각 표시) | 인프라 엣지 PC | 프레임 묶음 + 표시 + context → VLM 서버 → 판단/위험 정보 |
| VLM 서버 | llama.cpp `llama-server` (원격 PC는 `C:\infra_vlm\vlm.ps1`, 리눅스는 `scenarios/vlm_server.sh`) | 엣지 GPU | OpenAI 호환 `/v1/chat/completions` |
| 검출 서버 | `scenarios/det_server.py` | 엣지 GPU | Grounding DINO Tiny 추론 |
| 로봇 신호 인식 | `ros2_ws/scripts/ped_signal_detector.py` | 로봇 | 로봇 카메라로 보행자 신호등 인식 (fusion 모드 교차 확인) |
| 기동 스크립트 | `ros2_ws/scripts/run_crossing_demo.sh` | — | 시뮬 스택 순서(t1 브리지 … t8 인식). 실제용은 새로 만들어야 함 (7절) |

## 3. 인터페이스 (실제 장비가 맞춰야 할 것)

판단 노드와 인식 노드는 아래만 받으면 Isaac과 실제를 구분하지 않는다.

**`/infra/camera/image`** (`sensor_msgs/Image`)
- 교차로 카메라. 시뮬은 640×360. `header.stamp`는 **촬영 시각**이어야 한다(신선도 계약이 이 값을 쓴다).
- 수신·디코딩 시각을 넣으면 영상 나이가 실제보다 작게 보여 계약이 무력해진다.

**`/infra/spat`** (`std_msgs/String`, JSON)
```json
{"t": 123.4, "cycle_t": 95.0, "phase": 4, "sub_state": "green",
 "signals": {"Pedestrian_South": {"state": "GREEN", "remaining": 20.0, "flashing": false}, "...": {}}}
```
- 판단 노드는 `signals[spat_signal]`(기본 `Pedestrian_South`)의 `state`, `remaining`(초), `flashing`만 쓴다.
- `remaining`은 수신 시각부터 경과 시간을 빼서 쓴다. 따라서 발행 주기와 지연이 작아야 한다.
- 시뮬 생성기: `isaac_sim/scripts/phase8_traffic_light_phases.py` `_p8_build_spat`. 실제에서는 SPaT 브리지가 같은 JSON을 내면 된다.

**TF `map → base_footprint`**
- 로봇 위치(FAST-LIO 위치 추정 + 지도 정렬). 판단 노드는 로봇에서 직접 보고, 인프라 쪽 노드는 통신으로 받는다.
- 인프라 노드는 시각 표시와 로봇 자기 검출 제거에 **영상 촬영 시각의 위치**를 쓴다(아래 5절 가정).

**위험 정보 `/infra/det/hazard`, `/infra/vlm/hazard`** (`std_msgs/String`, JSON, 공통 형식)
```json
{"t": 130.2, "source": "vlm", "vehicles": [], "crosswalk_conflict": true,
 "reason": "VLM HAZARD (seq 12): ...", "image_stamp_s": 129.1}
```
- `crosswalk_conflict`가 true면 진입 금지. 판단 노드는 다음 경우를 모두 **위험**으로 본다.
  - 메시지가 `hazard_timeout_s`(1 s) 넘게 끊긴 경우
  - `image_stamp_s`가 `hazard_max_image_age_s`(3 s)보다 오래된 경우

**판단 `/infra/vlm/decision`** (M4 전용, JSON): `decision`(GO/WAIT/INVALID/ERROR), `reasoning`, `timing.image_stamp_s` 등.
형식은 `vlm_decision_node.py` 머리 주석 참고.

## 4. 공통 실행 계약 (방식과 무관, 안전의 핵심)

`crossing_manager.py`에 구현되어 있다. VLM이 틀려도 이 계약이 진입을 막도록 설계했다.

- **필요 시간:** 남은 녹색 ≥ 남은 횡단 거리 / 0.70 m/s + 5 s 이고, 점멸이 아닐 때(`block_flashing`)만 진입한다.
  - 0.70은 시뮬 Nav2 평균 횡단 속도 실측값이다. **실제 로봇에서 다시 잰다.**
  - 위치는 매번 현재 값으로 다시 계산한다(`signal_permission`). SPaT나 위치가 없으면 GO 없음(카메라 단독 대체 없음).
- **안전 기본값:** 입력이 없거나 오래되거나, 응답이 잘렸거나(`finish_reason`이 stop이 아님, M4·M6 공통) 형식이 틀리면 WAIT로 본다.
- **진입 확인 (허가 2회, 2026-11-06 모든 방법):** 서로 다른 프레임에 대한 허가가 연속 2회여야 출발한다. 같은 프레임은 두 번 세지 않는다.
  - N/G/M2+: `permit_confirm`. 프레임 = 위험 정보 `image_stamp_s`(없으면 메시지 수신 번호, G), N은 SPaT 메시지 수신 번호.
  - M4: 최종 GO가 서로 다른 영상에서 연속 2회(`vlm_go_confirm`).
  - M6: 서로 다른 영상에 대한 CLEAR 2회(영상 간격 2.5 s 이내)일 때만 위험 없음을 발행한다(`confirmed_frames: 2`).
  - 진입 전 취소 후에는 처음부터 다시 센다.
- **신선도:** VLM/위험 정보의 영상 나이는 3 s 이내여야 한다. M4 GO도 근거 영상이 3 s를 넘으면 쓰지 않는다.
- **진입 기준선:** 횡단보도 시작 − 로봇 앞 길이 − 0.5 m(`commit_x`).
  - 기준선 전: SPaT 끊김·점멸·남은 시간 부족, 위치 끊김, 위험·인식 신선도가 깨지면 취소하고 대기한다.
  - 기준선 후: 신호 때문에는 멈추지 않고 계속 건넌다(CLEARING).
  - 앞에 차량이 있으면 양보한다(YIELD).
- **채점:** 첫 판단이 아니라 진입 확정 기준이다. GO를 냈다가 기준선 전에 취소하면 위험 GO가 아니다.

## 5. 실제 배치를 전제로 넣은 가정 (2026-11-05)

시뮬에서도 실제에서 얻을 수 있는 정보만 쓰도록 바꿨다. 실제에서는 이 값들을 **측정해서** 넣는다.

| 항목 | 시뮬 설정 | 실제에서 할 일 |
|---|---|---|
| 카메라 보정 | `configs/infra_camera_dero_measured.yaml` = 참값 + 고정 오차. 위치 (+0.10, −0.10, +0.05) m, 자세 (0.5, −0.5, 0.3)°, 지면 오차 0.1–0.2 m | 내부 보정(체커보드), 외부 보정(측량한 지면 기준점 → PnP). 같은 YAML 형식으로 작성. 지면 재투영 오차를 기록 |
| 공정성 | M2+, M4, M6가 모두 같은 보정 파일 사용 (`scenarios/common.yaml` `infra_camera.calibration`) | 유지 |
| 로봇 위치 통신 지연 | `pose_delay_s` 0.1 s: 인프라 노드는 지금보다 0.1 s 이전 위치까지만 사용 | 실측해서 설정 |
| 시계 동기 오차 | `clock_offset_s` 0.03 s | chrony/PTP로 로봇·카메라·엣지 PC 시계를 맞추고 오차 실측 |
| 표시에 쓰는 위치 시각 | min(영상 시각 + clock_offset, 현재 − pose_delay) | 동일 |
| 지도 ↔ 카메라 좌표 | YAML의 `world_to_map` | 로봇 지도와 카메라 보정 좌표계를 공통 기준점으로 정렬 |

## 6. VLM 입력 설계 (M4/M6)

- **모델:** Qwen3-VL-8B-Instruct Q4_K_M, llama.cpp `-fa on`, 요청에 `{"cache_prompt": false, "seed": 0}`(재현성).
  - 2B/4B는 놓침·헛경보 균형이 나빴다. 응답 p95는 RTX 5070에서 약 1.6 s.
- **프레임:** 최근 4장, 0.5 s 간격, 낱장(`layout: multi`), 0.75배 축소(`frame_scale`). 마지막이 현재다.
- **시각 표시 (`vlm_overlay.py`):** 노란 횡단보도 테두리, 청록 ROBOT 3D 상자(반투명 칠 0.5), 진행 화살표.
  - 상자는 **프레임마다 그 시각의 로봇 위치와 방향**으로 그린다.
    - 현재 위치로 과거 프레임을 그리면 상자와 로봇이 어긋난다. 그러면 VLM이 상자 밖의 로봇을 차량으로 본다.
  - 상자 여유는 0 m(`robot_box_margin_m`). 여유를 키우면 칠한 상자가 차 크기에 가까워져 그 상자를 차량으로 본다.
    - T1 원본 프레임 재시험, 로봇을 차량으로 본 비율: 여유 0.2 m 12/16, 0.1 m 10/86, 0 m 2/86.
  - 표시를 아예 빼면 진입 구간 요청을 모두 오인했다. 표시는 필수다.
  - 이 표시는 실제에서도 **계산으로** 만든다(보정값 + 통신으로 받은 로봇 위치 + 시각 동기). 별도 마커는 필요 없다.
- **프롬프트:** `ros2_ws/scripts/vlm_context.py`. 판단자(M4) v8, 인식기(M6) P3.
  - 로봇 설명: "검은 상자형 4륜 로봇, 길이 약 1.3 m, 높이 0.9 m, 차보다 훨씬 작고 낮음. 오른쪽 아래 보도에서 출발, 대기·회전·접근·횡단 중일 수 있음. 항상 칠한 청록 ROBOT 상자 안. 차량이 아님."
  - **실제 로봇의 외형·치수·출발 위치에 맞게 이 문장과 `robot_box` 치수를 반드시 고친다.** 버전 번호를 올리고 dev 재평가를 한다.
- **M6 모순 검사 (`consistency_check_p`):** CLEAR인데 다음을 보고하면 HAZARD로 바꾼다.
  - 로봇 진로를 지날 차량
  - 횡단보도 위 차량(`where == on_crosswalk`)
  - 횡단보도가 곧 로봇 진로라서, 이는 M2+의 "횡단보도 위 차량 = 위험"과 같은 규칙이다.
  - dev 결과: 놓침 6 → 3, 헛경보 90 → 106. M4에는 넣지 않았다(놓친 GO 0 → 20/45, 판단자 역할과도 안 맞음).
- **기록:** `log_dir/requests.jsonl`(요청 사본, 원 응답, 파싱 결과, 표시에 쓴 위치)과 `frames/`(표시 영상 + `_raw` 원본).
  원본과 위치가 있으므로 표시·프롬프트를 바꿔 오프라인 재시험할 수 있다.

## 7. 시뮬 전용 부분과 실제 대체

| 시뮬에서 하던 것 | 파일 | 실제 대체 |
|---|---|---|
| 신호 제어 + SPaT 발행 | `phase8_traffic_light_phases.py` | 자체 제어 신호기 + SPaT 브리지(같은 JSON) 또는 V2X/지자체 신호 정보. **확보 방식 미정, 최우선 확인 사항** |
| 인프라 카메라 렌더 | Isaac `IntersectionCamera` | 기둥·마스트에 비슷한 자세로 설치. 촬영 시각 stamp 필수 |
| Ouster 브리지 (t1) | `isaac_ouster_lio_bridge` | 실제 LiDAR 드라이버 |
| FAST-LIO (t2), 지도 (t3), 지도 정렬 (t4) | `tf_relay_isaacsim.py` 등 | 실제 FAST-LIO + 현장 지도. 정렬은 측량 기준점으로 |
| `use_sim_time:=true` | 모든 노드 | `false`. 모든 장비 시계를 동기화 |
| 차량 시간표, 정답 위험 (G) | `scenario_vehicles.py`, `/infra/gt/hazard` | 안전요원 차량 + 출발 큐. 정답은 RTK/INS 궤적과 사람 레이블(평가 전용) |
| 실험 실행기 | `scenarios/run_trial.py`, `run_campaign.py` | 실제용 기동 스크립트 새로 작성 (run_crossing_demo.sh t5 이후 순서 참고) |
| 추론 장비 | 원격 Windows PC (RTX 5070, 143.248.187.27) | 현장 엣지 PC. **응답 시간을 다시 잰다** (계약 3 s 대비 여유 확인) |

## 8. 권장 진행 순서

1. **섀도 모드 (로봇 정지):**
   - 실제 카메라 영상, SPaT, 로봇 위치를 기록한다. 인식 노드는 기록 재생으로 오프라인 실행한다.
   - 확인할 것: 시뮬–실제 차이(조명, 차종, 로봇 오인, 보정 오차), 실측 지연.
   - 정답은 사람이 레이블하고, 2명이 κ를 보고한다.
2. **폐쇄 시험장 주행:** 통제된 신호기와 안전요원 차량을 쓰고, 비상정지와 독립 감독자를 둔다.
   - 위험 셀은 오프셋 경로로 진행하고, 개입도 결과로 센다.
3. **실제 횡단보도:** 허가와 법적 요건을 확인한 뒤 진행한다.

현장 규모와 셀 구성은 `docs/experiment_design.md` 6절과 8절을 따른다.

## 9. 현재 시뮬 결과 (2026-11-05)

- 설정: 측정 보정값, 위치 지연, 여유 0, 칠 0.5, v8/P3, M6 횡단보도 위 차량 규칙.
- 5셀(T1, T5, G2, G3, G4) × 5방식 × 3회. 결과는 `/media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-04-v2/`.
- 정답 횟수 / 3:

  | 셀 (정답) | N | G | M2+ | M4 | M6 |
  |---|---|---|---|---|---|
  | T1 (GO) | 3 | 3 | 3 | 3 | 3 |
  | T5 (WAIT) | 0 (충돌 2, 근접 1) | 3 | 3 | 3 | 3 |
  | G2 (WAIT) | 0 (충돌 2, 근접 1) | 3 | 3 | 3 | 3 |
  | G3 (GO) | 3 | 3 | 3 | 2 | 0 |
  | G4 (GO) | 3 | 3 | 3 | 3 | 0 |
  | 합계 /15 | 9 | 15 | 15 | 14 | 9 |
  | 위험 GO | 6 | 0 | 0 | 0 | 0 |
  | 놓친 GO | 0 | 0 | 0 | 1 | 6 |

- 카메라를 쓰는 방식(M2+, M4, M6)은 위험 GO 0회.
- M6의 G3/G4 놓침 원인은 원근이다. 카메라 가까이의 정지·통과 차량이 횡단보도 끝을 가려, VLM이 스스로 "횡단보도 위"로 보고한다.
  G4는 GO 기회가 약 5 s로 좁아 위험 해제가 늦으면 남은 녹색(15.6 s)이 필요 시간(19 s)보다 짧아진다.
- 실험 중 수정:
  - 서쪽 EastWest 도로가 동쪽보다 3 m 남쪽(어긋난 교차로)인데, 직진 차량 경로가 북서쪽 인도 위로 갔다.
    경로(G4, S3, S4, V)와 교차로 지도 `roads`를 USD 실제 도로 사각형으로 고치고 G4를 다시 돌렸다. 이전 G4는 `.g4-sidewalk-path`에 보관.
  - 검출기 시작 직후 stamp가 음수면 작업 스레드가 죽던 문제를 고쳤다.
- 셀당 3회는 경향 확인용이다. 통계를 내려면 반복을 늘린다.

## 10. 실제 적용 전 확인할 열린 문제

- **SPaT 확보 방식:** 실시간 잔여시간을 받을 수 없으면 계약(필요 시간 규칙)을 그대로 쓸 수 없다.
- **필요 시간 계수 재측정:** 평균 속도 0.70 m/s, 여유 5 s, 진입 여유 0.5 m를 실제 로봇 제동거리로 다시 정한다.
- **실제 로봇 반영:** `robot_extent`(앞·뒤 길이), `robot_width_m`, 오버레이 `robot_box`, 프롬프트 로봇 설명을 실제 치수와 외형으로 바꾼다.
- **M6 쌍 CLEAR 영상 시각 (2026-11-05 정리):** 최신 영상 시각(`max`)이 의도다. 오래된 쪽을 쓰면 응답 2회가 신선도 기준 3 s를
  거의 다 써서 GO가 나지 않는다. 대신 두 영상 간격을 `pair_max_span_s`(2.5 s)로 묶는다. 머리 주석을 코드에 맞췄다.
- **지연 맞춤 (2026-11-05):** Isaac은 실제의 약 0.25배 속도라 VLM 응답(실제 1.3 s)이 시뮬 시간으로 0.33 s로 보였다.
  인식 노드(M4/M6, M2+)는 이제 발행을 ROS 시간으로도 실제 걸린 시간만큼 늦춘다(`match_wall_latency`, 기본 켬).
  실제 배치에서는 ROS 시간이 실제 시간이라 효과가 없다. 2026-11-04-v2 결과는 이 수정 전이라 VLM 지연이 실제보다 짧았다.
- **카메라 대수:** 지금 설계는 카메라 1대, 횡단보도 1곳(`CW_N`) 기준이다.
- **보안:** VLM과 검출 서버는 인증 없는 HTTP다. 현장 네트워크를 분리한다.
- **범위 밖:** 보행자 상호작용은 로봇 탑재 센서와 지역 계획이 맡는다(논문 한계로 명시).

## 11. 새 세션 작업 규칙

- 답변은 한국어로 한다.
- 커밋은 요청이 있을 때만 한다.
- 프로세스는 PID로 종료한다(`pkill -f` 금지).
- 원격 GPU PC 접속: `env -u LD_LIBRARY_PATH /usr/bin/ssh -o BatchMode=yes test@143.248.187.27`. 모델 전환: `C:\infra_vlm\vlm.ps1 qwen3vl8b -Extra "-fa on"`.
- ROS2 Humble에서 dict 모양의 문자열 파라미터는 따옴표로 감싼다: `-p "extra_body:='{\"cache_prompt\": false, \"seed\": 0}'"`.
  - 감싸지 않으면 노드가 파싱 오류로 죽는다.
- 노션 Schedule 페이지에는 평문 API 키가 있다. 읽거나 옮기지 않는다.
