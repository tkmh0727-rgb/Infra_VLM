# VLM 횡단 판단 모델 구조 (설계안)

작성 2026-10-29. `docs/paper_experiment_design.md`의 제안 방법(M4: VLM + SPaT + Shield)의 내부 구조.
지금까지 구현(`ros2_ws/scripts/vlm_context.py`, `vlm_decision_node.py`, `crossing_manager.py` decision_mode vlm)과
오프라인 평가 결과(`memory: project_vlm_eval_findings`)를 바탕으로 한다.

## 0. 설계 근거: 지금까지 확인된 문제

| 관찰 (2026-10-28~29 오프라인 평가) | 구조에 반영 |
|---|---|
| Qwen3-VL이 화면 오른쪽 아래의 배송 로봇을 "횡단보도 위 차량"으로 오인해 WAIT | 영상에 로봇·횡단보도·진행 경로를 표시하고 텍스트로도 위치를 알려 줌 (2.2) |
| Qwen2.5-VL이 SPaT 숫자만 보고 영상의 차량을 무시하거나, 차량을 적어 놓고 GO | 지각 항목을 먼저 출력하게 하고, 판단은 그 뒤에 (2.4) / 출력 일관성 검사 (3) |
| Qwen3-VL이 WAIT 근거로 없는 차량을 지어냄 | 지각 항목을 구조화해 정답과 대조 가능하게 (근거 사실성 지표), 학습 단계에서 지각 지도 (5) |
| 단일 프레임으로는 양보(정지)와 진입(감속)을 구분 못 함 (S4) | 최근 여러 프레임 입력 (2.1) |
| 시간 판단(잔여 vs 필요)은 모델이 산술을 틀림 | 필요 시간·여유를 계산값으로 제공하되 판단은 모델이, 최종 시간 검사는 Shield가 (2.3, 3) |
| 같은 입력인데 판단이 바뀜 (llama.cpp 프롬프트 캐시) | temperature 0, cache_prompt false, seed 고정 (4) |

## 1. 전체 흐름

```
[인프라 엣지 서버 (실제: 교차로 옆 / 시뮬: RTX 5090 PC)]
 교차로 카메라 ─┬─ 최근 프레임 버퍼 (2 Hz, 2 s) ─┐
                └─ 시각 표시(횡단보도·로봇·경로) ─┤
 SPaT (V2X/서버) ─────────────────────────────────┼─> 입력 구성 ─> VLM ─> 구조화 출력(JSON)
 로봇 상태 (로봇이 보고: 위치·속도·상태) ──────────┘                       │
                                                                           ▼ /infra/vlm/decision
[로봇]  수신 -> 형식·일관성 검사 -> Safety Shield(신호·시간·최신성) -> 판단 안정화 -> crossing_manager -> Nav2
                                                         (횡단 중 양보: 인프라 검출·추적 결과)
```

판단 주기: 응답이 오면 바로 다음 요청 (목표 지연 p95 ≤ 2 s). 로봇은 영상 시각 기준 3 s 이내의 최신 판단만 쓴다.

## 2. 입력

### 2.1 영상 (인프라 카메라)
- 현재 프레임 + 최근 프레임 3장 (0.5 s 간격, 총 2 s). 640x360.
- 전달 방식 두 안 (E1에서 비교 후 하나로 고정):
  - (i) 여러 장 이미지로 전달 (모델의 다중 이미지 입력, 토큰 많음)
  - (ii) 2x2 격자 한 장으로 합쳐 전달 (토큰 적음, 시간 순서는 칸 번호로 표시)
- 단일 프레임은 제거 실험(A4)용.

### 2.2 시각 표시 (visual prompt)
- 영상 위에 반투명으로: 로봇 횡단보도 영역(테두리), 로봇 진행 경로(화살표), 로봇 위치(상자 + "ROBOT" 글자).
- 위치는 카메라 보정값과 로봇 위치(로봇이 보고)로 투영해 매 프레임 그린다. 실제 교차로에서도 같은 방식.
- 효과(로봇 오인·환각 감소)는 표시 있음/없음으로 E1에서 확인.

### 2.3 텍스트 context (`vlm_context.py`, schema_version 2로 올림)
- 교차로: 횡단보도 ID, 로봇 진행 방향, 이 횡단을 막는 차량 동선 설명(우회전 차량 진입 방향 등).
- SPaT (RQ1에서 제거 대상): 신호 상태, 남은 시간(또는 범위), 점멸 여부, 수신 시각, 영상 대비 나이.
- 로봇: 상태(대기/진입 전 대기/횡단 중), 위치, 속도, 남은 거리, **지금 출발 시 필요 시간**, 여유 기준(5 s).
- (변형, 본 실험 아님) 인프라 추적 요약(M2의 차량 목록)을 텍스트로 추가하는 하이브리드 — 제거 실험에서만.

### 2.4 지시문과 출력 형식
지각 -> 시간 -> 판단 순서로 출력하게 하고, 출력은 JSON 스키마로 강제(llama.cpp `json_schema` 문법 제약).

```json
{
  "scene": {
    "vehicles": [{"id": "...", "where": "on_crosswalk|approaching|stopped_before_crosswalk|leaving|away",
                  "motion": "moving|slowing|stopped", "will_cross_robot_path": true}],
    "pedestrians_on_crosswalk": 0,
    "view_blocked": true,
    "blocked_region": "..."
  },
  "time_ok": true,
  "decision": "GO|WAIT",
  "reasoning": "...",
  "risk_factors": ["..."],
  "confidence": 0.0
}
```

## 3. 출력 처리와 Safety Shield (로봇 쪽)
1. 형식 검사: 스키마 위반·누락 -> WAIT.
2. 일관성 검사: `will_cross_robot_path` 차량이 있거나 `view_blocked`인데 GO -> WAIT (자기모순 GO 차단).
3. Safety Shield (독립 규칙): SPaT GREEN, 남은 녹색 ≥ 필요 시간 + 여유, 판단에 쓴 영상 나이 ≤ 3 s. 하나라도 실패 -> WAIT.
4. 판단 안정화: GO는 연속 2회 GO일 때 확정, WAIT는 즉시 반영 (깜빡임 방지).
5. 기록: VLM 원래 판단 / 일관성 검사 / Shield / 최종을 따로 (`/crossing_manager/vlm_log`).

Shield는 GO를 WAIT로만 바꾼다. 차량 위험의 독립 검사는 하지 않으며(한계), 필요하면 M2 추적 결과를 Shield 항목으로 추가하는
확장안을 따로 둔다.

## 4. 모델과 실행 환경
- 기준 모델: Qwen3-VL-8B-Instruct (Q4_K_M + mmproj F16, llama.cpp). 비교: Qwen2.5-VL-7B.
- 디코딩: temperature 0, `cache_prompt: false`, `seed: 0`, JSON 스키마 제약, max_tokens 600.
- 실행: 인프라 엣지 서버 = RTX 5090 PC (Windows llama.cpp CUDA 빌드). 시뮬에서는 Isaac PC의 노드가 HTTP로 요청.
- 지연 측정: 영상 시각 -> 요청 -> 응답 -> 로봇 수신, 각 시각을 기록 (이미 `timing` 필드 있음).

## 5. 학습 단계 (선택, 1단계 결과를 보고 결정)
1. **1단계: 학습 없이 (zero-shot)** — 위 구조로 E1·E2. 논문의 기본 결과.
2. **2단계: 미세조정 (LoRA)** — 시뮬 데이터셋 학습용 분할로 지각 항목(차량 위치·움직임·가림)과 판단을 함께 지도.
   - 정답: 시뮬레이터 GT(차량 상태, label/label_observable). 판단만이 아니라 지각을 함께 지도해 근거 환각을 줄임.
   - RQ1 공정성: SPaT 있음/없음 모델을 같은 데이터·설정으로 각각 학습.
   - 시험은 시드로 분리한 시험용만, 실제 교차로 영상 일부로 일반화 확인.
   - 장비: RTX 5090 PC (8 B 모델 QLoRA).

## 6. 구현 변경 목록

| 파일 | 변경 |
|---|---|
| `vlm_context.py` | schema v2: 다중 프레임, 시각 표시 정보, 필요 시간·여유, 횡단 중 동작, 출력 스키마 |
| `vlm_decision_node.py` | 프레임 버퍼(2 Hz, 2 s), 시각 표시 그리기(카메라 보정 + 로봇 위치), 격자/다중 이미지 |
| `crossing_manager.py` | 일관성 검사, GO 연속 2회 확정, 횡단 중 양보에 인프라 추적 결과 사용 (hazard_source: tracker) |
| 신규 `infra_tracker_node.py` | 인프라 영상 차량 검출·추적 -> `/infra/tracker/hazard` (GT hazard와 같은 형식). M2 기준선과 M4 횡단 중 양보 공통 |
| `scenarios/eval_dataset.py` | v2 입력 형식, 지각 항목 채점(근거 사실성) |
| 신규 `vlm_overlay.py` | 카메라 투영으로 횡단보도·로봇·경로 그리기 (Isaac·실제 공통) |

## 7. 결정 사항
1. **횡단 중 판단 (2026-10-29 결정): 진입 GO/WAIT는 VLM, 횡단 중 차량 양보는 인프라 검출·추적(M2와 공통 모듈).**
   VLM 응답 지연(1–3 s) 동안 다가오는 차량에 대응하기 위함이고, 방법 간 차이가 진입 판단에만 남아 비교가 깔끔해진다.
   논문에서는 "VLM은 진입 시점 판단, 횡단 중 안전은 인프라 추적이 맡는 계층 구조"로 서술.
2. **학습 (2026-10-29 결정): 1단계 zero-shot으로 E1·E2를 먼저 하고, 지각 오류가 크면 2단계 LoRA 미세조정을 결정.**
3. 다중 프레임 전달 방식: (i) 여러 장 / (ii) 2x2 격자 -> E1에서 비교 후 고정.
4. 시각 표시 사용 여부 -> E1에서 효과 확인 후 고정 (기본: 사용).
