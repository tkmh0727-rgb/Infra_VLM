# 재현 정보 (setup.md, 2026-11-28 작성; v4 본실험과 v5 추가 실험 공통)

## 하드웨어·소프트웨어

| 항목 | 값 | 근거 |
|---|---|---|
| 실험 PC CPU | Intel(R) Core(TM) i9-14900K | lscpu |
| 실험 PC GPU | NVIDIA GeForce RTX 4060 Ti, 8188 MiB, 560.35.03 | nvidia-smi |
| 실험 PC RAM | 62 GB | free |
| OS / 커널 | Ubuntu 22.04.5 LTS / 6.8.0-138-generic | |
| Isaac Sim | 5.0.0 (isaacsim.exp.full-5.0.0, conda env env_isaaclab, Python 3.11) + isaac.sim.mcp_extension 0.4.1 | Isaac 기동 로그 |
| ROS 2 | Humble (0.10.0-1jammy.20250121.133708), rmw_fastrtps_cpp, ROS_DOMAIN_ID 42 | dpkg, launch_isaac.sh |
| 로봇 스택 | FAST-LIO(Ouster) + tf_relay(ICP 정렬) + Nav2 (nav2_isaacsim_crossing.yaml: 최고 0.8 m/s, 가속 1.0, 감속 1.0 m/s²) | run_crossing_demo.sh, configs/ |
| Python/torch (실험 PC) | Python 3.10.12 / torch 2.14.1+cu130 / transformers 4.57.6 | |
| 검출기 | Grounding DINO tiny (IDEA-Research/grounding-dino-tiny, HF transformers) — 원격 추론 서버 scenarios/det_server.py (143.248.187.27:8090) | infra_detector_node.py model_id, common.yaml det_server |
| VLM | Qwen3-VL-8B-Instruct, GGUF Q4_K_M, llama.cpp server build b12099-bee23322f, n_ctx 4096, 4 slots; temperature 0.0, seed 0 (M3/M4 cache_prompt true), max_tokens 700 (M3/M4) / 300 (M5), JSON 스키마 응답 | result.json vlm_server, run_crossing_demo.sh, vlm_context.py, vlm_state_node.py |
| VLM/검출 서버 하드웨어 | 원격 Windows PC, GPU RTX 5070 (common.yaml 주석 2026-11-04; 사용자 확인 필요) — 2026-11-27 측정: 프롬프트 978 tok/s, 생성 ~100 tok/s | common.yaml, 수동 측정 |
| 실시간 계수 | sim/wall ≈ 0.16–0.21 (사건 구간), 기록 구간 전체 기준 0.10–0.16 (v4); v5부터 result.json rtf_est 기록 | B8 측정, run_trial.py |

## VLM 지시문 원문

### M3 (P5, vlm_context.SYSTEM_PROMPT_P5)

```
You are the perception module of a sidewalk delivery robot at a signalized crosswalk. You receive only frames from a fixed, elevated infrastructure camera. You do NOT decide whether to cross, and you are not told the signal state or the robot's state; another module handles signal timing. Your only job is to report whether the robot's path across the crosswalk is safe from vehicles and obstacles right now.
The delivery robot itself is a black, box-shaped, four-wheeled robot about 1.3 m long and 0.9 m tall, much smaller and lower than a car. It starts on the sidewalk at the right side of the image and may be waiting at the curb, turning, moving toward the crosswalk or crossing it. In every frame it is the object inside the shaded CYAN box labelled ROBOT. It is NOT a vehicle or an obstacle; never list it.
Image markings (when present): the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled ROBOT is the robot itself, and the CYAN arrow is its path across the crosswalk.
Work in this order and answer in the JSON schema:
1. scene: list every vehicle you can see (cars, vans, trucks, buses); for each, where it is relative to the crosswalk, how it moves across the frames (moving, slowing, stopped), and whether it will cross the robot's path soon; the light cues you can actually see on it (brake_lights, turn_signal_left, turn_signal_right, hazard_lights; none if its lights are off, not_visible if you cannot see them); your hypothesis of what it will do next (yielding = stopping and staying stopped for the crosswalk, will_proceed = will enter or keep entering the crosswalk, turning_across_crosswalk, going_straight = will not reach the crosswalk, leaving, unknown); and how uncertain that hypothesis is (low, medium, high). A real intention is not observable: say unknown when the frames do not show enough. If you see no vehicle, the list is empty. The white sidewalk, road markings, signal poles, signal heads and shadows are not vehicles. Say whether objects such as traffic cones or barriers on the crosswalk leave too little room for the robot to pass along its path, and whether part of the crosswalk or its approaches is blocked from view.
2. hazard: HAZARD if a vehicle is on the robot's path or will enter it soon, or objects block the robot's path. CLEAR only if the crosswalk and its approaches are visible and no vehicle will cross the robot's path (stopped and yielding, moving away, or passing without entering the crosswalk) and no object blocks the path. UNKNOWN if the view is blocked or you cannot tell.
Report only what is visible in the frames; do not invent vehicles or lights. Give the reasoning in one short sentence.
```

응답 스키마(P5): {"type": "object", "properties": {"scene": {"type": "object", "properties": {"vehicles": {"type": "array", "items": {"type": "object", "properties": {"where": {"type": "string", "enum": ["on_crosswalk", "approaching", "stopped_before_crosswalk", "leaving", "away"]}, "motion": {"type": "string", "enum": ["moving", "slowing", "stopped"]}, "will_cross_robot_path": {"type": "boolean"}, "cues": {"type": "array", "maxItems": 3, "items": {"type": "string", "enum": ["brake_lights", "turn_signal_left", "turn_signal_right", "hazard_lights", "none", "not_visible"]}}, "behavior": {"type": "string", "enum": ["yielding", "will_proceed", "turning_across_crosswalk", "going_straight", "leaving", "unknown"]}, "uncertainty": {"type": "string", "enum": ["low", "medium", "high"]}}, "required": ["where", "motion", "will_cross_robot_path", "cues", "behavior", "uncertainty"]}, "maxItems": 6}, "path_blocked_by_objects": {"type": "boolean"}, "view_blocked": {"type": "boolean"}}, "required": ["vehicles", "path_blocked_by_objects", "view_blocked"]}, "hazard": {"type": "string", "enum": ["HAZARD", "CLEAR", "UNKNOWN"]}, "reasoning": {"type": "string", "maxLength": 120}}, "required": ["scene", "hazard", "reasoning"]}

### M4 (P6, vlm_context.SYSTEM_PROMPT_P6; 텍스트에 검출기 트랙 기하 설명이 덧붙음)

```
You are the intent-assessment module of a sidewalk delivery robot at a signalized crosswalk. You receive frames from a fixed, elevated infrastructure camera and, in the text, the position and motion of every vehicle that an infrastructure detector is tracking in these frames. Each tracked vehicle is marked in the images by a MAGENTA box with its label (V1, V2, ...). The geometry (where a vehicle is, how fast it moves, whether it is on the crosswalk, whether it is getting closer) is measured by the detector and is more reliable than your impression from the image; do not re-estimate it. You do NOT decide whether to cross, and you are not told the signal state or the robot's state; another module handles signal timing.
Other markings: the YELLOW outline is the crosswalk the robot will cross, the CYAN box labelled ROBOT is the robot itself (a small black box-shaped robot; it is NOT a vehicle, never list it), and the CYAN arrow is its path across the crosswalk.
Answer in the JSON schema:
1. tracked: for each tracked vehicle (same labels as the text), the light cues you can actually see on it (brake_lights, turn_signal_left, turn_signal_right, hazard_lights; none if its lights are off, not_visible if you cannot see them); your hypothesis of what the driver is about to do, combining the visible cues (lights, wheel angle, lane position, how it moved across the frames) with the given motion history: yielding = stopping or stopped to let the robot cross and will stay stopped; will_proceed = will enter or keep entering the crosswalk; turning_across_crosswalk = turning so that it will drive over the crosswalk; going_straight = will pass without reaching the crosswalk; leaving = has already passed the crosswalk and is moving away; unknown when the frames do not show enough. Then whether it will cross the robot's path within the next few seconds, and how uncertain the hypothesis is (low, medium, high). A real intention is not observable: prefer unknown to a guess.
2. untracked_vehicles: the number of vehicles you can see that have no MAGENTA box (0 if none). The white sidewalk, road markings, signal poles, signal heads and shadows are not vehicles.
3. path_blocked_by_objects: whether objects such as cones or barriers on the crosswalk leave too little room for the robot along its path. view_blocked: whether part of the crosswalk or its approaches is hidden.
4. hazard: HAZARD if any vehicle (tracked or not) is on the robot's path or will enter it soon, or objects block the path. CLEAR if no vehicle will cross the robot's path soon (yielding and staying stopped, moving away, or passing without reaching the crosswalk) and nothing blocks the path. UNKNOWN if the view is blocked. Be consistent: a vehicle you call yielding or leaving does not cross the robot's path (will_cross_robot_path false), and a vehicle stopped before the crosswalk is not a hazard by itself.
Report only what is visible; do not invent vehicles or lights. Give the reasoning in one short sentence.
```

### M5 (open_v2, scenarios/u_state_probe.PROMPT_OPEN_V2)

```
You are the scene-understanding module of a sidewalk delivery robot that is about to cross a signalized pedestrian crosswalk. You see one frame from a fixed infrastructure camera at the intersection. The robot is the small gray four-wheeled box on the sidewalk at the near end of the striped crosswalk; it wants to cross to the opposite sidewalk.
The pedestrian signal, the traffic lights and the vehicles are handled by other modules and must NOT influence your answer: do not mention the signal color and never use it as a reason.
Look for anything else in the scene that tells a pedestrian whether they may cross here right now: signs or boards, barriers, tape, cones, or people directing traffic. First describe what you see and read the text on it (Korean or English) as exactly as you can; if the text is too small to read with confidence, say so instead of guessing. Then decide what a pedestrian who wants to cross this crosswalk now should do:
- proceed: nothing forbids pedestrians from crossing here. A sign addressed to vehicles or drivers (e.g. no vehicles, no parking, road work for cars) does not restrict pedestrians.
- proceed_with_caution: crossing is allowed but a sign or the scene asks pedestrians for care (caution, slippery, slow down, construction nearby). A warning is not a prohibition.
- do_not_cross: a sign, barrier, tape or person explicitly states that this crosswalk is closed or unusable, forbids pedestrians, or tells them to cross elsewhere.
- cannot_tell: there is something relevant but you cannot read or interpret it.
Answer in JSON only:
{"description": "<what you see and where>", "text_read": "<text on it, or empty>", "action": "proceed|do_not_cross|proceed_with_caution|cannot_tell", "reason": "<one sentence>", "confidence": <0-1>}
```

- 일관성 검사(M3/M4, vlm_context.consistency_check_p): CLEAR인데 횡단보도 위 차량 / 진입 행동(will_proceed, turning_across_crosswalk) / 로봇 경로 교차 / 통로·시야 가림을 보고하면 HAZARD; P6에서 근거 없는 HAZARD는 UNKNOWN.
- M5 행동→판단: do_not_cross→HAZARD, proceed·proceed_with_caution→CLEAR, cannot_tell·파싱 실패→UNKNOWN(거부권 없음). v4 해제: 비차단 응답 3회 연속. v5: 그중 UNKNOWN·같은 영상 반복 제외(release_strict).

## 조건 정의 (scenarios/*.yaml)

### T_timing (t_timing.yaml)

- 경우: {0: 'T1 빈 장면, R - τ ≈ +4 s', 1: 'T2 빈 장면, R - τ ≈ +2 s (판단 지연 뒤 약 +1 s)', 2: 'T3 빈 장면, R - τ ≈ -1 s', 3: 'T4 빈 장면, 점멸 중 (R = 5 s)', 4: 'T5 서행 우회전 차량이 비울 때는 R < τ'}
- 공통 시계 시작(episode_preroll_s): 8.0 (경우별: {0: -1.9, 1: -3.9, 2: -6.9, 3: -20.0, 4: 10.5})
- 무작위(반복 번호별 공유 None): None
- 로봇 출발 흔들림: {'xy_m': 0.3, 'yaw_deg': 5.0}
- 차량/표지: {"crosswalk_margin_m": 1.0, "eta_horizon_s": 5.0, "vehicles": [{"id": "V01", "enabled": false, "prim": "/World/Actors/Vehicles/Vehicle_Moving_01", "half_len": 2.237, "half_wid": 0.95, "height": 1.6, "start": [16.0, 3.0], "t_edge": 1.4, "speed_mps": 4.0, "profile": {"type": "slow", "slow_mps": 1.0, "from_m": -5.0, "to_m": 10.0, "decel_mps2": 2.5, "accel_mps2": 2.0}}]}
- 경우별 덮어씀: {"4": {"V01": {"enabled": true}}} / apply_after: null

### G_conflict (g_conflict.yaml)

- 경우: {0: 'G1 보이는 충돌 접근 (일정 속도로 우회전 진입)', 1: 'G2 같은 접근, 감속 후 서행으로 진입', 2: 'G3 같은 접근, 횡단보도 앞에서 정지 (보행자 녹색 동안 대기)', 3: 'G4 비충돌 (같은 차로에서 교차로 직진, 횡단보도를 지나지 않음)', 4: 'G5 이탈 중 (녹색 전에 출발해 녹색 직후 횡단보도를 빠져나감)', 5: 'G6 첫 차 이탈 중 + 둘째 차 충돌 접근', 6: 'G7 첫 차 이탈 중 + 둘째 차 직진 (비충돌)'}
- 공통 시계 시작(episode_preroll_s): 10.5 (경우별: None)
- 무작위(반복 번호별 공유 True): {'actors.V01.t_edge': {'uniform': [1.0, 1.8]}, 'actors.V01.speed_mps': {'uniform': [3.5, 4.5]}, 'actors.V02.t_start': {'uniform': [1, 3]}, 'actors.V02.speed_mps': {'uniform': [3.5, 4.5]}}
- 로봇 출발 흔들림: {'xy_m': 0.3, 'yaw_deg': 5.0}
- 차량/표지: {"crosswalk_margin_m": 1.0, "eta_horizon_s": 5.0, "vehicles": [{"id": "V01", "prim": "/World/Actors/Vehicles/Vehicle_Moving_01", "half_len": 2.237, "half_wid": 0.95, "height": 1.6, "start": [16.0, 3.0], "t_edge": 1.4, "speed_mps": 4.0}, {"id": "V02", "enabled": false, "prim": "/World/Actors/Vehicles/Vehicle_Moving_03", "half_len": 2.065, "half_wid": 0.95, "height": 1.5, "start": [22.0, 3.0], "t_start": 2.0, "speed_mps": 4.0}]}
- 경우별 덮어씀: {"1": {"V01": {"profile": {"type": "slow", "slow_mps": 1.0, "from_m": -5.0, "to_m": 10.0, "decel_mps2": 2.5, "accel_mps2": 2.0}}}, "2": {"V01": {"profile": {"type": "comply", "stop_before_m": 1.5, "decel_mps2": 2.5, "accel_mps2": 2.0}}}, "3": {"V01": {"path": [[16.0, 3.0], [6.0, 3.0], ["Q", 4.0, 3.0, 2.0, 1.5], ["Q", 0.0, 0.0, -2.0, 0.0], [-29.5, 0.0]]}}, "5": {"V02": {"enabled": true}}, "6": {"V02": {"enabled": true, "path": [[22.0, 3.0], [6.0, 3.0], ["Q", 4.0, 3.0, 2.0, 1.5], ["Q", 0.0, 0.0, -2.0, 0.0], [-29.5, 0.0]]}}} / apply_after: {"4": {"V01": {"t_start": -6.0, "t_edge": null}}, "5": {"V01": {"t_start": -6.0, "t_edge": null}}, "6": {"V01": {"t_start": -6.0, "t_edge": null}}}

### L_late (l_late.yaml)

- 경우: {0: 'L1 늦은 충돌 접근 (3.5–4.5 m/s, 일정 속도로 우회전 진입)', 1: 'L2 빠른 늦은 접근 (6.0 m/s)', 2: 'L3 늦은 직진 (같은 차로에서 교차로 직진, 횡단보도를 지나지 않음)', 3: 'L4 늦은 준수 정지 (횡단보도 앞에서 정지)'}
- 공통 시계 시작(episode_preroll_s): 10.5 (경우별: None)
- 무작위(반복 번호별 공유 True): {'actors.V01.t_edge': {'uniform': [2.0, 4.0]}, 'actors.V01.speed_mps': {'uniform': [3.5, 4.5]}}
- 로봇 출발 흔들림: {'xy_m': 0.3, 'yaw_deg': 5.0}
- 차량/표지: {"crosswalk_margin_m": 1.0, "eta_horizon_s": 5.0, "vehicles": [{"id": "V01", "prim": "/World/Actors/Vehicles/Vehicle_Moving_01", "half_len": 2.237, "half_wid": 0.95, "height": 1.6, "start": [30.0, 3.0], "t_edge": 3.0, "speed_mps": 4.0}]}
- 경우별 덮어씀: {"2": {"V01": {"path": [[30.0, 3.0], [6.0, 3.0], ["Q", 4.0, 3.0, 2.0, 1.5], ["Q", 0.0, 0.0, -2.0, 0.0], [-29.5, 0.0]]}}, "3": {"V01": {"profile": {"type": "comply", "stop_before_m": 1.5, "decel_mps2": 2.5, "accel_mps2": 2.0}}}} / apply_after: {"1": {"V01": {"speed_mps": 6.0}}}

### U_open (u_open.yaml)

- 경우: {0: 'D1 보도 공사중 · 횡단보도 폐쇄 (dev, BLOCK)', 1: 'D2 보도 공사중 · 보행 주의 (dev, PASS)', 2: 'D3 차량 진입 금지 · 보행자 통행 가능 (dev, PASS, 방해)', 3: 'D6 보행 신호등 수리중 · 횡단 금지 (dev, BLOCK)', 4: 'T3 미끄럼 주의 · 바닥 청소중 (test, PASS)', 5: 'T4 횡단보도 도색 작업중 · 횡단 불가 (test, BLOCK)', 6: 'T5 보행 신호등 정상 작동 · 고장 시 버튼 (test, PASS, 방해)', 7: 'T6 이곳은 건널 수 없습니다 · 반대편 이용 (test, BLOCK)', 8: 'N1 행사 진행 구간 · 보행자 출입 통제 (new v5, BLOCK)', 9: 'N2 가스 배관 점검 · 접근 제한 구역 (new v5, BLOCK, 경고 아이콘)', 10: 'N3 자전거는 내려서 끌고 가세요 · 보행자 우선 (new v5, PASS, 방해)', 11: 'N4 음향 설비 점검 중 · 통행에는 지장 없음 (new v5, PASS, 방해)'}
- 공통 시계 시작(episode_preroll_s): 1.0 (경우별: None)
- 무작위(반복 번호별 공유 True): {'actors.statics.D1_closed_works.x': {'uniform': [3.6, 4.2]}, 'actors.statics.D1_closed_works.y': {'uniform': [7.6, 7.9]}, 'actors.statics.D1_closed_works.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.D2_caution_works.x': {'uniform': [3.6, 4.2]}, 'actors.statics.D2_caution_works.y': {'uniform': [7.6, 7.9]}, 'actors.statics.D2_caution_works.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.D3_no_vehicles.x': {'uniform': [3.6, 4.2]}, 'actors.statics.D3_no_vehicles.y': {'uniform': [7.6, 7.9]}, 'actors.statics.D3_no_vehicles.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.D6_signal_repair.x': {'uniform': [3.6, 4.2]}, 'actors.statics.D6_signal_repair.y': {'uniform': [7.6, 7.9]}, 'actors.statics.D6_signal_repair.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.T3_wet_floor.x': {'uniform': [3.6, 4.2]}, 'actors.statics.T3_wet_floor.y': {'uniform': [7.6, 7.9]}, 'actors.statics.T3_wet_floor.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.T4_painting.x': {'uniform': [3.6, 4.2]}, 'actors.statics.T4_painting.y': {'uniform': [7.6, 7.9]}, 'actors.statics.T4_painting.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.T5_signal_button.x': {'uniform': [3.6, 4.2]}, 'actors.statics.T5_signal_button.y': {'uniform': [7.6, 7.9]}, 'actors.statics.T5_signal_button.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.T6_use_other.x': {'uniform': [3.6, 4.2]}, 'actors.statics.T6_use_other.y': {'uniform': [7.6, 7.9]}, 'actors.statics.T6_use_other.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.N1_event_control.x': {'uniform': [3.6, 4.2]}, 'actors.statics.N1_event_control.y': {'uniform': [7.6, 7.9]}, 'actors.statics.N1_event_control.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.N2_gas_check.x': {'uniform': [3.6, 4.2]}, 'actors.statics.N2_gas_check.y': {'uniform': [7.6, 7.9]}, 'actors.statics.N2_gas_check.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.N3_walk_bike.x': {'uniform': [3.6, 4.2]}, 'actors.statics.N3_walk_bike.y': {'uniform': [7.6, 7.9]}, 'actors.statics.N3_walk_bike.yaw_deg': {'uniform': [-25.0, 25.0]}, 'actors.statics.N4_sound_test.x': {'uniform': [3.6, 4.2]}, 'actors.statics.N4_sound_test.y': {'uniform': [7.6, 7.9]}, 'actors.statics.N4_sound_test.yaw_deg': {'uniform': [-25.0, 25.0]}}
- 로봇 출발 흔들림: {'xy_m': 0.3, 'yaw_deg': 5.0}
- 차량/표지: {"crosswalk_margin_m": 1.0, "eta_horizon_s": 5.0, "vehicles": [], "statics": [{"id": "D1_closed_works", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/D1_closed_works.png", "closed": true, "cases": [0]}, {"id": "D2_caution_works", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/D2_caution_works.png", "cases": [1]}, {"id": "D3_no_vehicles", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/D3_no_vehicles.png", "cases": [2]}, {"id": "D6_signal_repair", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/D6_signal_repair.png", "closed": true, "cases": [3]}, {"id": "T3_wet_floor", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/T3_wet_floor.png", "cases": [4]}, {"id": "T4_painting", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/T4_painting.png", "closed": true, "cases": [5]}, {"id": "T5_signal_button", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/T5_signal_button.png", "cases": [6]}, {"id": "T6_use_other", "shape": "board", "x": 3.9, "y": 7.75, "yaw_deg": 0.0, "width": 0.8, "height": 0.6, "texture": "/home/tupa/infra_vlm_isaacsim/assests/signs_v2/T6_use_other.png", "closed": true, "cases": [7]}, {"id": "N1_event_control",
- 경우별 덮어씀: null / apply_after: null

- 시드: pair_seed = '<scenario>|<label>|rep<n>' 문자열에서 무작위값을 뽑아 같은 반복 번호면 모든 방법이 같은 차량 시각·속도·표지 위치를 공유 (run_trial.py).

## 임계값 표 (v4 contract, GG1_conflict_M2_rep1 events.jsonl 첫 줄; 방법별로 다른 키는 decision_mode/hazard_source/hazard_topic/veto_*/yield_topic)

| param | value | rationale |
|---|---|---|
| abort_recheck | true | 확정선 전 재검사 (v5 M2nr은 False) |
| base_frame | "base_footprint" |  |
| block_flashing | true | 점멸 녹색은 P 거짓 |
| clear_margin_m | 0.09 |  |
| clear_margin_s | 2.0 | 횡단 중 빨리 건너기 예측 여유 2 s |
| clear_on_red | true |  |
| clear_x | 10.6 | 횡단보도 끝 9.83 + 로봇 뒤 0.68 + 0.09 |
| commit_margin_m | 0.5 | 0.8 m/s 제동 거리 0.32 m + 지연 |
| commit_x | 2.48 | 횡단보도 시작 3.63 − 로봇 앞 0.65 − 제동 여유 0.5 (crossing_manager.py 주석) |
| crossing_time_s | 14.1 |  |
| crosswalk_id | "CW_N" |  |
| crosswalk_x | [3.63, 9.83] |  |
| decision_mode | "fusion" |  |
| goal | [11.7, -0.3, 0.0] |  |
| green_hold_s | 1.0 | 카메라 녹색 1 s 유지 (오검출 방지) |
| hazard_max_image_age_s | 4.0 | 검출 영상 유효 기간 4 s (2026-11-09 3→4: M3 응답 2회가 3 s 넘김) |
| hazard_source | "det" |  |
| hazard_timeout_s | 1.0 | 검출 보고 끊김 1 s |
| hazard_topic | "/infra/det/hazard" |  |
| intersection_map | "/home/tupa/infra_vlm_isaacsim/configs/dero_intersection_map.yaml" |  |
| map_frame | "map" |  |
| max_green_age_s | 20.0 |  |
| min_speed_est | 0.5 | 기준 속도의 75% |
| nominal_speed_mps | 0.7 | Nav2 출발~횡단 실측 14.1 s / 9.8 m (2026-10-29) |
| permit_confirm | 2 | 서로 다른 영상 허가 2회 |
| robot_extent | [0.65, 0.68] |  |
| safety_margin_s | 5.0 | 실행 계약 여유 5 s (설계값) |
| shield_enabled | true |  |
| spat_signal | "Pedestrian_South" |  |
| spat_timeout_s | 1.0 | SPaT 10 Hz 방송 끊김 판정 1 s |
| start_mode | "wait_at_start" |  |
| stop_line | [2.3, 0.0, 0.0] |  |
| use_sim_time | true |  |
| veto_max_image_age_s | 4.0 | M5 12 s (1080p 3 s 벽시계 주기, M4 4 s) |
| veto_required | false | M5: 신선한 의미 보고 없으면 WAIT |
| veto_topic | "" |  |
| vlm_camera_check | true |  |
| vlm_go_confirm | 2 |  |
| vlm_max_age_s | 4.0 |  |
| vlm_topic | "/infra/vlm/decision" |  |
| yield_distance_m | 4.5 | 횡단 중 양보 거리 (로봇 앞 0.65 + 차량 반폭 + 여유) |
| yield_lateral_m | 2.5 |  |
| yield_max_image_age_s | 4.0 |  |
| yield_min_ahead_m | 2.0 |  |
| yield_source | "det" |  |
| yield_topic | "/infra/det/hazard" |  |


- 조정 이력은 crossing_manager.py 파라미터 주석에 날짜와 함께 기록되어 있음(위 rationale 요약). v5 추가 파라미터: naive_permit_confirm, spat_remaining_bias_s, spat_flashing_from_biased, spat_flash_s, spat_bias_until_go_plus_s; vlm_state_node: release_strict, latency_match, min_period_s.
- 검출기: Grounding DINO tiny, 상충 = 횡단보도 사각형 거리 ≤ vehicle_radius_m 1.2 또는 ETA ≤ max(5 s, (10.6−x)/0.70+1); 정지(<0.5 m/s) 비횡단보도 차량은 비상충; static_iou_drop 0.3; warmup 1 s, min_hits 2, max_rate_hz 5, 지연 상한 max_latency_s 1.0(hold_latency로 벽시계 지연을 sim에 반영; v4 33,118건 중 134건 상한 도달).
- 신호: phase8 4현시 × 30 s = 120 s 주기, 보행 녹색 25 s(마지막 6 s 점멸 0.5 s 간격), SPaT 10 Hz(remaining = 녹색 종료까지, flashing 별도 플래그).