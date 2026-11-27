# 0단계 데이터 확인 (data_check.md, 2026-11-27)

경로 약어: DATA = /media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-16-v4/ (본실험 928 시험 = 비교 780 + 참조 G 148; 시험 폴더 `<군>/<셀>_<방법>_rep<n>/`, `.prev-*` 8개는 재시도 잔재로 제외). REPO = /home/tupa/infra_vlm_isaacsim (태그 v4-paper = 커밋 b9f9c1f, v4 당시 작업본). 요약 CSV = REPO/results/v4/trials_all.csv (928행).

| 항목 | 상태 | 경로 | 메모 |
|---|---|---|---|
| D1 참조 148회 시행별 결과 | 있음 | DATA/*/<셀>_G_rep*/result.json (committed, category, entry_delay_s, green_left_at_entry_s), timeseries.csv | 확정선 통과 시각 = timeseries gt_x ≥ commit_x(2.48) 첫 행. 148 = T 50 + G 50 + L 40 + U 8 |
| D2 780회 시행별 결과 | 있음 | 위와 같음; results/v4/trials_all.csv | 표에 없는 셀(T1–T2, L3–L4 M0–M2, G M0/M1)도 모두 있음 |
| D3 정답 위치·확정선 통과·SPaT 시계열·정답 차량 이탈 | 있음 | timeseries.csv (0.2 s: est/gt x,y, gt_vx, spat_state/remaining/flashing, cam_state, manager_status); logs/events.jsonl gt_tick (≈0.117 s: 차량 x,y,yaw,speed,in_crosswalk,conflict,camera.visible_frac,robot_view.occluded_frac) | 정답 차량 이탈 = gt_tick in_crosswalk 참→거짓, 또는 result.json vehicle.pet_occ[id].veh [진입, 이탈] |
| D4 M5 질의별 응답·차단/해제·해제 카운터 | 있음/부분 | logs/perception_veto/requests.jsonl (state, raw_hazard, vlm_hazard, description, reason, confidence, 시각); events.jsonl decision_tick (veto_hazard, veto_image_age_s, reason "해제 확인 중 k/3") | v4에는 카운터 필드 없음(문자열에서 복원). v5부터 requests에 clear_streak/blocked/publish_s, events.jsonl에 veto_event 행 |
| D5 M5 입력 ROI 영상 | 있음 | logs/perception_veto/frames/<seq>.jpg | 1080p (800,150)-(1760,690) → 2배 확대 1920×1080 JPEG 실제 전송본. 자르기 전 원본 없음 |
| D6 M3 원응답·일관성 덮어쓰기 | 있음 | logs/perception/requests.jsonl: response_raw(원문), result.hazard(원응답), result.consistency(사유) | 덮어쓴 발행값은 publish_hazard에서 생성(vlm_decision_node.py:410-433, 454-495); decision_tick hazard_conflict로 확인 |
| D7 취소→정지 | 있음 | events.jsonl event(to=HOLD) + t7_crossing.log WARN + timeseries gt_x/gt_vx | results/v5/cancel_stop_v4.md: 94건, 정지 지연 중앙값 0.4 s, 이동 0.13 m |
| D8 실시간 계수·검출 상한 | 부분/있음 | result.json wall_s + timeseries; detections.jsonl latency_clamped | RTF 직접 기록 없음(v5부터 rtf_est). 상한 도달 134/33,118건(0.4 %) |
| D9 VLM 모델·디코딩·지시문 | 부분 | result.json vlm_server; vlm_context.py, u_state_probe.py; results/v5/setup.md | 서버 GPU는 설정 주석(RTX 5070)만, 사용자 확인 필요 |
| D10 조건 정의·시드 | 있음 | scenarios/{t_timing,g_conflict,l_late,u_open}.yaml, result.json randomized/pair_seed/jitter | setup.md 조건 정의표 |
| D11 SPaT 잔여시간 정의 | 있음 | phase8_traffic_light_phases.py:140-143, crossing_manager.py:344-360 | 녹색 종료까지(점멸 6 s 포함), 점멸은 별도 플래그로 P 거짓 |
| D12 U군 문구 | 있음 | assests/signs_v2/*.png, index.tsv, make_sign_textures_v2.py | 8문구 = 개발 4(D1 BLOCK, D2 PASS, D3 PASS, D6 BLOCK) + 시험 4(T3 PASS, T4 BLOCK, T5 PASS, T6 BLOCK). v5 새 문구 4(N1·N2 BLOCK, N3·N4 PASS) 추가 |

시행 로그 형식: 시험 1회 = 폴더 1개에 config.yaml(적용 설정 전체·git), result.json, timeseries.csv(0.2 s), situation.md, calibration_measured.yaml, logs/events.jsonl(contract → decision_tick 0.2 s / event / gt_tick ≈0.117 s), logs/t1…t8.log, logs/perception/detections.jsonl, logs/perception/requests.jsonl+frames (M3), logs/perception_veto/requests.jsonl+frames (M4·M5). 시각은 모두 시뮬레이션 시각.
