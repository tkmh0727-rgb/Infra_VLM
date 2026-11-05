# infra_vlm_isaacsim

인프라 카메라 + VLM으로 배송 로봇의 횡단보도 진입을 판단하는 연구 (Isaac Sim 본실험, 실제 교차로 검증).

- 답변은 한국어로. 커밋은 요청이 있을 때만. 프로세스는 PID로 종료 (`pkill -f` 금지).
- 실제 로봇 적용 설계와 인수인계: `docs/real_robot_handoff.md` (먼저 읽기)
- 실험 설계 (질문, 방식, 셀, 통계): `docs/experiment_design.md`
- 핵심 코드: `ros2_ws/scripts/crossing_manager.py` (판단·계약), `vlm_decision_node.py` + `vlm_context.py` (VLM, 프롬프트),
  `vlm_overlay.py` (시각 표시), `infra_detector_node.py` (M2+ 검출 기준선), 시험 실행 `scenarios/run_trial.py`, `run_campaign.py`
