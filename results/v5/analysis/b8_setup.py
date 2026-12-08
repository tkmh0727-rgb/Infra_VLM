"""B8: 재현 정보 setup.md 생성 — 하드웨어/소프트웨어, VLM 서버, 검출기, 지시문 원문(M3 P5 / M4 P6 / M5 open_v2), 조건 정의표, 임계값 표(v4 contract)."""
import json, os, re, subprocess, sys, yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "ros2_ws", "scripts")); sys.path.insert(0, os.path.join(REPO, "scenarios"))


def sh(cmd):
    try:
        return subprocess.check_output(cmd, shell=True, text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "?"


def main():
    import vlm_context as vc
    import u_state_probe as up
    md = ["# 재현 정보 (setup.md, 2026-11-28 작성; v4 본실험과 v5 추가 실험 공통)", ""]
    cpu = sh("lscpu | grep 'Model name' | sed 's/.*: *//'")
    gpu = sh("nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader")
    ram = sh("free -g | awk '/Mem:/{print $2}'")
    osv = sh("lsb_release -ds 2>/dev/null"); kern = sh("uname -r")
    rosv = sh("dpkg -l ros-humble-ros-base | tail -1 | awk '{print $3}'")
    pyv = sh("python3 --version"); torchv = sh("python3 -c 'import torch;print(torch.__version__)'"); trv = sh("python3 -c 'import transformers;print(transformers.__version__)'")
    md += ["## 하드웨어·소프트웨어", "",
           "| 항목 | 값 | 근거 |", "|---|---|---|",
           f"| 실험 PC CPU | {cpu} | lscpu |",
           f"| 실험 PC GPU | {gpu} | nvidia-smi |",
           f"| 실험 PC RAM | {ram} GB | free |",
           f"| OS / 커널 | {osv} / {kern} | |",
           "| Isaac Sim | 5.0.0 (isaacsim.exp.full-5.0.0, conda env env_isaaclab, Python 3.11) + isaac.sim.mcp_extension 0.4.1 | Isaac 기동 로그 |",
           f"| ROS 2 | Humble ({rosv}), rmw_fastrtps_cpp, ROS_DOMAIN_ID 42 | dpkg, launch_isaac.sh |",
           "| 로봇 스택 | FAST-LIO(Ouster) + tf_relay(ICP 정렬) + Nav2 (nav2_isaacsim_crossing.yaml: 최고 0.8 m/s, 가속 1.0, 감속 1.0 m/s²) | run_crossing_demo.sh, configs/ |",
           f"| Python/torch (실험 PC) | {pyv} / torch {torchv} / transformers {trv} | |",
           "| 검출기 | Grounding DINO tiny (IDEA-Research/grounding-dino-tiny, HF transformers) — 원격 추론 서버 scenarios/det_server.py (143.248.187.27:8090) | infra_detector_node.py model_id, common.yaml det_server |",
           "| VLM | Qwen3-VL-8B-Instruct, GGUF Q4_K_M, llama.cpp server build b12099-bee23322f, n_ctx 4096, 4 slots; temperature 0.0, seed 0 (M3/M4 cache_prompt true), max_tokens 700 (M3/M4) / 300 (M5), JSON 스키마 응답 | result.json vlm_server, run_crossing_demo.sh, vlm_context.py, vlm_state_node.py |",
           "| VLM/검출 서버 하드웨어 | 원격 Windows PC, GPU RTX 5070 (common.yaml 주석 2026-11-04; 사용자 확인 필요) — 2026-11-27 측정: 프롬프트 978 tok/s, 생성 ~100 tok/s | common.yaml, 수동 측정 |",
           "| 실시간 계수 | sim/wall ≈ 0.16–0.21 (사건 구간), 기록 구간 전체 기준 0.10–0.16 (v4); v5부터 result.json rtf_est 기록 | B8 측정, run_trial.py |", ""]
    md += ["## VLM 지시문 원문", "", "### M3 (P5, vlm_context.SYSTEM_PROMPT_P5)", "", "```", vc.SYSTEM_PROMPT_P5, "```", "",
           "응답 스키마(P5): " + json.dumps(vc.OUTPUT_SCHEMA_P5, ensure_ascii=False)[:1500], "",
           "### M4 (P6, vlm_context.SYSTEM_PROMPT_P6; 텍스트에 검출기 트랙 기하 설명이 덧붙음)", "", "```", vc.SYSTEM_PROMPT_P6, "```", "",
           "### M5 (open_v2, scenarios/u_state_probe.PROMPT_OPEN_V2)", "", "```", up.PROMPT_OPEN_V2, "```", "",
           "- 일관성 검사(M3/M4, vlm_context.consistency_check_p): CLEAR인데 횡단보도 위 차량 / 진입 행동(will_proceed, turning_across_crosswalk) / 로봇 경로 교차 / 통로·시야 가림을 보고하면 HAZARD; P6에서 근거 없는 HAZARD는 UNKNOWN.",
           "- M5 행동→판단: do_not_cross→HAZARD, proceed·proceed_with_caution→CLEAR, cannot_tell·파싱 실패→UNKNOWN(거부권 없음). v4 해제: 비차단 응답 3회 연속. v5: 그중 UNKNOWN·같은 영상 반복 제외(release_strict).", ""]
    # 조건 정의표
    md += ["## 조건 정의 (scenarios/*.yaml)", ""]
    for f in ("t_timing.yaml", "g_conflict.yaml", "l_late.yaml", "u_open.yaml"):
        sc = yaml.safe_load(open(os.path.join(REPO, "scenarios", f), encoding="utf-8"))
        cond = sc["condition"]
        md += [f"### {sc['scenario']} ({f})", "", f"- 경우: {sc['situation']['cases']}",
               f"- 공통 시계 시작(episode_preroll_s): {sc.get('episode_preroll_s')} (경우별: {cond.get('episode_preroll_s')})",
               f"- 무작위(반복 번호별 공유 {sc.get('randomize_shared_across_cases')}): {sc.get('randomize')}",
               f"- 로봇 출발 흔들림: {sc.get('start_pose_jitter')}",
               f"- 차량/표지: {json.dumps(sc.get('actors'), ensure_ascii=False)[:1800]}",
               f"- 경우별 덮어씀: {json.dumps(cond.get('apply'), ensure_ascii=False)[:1200]} / apply_after: {json.dumps(cond.get('apply_after'), ensure_ascii=False)[:600]}", ""]
    md += ["- 시드: pair_seed = '<scenario>|<label>|rep<n>' 문자열에서 무작위값을 뽑아 같은 반복 번호면 모든 방법이 같은 차량 시각·속도·표지 위치를 공유 (run_trial.py).", ""]
    # 임계값 표 (v4 contract)
    c = contract(jsonl(os.path.join(V4, "G_conflict", "GG1_conflict_M2_rep1", "logs", "events.jsonl")))
    rationale = {"commit_x": "횡단보도 시작 3.63 − 로봇 앞 0.65 − 제동 여유 0.5 (crossing_manager.py 주석)", "clear_x": "횡단보도 끝 9.83 + 로봇 뒤 0.68 + 0.09",
                 "nominal_speed_mps": "Nav2 출발~횡단 실측 14.1 s / 9.8 m (2026-10-29)", "safety_margin_s": "실행 계약 여유 5 s (설계값)", "green_hold_s": "카메라 녹색 1 s 유지 (오검출 방지)",
                 "spat_timeout_s": "SPaT 10 Hz 방송 끊김 판정 1 s", "hazard_timeout_s": "검출 보고 끊김 1 s", "hazard_max_image_age_s": "검출 영상 유효 기간 4 s (2026-11-09 3→4: M3 응답 2회가 3 s 넘김)",
                 "veto_max_image_age_s": "M5 12 s (1080p 3 s 벽시계 주기, M4 4 s)", "permit_confirm": "서로 다른 영상 허가 2회", "block_flashing": "점멸 녹색은 P 거짓",
                 "yield_distance_m": "횡단 중 양보 거리 (로봇 앞 0.65 + 차량 반폭 + 여유)", "clear_margin_s": "횡단 중 빨리 건너기 예측 여유 2 s", "min_speed_est": "기준 속도의 75%",
                 "commit_margin_m": "0.8 m/s 제동 거리 0.32 m + 지연", "abort_recheck": "확정선 전 재검사 (v5 M2nr은 False)", "veto_required": "M5: 신선한 의미 보고 없으면 WAIT"}
    rows = [dict(param=k, value=json.dumps(v, ensure_ascii=False), rationale=rationale.get(k, "")) for k, v in sorted(c.items())]
    md += ["## 임계값 표 (v4 contract, GG1_conflict_M2_rep1 events.jsonl 첫 줄; 방법별로 다른 키는 decision_mode/hazard_source/hazard_topic/veto_*/yield_topic)", "",
           md_table(rows, ["param", "value", "rationale"]), "",
           "- 조정 이력은 crossing_manager.py 파라미터 주석에 날짜와 함께 기록되어 있음(위 rationale 요약). v5 추가 파라미터: naive_permit_confirm, spat_remaining_bias_s, spat_flashing_from_biased, spat_flash_s, spat_bias_until_go_plus_s; vlm_state_node: release_strict, latency_match, min_period_s.",
           "- 검출기: Grounding DINO tiny, 상충 = 횡단보도 사각형 거리 ≤ vehicle_radius_m 1.2 또는 ETA ≤ max(5 s, (10.6−x)/0.70+1); 정지(<0.5 m/s) 비횡단보도 차량은 비상충; static_iou_drop 0.3; warmup 1 s, min_hits 2, max_rate_hz 5, 지연 상한 max_latency_s 1.0(hold_latency로 벽시계 지연을 sim에 반영; v4 33,118건 중 134건 상한 도달).",
           "- 신호: phase8 4현시 × 30 s = 120 s 주기, 보행 녹색 25 s(마지막 6 s 점멸 0.5 s 간격), SPaT 10 Hz(remaining = 녹색 종료까지, flashing 별도 플래그)."]
    open(os.path.join(OUT, "setup.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:3000])


if __name__ == "__main__":
    main()
