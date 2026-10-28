#!/bin/bash
# 저장된 장면(영상 + context)에 대해 VLM 오프라인 평가 일괄 실행: SPaT 유무 비교 + 잔여시간 sweep.
# 서버 하나(scenarios/vlm_server.sh)를 띄운 상태에서 실행. 결과: <out_dir>/<tag>_ablation.jsonl, <tag>_sweep.jsonl
#
#   scenarios/run_vlm_eval.sh qwen25vl7b /media/tupa/SAMSUNG/infra_vlm_data/vlm_eval/20261028
# 장면 목록: <out_dir>/scenes/*/seed.jsonl (vlm_decision_node log_dir 기록에서 한 줄)

set -e
TAG=$1
OUT=$2
SERVER=${SERVER:-http://localhost:8080/v1/chat/completions}
EXTRA=${EXTRA:-'{"cache_prompt": false, "seed": 0}'}   # llama.cpp: 같은 입력 -> 같은 출력
REPEATS=${REPEATS:-3}
REMAINING=${REMAINING:-"10 15 20 25 28 30 35 45"}
R=$(cd "$(dirname "$0")/.." && pwd)

for seed in "$OUT"/scenes/*/seed.jsonl; do
  echo "== $(basename "$(dirname "$seed")")"
  /usr/bin/python3 "$R/scenarios/vlm_offline_eval.py" --requests "$seed" --exp ablation --robot-state WAIT \
    --server "$SERVER" --model "$TAG" --repeats "$REPEATS" --extra-body "$EXTRA" --out "$OUT/${TAG}_ablation"
  # shellcheck disable=SC2086
  /usr/bin/python3 "$R/scenarios/vlm_offline_eval.py" --requests "$seed" --exp sweep --remaining $REMAINING \
    --robot-state WAIT --server "$SERVER" --model "$TAG" --repeats 1 --extra-body "$EXTRA" --out "$OUT/${TAG}_sweep"
done
