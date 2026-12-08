#!/bin/bash
# VLM 서버 (llama.cpp llama-server, OpenAI 호환 /v1/chat/completions) 실행.
# Ollama의 qwen2.5-VL은 비전 버퍼를 7.35 GB 고정 예약해 8 GB GPU에 못 올라가서 llama.cpp를 씀 (2026-10-28).
# 모델 파일: /media/tupa/SAMSUNG/infra_vlm_data/vlm_models/<repo>/
#
#   scenarios/vlm_server.sh qwen3vl8b            # 기본 포트 8080, GPU 전체 오프로드
#   scenarios/vlm_server.sh qwen25vl7b 8081
#   NGL=30 scenarios/vlm_server.sh qwen3vl8b    # 8 GB GPU: Qwen3-VL-8B는 전부 올리면 이미지 처리 때 OOM (2026-10-28)
# 다른 PC의 GPU에서 띄울 때: HOST=0.0.0.0 scenarios/vlm_server.sh qwen3vl2b 8080  (같은 내부망에서만, 포트 방화벽 확인)
#   이 PC의 scenarios/common.yaml vlm_server.host에 그 PC 주소를 넣으면 실행기는 서버를 띄우지 않고 그 주소를 씀.
# 클라이언트: --server http://localhost:8080/v1/chat/completions  (모델 이름은 아무 값이나 됨, 기록용)
# Isaac과 동시에 쓰면 VRAM이 모자람 (Isaac 4.6~6.5 GB). 오프라인 평가는 Isaac을 끄고 실행.

set -e
MODEL=${1:-qwen3vl8b}
PORT=${2:-8080}
M=${VLM_MODELS:-/media/tupa/SAMSUNG/infra_vlm_data/vlm_models}
BIN=${LLAMA_SERVER:-$HOME/llama.cpp/build/bin/llama-server}

case $MODEL in
  qwen25vl7b) GGUF=$M/Qwen2.5-VL-7B-Instruct-GGUF/Qwen2.5-VL-7B-Instruct-Q4_K_M.gguf
              MMPROJ=$M/Qwen2.5-VL-7B-Instruct-GGUF/mmproj-Qwen2.5-VL-7B-Instruct-f16.gguf ;;
  qwen3vl8b)  GGUF=$M/Qwen3-VL-8B-Instruct-GGUF/Qwen3VL-8B-Instruct-Q4_K_M.gguf
              MMPROJ=$M/Qwen3-VL-8B-Instruct-GGUF/mmproj-Qwen3VL-8B-Instruct-F16.gguf ;;
  # 가벼운 모델 (지연 비교용, 2026-10-29): 8B와 같은 Q4_K_M + F16 mmproj
  qwen3vl4b)  GGUF=$M/Qwen3-VL-4B-Instruct-GGUF/Qwen3VL-4B-Instruct-Q4_K_M.gguf
              MMPROJ=$M/Qwen3-VL-4B-Instruct-GGUF/mmproj-Qwen3VL-4B-Instruct-F16.gguf ;;
  qwen3vl2b)  GGUF=$M/Qwen3-VL-2B-Instruct-GGUF/Qwen3VL-2B-Instruct-Q4_K_M.gguf
              MMPROJ=$M/Qwen3-VL-2B-Instruct-GGUF/mmproj-Qwen3VL-2B-Instruct-F16.gguf ;;
  *) echo "모델: qwen25vl7b | qwen3vl8b | qwen3vl4b | qwen3vl2b"; exit 1 ;;
esac

exec "$BIN" -m "$GGUF" --mmproj "$MMPROJ" --alias "$MODEL" \
  --host "${HOST:-127.0.0.1}" --port "$PORT" -ngl "${NGL:-99}" -c 4096 --jinja --no-webui "${@:3}"
