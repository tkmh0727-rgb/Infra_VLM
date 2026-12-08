#!/usr/bin/env python3
"""
M2+ 검출기(Grounding DINO Tiny) 추론 서버. VLM 서버(vlm_server.sh)와 같은 GPU PC에서 띄우면
시뮬레이션 PC(8 GB GPU, Isaac이 대부분 사용)에서 인식 모델을 돌리지 않아도 된다 (2026-11-04: Isaac 시험 중
5.4 GB + 데스크톱 0.9 GB라 검출기 1.2 GB도 GPU 메모리 부족). ROS 의존 없음.

    HOST=0.0.0.0 /usr/bin/python3 scenarios/det_server.py --port 8090
    POST /detect  본문: JPEG 바이트, 헤더 X-Prompt(선택)  ->  {"detections": [{"label", "score", "box"}], "infer_s"}
    GET  /health  -> {"status": "ok", "model", "device"}

infra_detector_node.py에 -p server_url:=http://<주소>:8090/detect 를 주면 이 서버로 추론한다.
"""

import argparse
import io
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import torch
from PIL import Image
from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor

DEFAULT_PROMPT = "car. truck. bus. van. traffic cone. barrier."


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=os.environ.get("HOST", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--model", default="IDEA-Research/grounding-dino-tiny")
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--input-size", type=int, nargs=2, default=[800, 1333],
                    help="전처리 짧은·긴 변 (기본은 모델 학습 크기. GPU 메모리가 모자라면 360 640)")
    ap.add_argument("--box-threshold", type=float, default=0.3)
    ap.add_argument("--text-threshold", type=float, default=0.25)
    a = ap.parse_args()

    proc = AutoProcessor.from_pretrained(a.model, size={"shortest_edge": a.input_size[0],
                                                        "longest_edge": a.input_size[1]})
    model = AutoModelForZeroShotObjectDetection.from_pretrained(a.model).to(a.device).eval()
    lock = threading.Lock()

    def detect(jpg, prompt):
        img = Image.open(io.BytesIO(jpg)).convert("RGB")
        t = time.time()
        with lock:
            inp = proc(images=img, text=prompt, return_tensors="pt").to(a.device)
            with torch.no_grad(), torch.autocast("cuda", dtype=torch.float16, enabled=a.device == "cuda"):
                out = model(**inp)
            out.logits, out.pred_boxes = out.logits.float(), out.pred_boxes.float()
            r = proc.post_process_grounded_object_detection(
                out, inp["input_ids"], threshold=a.box_threshold, text_threshold=a.text_threshold,
                target_sizes=[img.size[::-1]])[0]
        labels = r.get("text_labels", r["labels"])
        return {"detections": [{"label": str(l), "score": round(s, 3), "box": [round(v, 1) for v in b]}
                               for s, l, b in zip(r["scores"].tolist(), labels, r["boxes"].tolist())],
                "infer_s": round(time.time() - t, 3)}

    class H(BaseHTTPRequestHandler):
        def _send(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/health":
                self._send(200, {"status": "ok", "model": a.model, "device": a.device, "input_size": a.input_size})
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self):
            if self.path != "/detect":
                return self._send(404, {"error": "not found"})
            jpg = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            try:
                self._send(200, detect(jpg, self.headers.get("X-Prompt") or DEFAULT_PROMPT))
            except Exception as e:  # noqa: BLE001
                self._send(500, {"error": repr(e)})

        def log_message(self, *_):
            pass

    print(f"[det_server] {a.model} on {a.device}, input {a.input_size}, http://{a.host}:{a.port}", flush=True)
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()


if __name__ == "__main__":
    main()
