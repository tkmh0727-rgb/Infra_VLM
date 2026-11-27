#!/usr/bin/env python3
"""
같은 교차로 영상에서 검출기와 VLM의 결과를 나란히 그린다 (2026-11-09).

H/HX 시험(검출기 + VLM 거부권)은 거부권 요청 영상(perception_veto/frames, 원본 640x360 *_raw.jpg)과 같은 시각의
검출 결과(perception/detections.jsonl)를 남긴다. 요청마다 한 장:
  - 주황/빨강: 검출기 상자 (빨강 = 횡단보도 위 정지 물체로 쓰인 것), 회색 = 로봇으로 버린 상자
  - 청록: VLM 위치 찾기 (--ground일 때 오프라인으로 물음). 상자 아래 가운데를 검출기와 같은 보정·규칙
    (infra_perception.detection_to_ground -> path_blocked)으로 지면에 내려 통로 막힘을 판정
  - 아래 글: 검출기 판정, 시험 당시 VLM 거부권 답, VLM 위치 찾기 판정

    python3 scenarios/compare_det_vlm.py TRIAL_DIR [TRIAL_DIR ...] --out OUT_DIR [--per-trial 3] [--ground]
"""
import argparse
import base64
import bisect
import io
import json
import os
import re
import sys
import urllib.request

import yaml
from PIL import Image, ImageDraw, ImageFont

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(REPO, "ros2_ws", "scripts"))
import infra_perception as ip  # noqa: E402
import vlm_overlay as vo  # noqa: E402



def trial_calibration(trial):
    """시험이 쓴 측정 보정값 (camera_view가 시험 폴더에 남김). 없으면 2026-11-09 이전 시험이므로 그때 시점."""
    p = os.path.join(trial, "calibration_measured.yaml")
    return vo.load_calibration(p if os.path.exists(p) else
                               os.path.join(REPO, "configs", "infra_camera_dero_20261015_measured.yaml"))

CW = yaml.safe_load(open(os.path.join(REPO, "configs", "dero_intersection_map.yaml"), encoding="utf-8"))["crosswalks"]["CW_N"]
CROSSWALK = (*CW["x_range"], *CW["y_range"])
# infra_detector_node 기본값과 같게
CONE_DEPTH, CONE_RADIUS, NEED_GAP = 0.15, 0.2, 0.7 + 0.2
FONT = "/usr/share/fonts/truetype/nanum/NanumSquare_acR.ttf"

# "목록으로 모두"라고만 하면 한 개만 내거나(2026-11-09 S1·S3), 등간격으로 지어냄 -> 먼저 세게 함
GROUND_PROMPT = (
    "How many separate objects (cones, boxes, parcels, bags, debris, barriers) are lying on the zebra crosswalk? "
    "First count them, then output each one's bbox_2d in JSON: "
    '{"count": N, "objects": [{"label": ..., "bbox_2d": [x1, y1, x2, y2]}]}. '
    "Do not include vehicles, people or the black robot at the lower right.")


def ask_ground(url, jpeg_bytes, model="qwen3vl8b"):
    req = {"model": model, "temperature": 0.0, "max_tokens": 600, "seed": 0, "cache_prompt": False,
           "messages": [{"role": "user", "content": [
               {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," +
                                                   base64.b64encode(jpeg_bytes).decode("ascii")}},
               {"type": "text", "text": GROUND_PROMPT}]}]}
    hreq = urllib.request.Request(url, json.dumps(req).encode(), {"Content-Type": "application/json"})
    txt = json.load(urllib.request.urlopen(hreq, timeout=120))["choices"][0]["message"]["content"]
    m = re.search(r"\{.*\}", txt, re.S)
    try:
        items = json.loads(m.group(0)).get("objects") or [] if m else []
    except (json.JSONDecodeError, AttributeError):
        items = []
    return [it for it in items if isinstance(it, dict) and len(it.get("bbox_2d") or []) == 4], txt


def to_pixels(b, W, H):
    """Qwen3-VL 상자 좌표는 0-1000 정규화."""
    return [b[0] * W / 1000, b[1] * H / 1000, b[2] * W / 1000, b[3] * H / 1000]


def ground_blocked(cal, boxes_px):
    pts = []
    for b in boxes_px:
        w = ip.detection_to_ground(cal, b, CONE_DEPTH)
        if w is not None:
            pts.append(ip.world_to_map(cal, *w))
    blocked, gap = ip.path_blocked(pts, CROSSWALK, CONE_RADIUS, NEED_GAP)
    return blocked, gap, pts


def pick_requests(trial, n):
    out = []
    for line in open(os.path.join(trial, "logs", "perception_veto", "requests.jsonl"), encoding="utf-8"):
        r = json.loads(line)
        res = r.get("result") or {}
        ctx = res.get("context") or {}
        if ctx.get("robot", {}).get("state") in ("WAIT", "HOLD") and (res.get("timing") or {}).get("image_stamp_s"):
            out.append(r)
    if n and len(out) > n:   # 앞·중간·뒤 고르게
        out = [out[round(i * (len(out) - 1) / (n - 1))] for i in range(n)] if n > 1 else out[:1]
    return out


def draw_box(d, b, color, label, font, width=2):
    d.rectangle(b, outline=color, width=width)
    d.text((b[0], max(0, b[1] - 13)), label, fill=color, font=font)


def render(trial, rec, det, ground, out_path):
    seq = rec["seq"]
    img = Image.open(os.path.join(trial, "logs", "perception_veto", "frames", f"{seq:05d}_3_raw.jpg")).convert("RGB")
    W, H = img.size
    small = ImageFont.truetype(FONT, 12)
    text_f = ImageFont.truetype(FONT, 14)
    d = ImageDraw.Draw(img)
    h = det["hazard"] if det else {}
    obstacle_ids = {(round(o["x"], 1), round(o["y"], 1)) for o in h.get("obstacles") or []}
    for x in (det or {}).get("detections", []):
        if x.get("robot"):
            draw_box(d, x["box"], (150, 150, 150), "robot", small, 1)
            continue
        on_cw = x.get("map") and ip._rect_dist(*x["map"], CROSSWALK) <= CONE_RADIUS and x["cls"] != "vehicle"
        color = (230, 40, 40) if on_cw else (255, 150, 0)
        draw_box(d, x["box"], color, f"DET {x['label']} {x['score']:.2f}", small)
    if ground is not None:
        for it in ground["items"]:
            draw_box(d, to_pixels(it["bbox_2d"], W, H), (0, 220, 255), f"VLM {it.get('label', '?')}", small)
    res = rec["result"]
    sc = res.get("scene") or {}
    lines = [
        f"{os.path.basename(trial)}  요청 {seq}",
        f"검출기: 횡단보도 위 정지 물체 {len(h.get('obstacles') or [])}개, 통로 막힘 "
        f"{'예' if h.get('path_blocked') else '아니오'} (최대 틈 {h.get('max_gap_m')} m) -> "
        f"{'위험' if h.get('crosswalk_conflict') else '위험 없음'}",
        f"VLM 거부권 (시험 당시): {res.get('hazard')}, 물체가 통로 막음 "
        f"{'예' if sc.get('path_blocked_by_objects') else '아니오'} | {str(res.get('reasoning'))[:70]}",
    ]
    if ground is not None:
        gap = ground["gap"]
        lines.append(f"VLM 위치 찾기 + 같은 기하 규칙: 물체 {len(ground['items'])}개, 통로 막힘 "
                     f"{'예' if ground['blocked'] else '아니오'} (최대 틈 {None if gap is None else round(gap, 2)} m)")
    panel = Image.new("RGB", (W, 22 + 20 * len(lines)), (255, 255, 255))
    pd = ImageDraw.Draw(panel)
    for i, s in enumerate(lines):
        pd.text((8, 8 + 20 * i), s, fill=(0, 0, 0), font=text_f)
    out = Image.new("RGB", (W, H + panel.height), (255, 255, 255))
    out.paste(img, (0, 0))
    out.paste(panel, (0, H))
    out.save(out_path)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trials", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--per-trial", type=int, default=3)
    ap.add_argument("--ground", action="store_true", help="VLM 위치 찾기를 오프라인으로 물음")
    ap.add_argument("--url", default="http://143.248.187.27:8080/v1/chat/completions")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    summary = []
    for trial in a.trials:
        dets = [json.loads(l) for l in open(os.path.join(trial, "logs", "perception", "detections.jsonl"),
                                            encoding="utf-8")]
        dets.sort(key=lambda x: x["image_stamp_s"])
        stamps = [x["image_stamp_s"] for x in dets]
        for rec in pick_requests(trial, a.per_trial):
            t = rec["result"]["timing"]["image_stamp_s"]
            i = bisect.bisect_right(stamps, t + 1e-3) - 1
            det = dets[i] if i >= 0 and t - stamps[i] <= 1.0 else None
            ground = None
            if a.ground:
                raw = os.path.join(trial, "logs", "perception_veto", "frames", f"{rec['seq']:05d}_3_raw.jpg")
                jpeg = open(raw, "rb").read()
                W, H = Image.open(io.BytesIO(jpeg)).size
                items, txt = ask_ground(a.url, jpeg)
                blocked, gap, pts = ground_blocked(trial_calibration(trial), [to_pixels(it["bbox_2d"], W, H) for it in items])
                ground = {"items": items, "blocked": blocked, "gap": gap, "points": pts, "raw": txt}
            name = f"{os.path.basename(trial)}_{rec['seq']:03d}.png"
            render(trial, rec, det, ground, os.path.join(a.out, name))
            row = {"trial": os.path.basename(trial), "seq": rec["seq"],
                   "det_blocked": bool(det and det["hazard"].get("path_blocked")),
                   "det_obstacles": len((det or {}).get("hazard", {}).get("obstacles") or []),
                   "veto": rec["result"].get("hazard"),
                   "veto_blocked": (rec["result"].get("scene") or {}).get("path_blocked_by_objects")}
            if ground:
                row.update(vlm_n=len(ground["items"]), vlm_blocked=ground["blocked"], vlm_gap=ground["gap"],
                           vlm_points=[[round(x, 2), round(y, 2)] for x, y in ground["points"]])
            summary.append(row)
            print(json.dumps(row, ensure_ascii=False), flush=True)
    with open(os.path.join(a.out, "summary.jsonl"), "w", encoding="utf-8") as f:
        for r in summary:
            f.write(json.dumps(r, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
