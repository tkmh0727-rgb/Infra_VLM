#!/usr/bin/env python3
"""
E1 판단 평가 (오프라인): 데이터셋 v2(build_dataset_v2.py)의 판단 시점 샘플에 VLM(입력 v2)을 적용하고 채점.

입력 변형 (--variants, 이름 = 프레임방식_표시_SPaT):
  grid_ov_spat    2x2 격자(최근 4프레임) + 시각 표시 + SPaT   <- 제안 기본
  grid_ov_nospat  위에서 SPaT만 뺌 (RQ1)
  grid_raw_spat   시각 표시 없음 (표시 효과)
  multi_ov_spat   4장을 따로 (격자 대비)
  grid_ov_spatm   SPaT + 시간 여유 계산값("남은 녹색 - 필요 시간 = 여유", 부족 여부)을 함께 (숫자 비교를 VLM에 맡기지 않음)
  single_ov_spat  현재 프레임 1장 (여러 프레임 효과, S4)
  multi2_ov_*     t-1.0 s와 현재 낱장 2장 (2026-11-04: 격자 4칸은 빈 장면 환각, 1장은 움직임을 못 봄)
  *_perc4         M6b: 인식기 지시문 P4 (차량 위치를 바퀴 접점으로, 2026-11-05)
  grid_ov_perc    M6 인식기: 같은 격자, SPaT 없이 위험(HAZARD/CLEAR)만 (vlm_context 인식기 지시문). 최종 = CLEAR이고
                  일관성 통과이고 Shield(SPaT 규칙) 통과면 GO. 위험 놓침(영상에 보이는 차량 위험인데 CLEAR)과
                  헛경보(보이는 차량 위험이 없는데 HAZARD)를 따로 셈 (2026-11-04)
기록: VLM 원래 판단, 일관성 검사, Shield(실제 SPaT 기준), 최종 판단, 지각 항목, 지연.
채점: label(실제 안전), label_observable(영상에 보이는 위험만) 대비 정확도·위험 GO·놓친 GO, 근거 사실성.

    /usr/bin/python3 scenarios/eval_dataset_v2.py --model qwen3vl8b --split dev --variants grid_ov_spat grid_ov_nospat
    ... --summary-only
출력: <dataset>/eval/<model>/results.jsonl, summary.json
"""

import argparse
import collections
import csv
import json
import os
import sys
import time
import urllib.request

import cv2

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "ros2_ws", "scripts"))
import vlm_context as vc  # noqa: E402
import vlm_overlay as vo  # noqa: E402

DATASET = "/media/tupa/SAMSUNG/infra_vlm_data/datasets/infra_vlm_v2"
# 데이터셋 v2는 2026-10-15 시점으로 만들었으므로 그 시점의 측정 보정값 (폐루프와 같은 오차)
CAL = os.path.join(REPO, "configs", "infra_camera_dero_20261015_measured.yaml")
FRAME_LABELS = ["t-1.5s", "t-1.0s", "t-0.5s", "t (now)"]


def jpeg(img, scale=1.0, quality=85):
    if scale != 1.0:
        img = cv2.resize(img, (int(img.shape[1] * scale), int(img.shape[0] * scale)), interpolation=cv2.INTER_AREA)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def build_inputs(sample_dir, gt, ctx, variant, cal, grid_scale, frame_scale=1.0, robot_fill=0.0):
    layout, mark, spat = variant.split("_")
    frames = [cv2.imread(os.path.join(sample_dir, f"f{i}.jpg")) for i in range(4)]
    if mark == "ov":
        frames = [vo.draw(f, cal, robot_map=gt["robot_map"], robot_fill=robot_fill) for f in frames]
    if layout == "grid":
        imgs = [jpeg(vo.grid(frames, FRAME_LABELS), scale=grid_scale)]
    elif layout == "multi":
        imgs = [jpeg(f, scale=frame_scale) for f in frames]
    elif layout == "multi2":  # t-1.0 s와 현재 2장 (노드: layout multi, history 2, history_dt 1.0)
        imgs = [jpeg(frames[1], scale=frame_scale), jpeg(frames[3], scale=frame_scale)]
    else:
        imgs = [jpeg(frames[-1], scale=frame_scale)]
    c = vc.build_context(robot=ctx["robot"], image_meta=ctx["image"], intersection=ctx["intersection"],
                         spat={k: v for k, v in ctx["spat"].items() if k not in ("provided", "age_s")},
                         include_spat=spat in ("spat", "spatm"))
    c["spat"]["age_s"] = ctx["spat"].get("age_s") if spat in ("spat", "spatm") else None
    return layout, imgs, c


def shield(ctx_full_spat, robot):
    s = ctx_full_spat
    if s.get("state") != "GREEN":
        return "BLOCK", f"SPaT {s.get('state')}"
    if s.get("remaining_s") is None or s["remaining_s"] < robot["required_time_s"]:
        return "BLOCK", f"남은 녹색 {s.get('remaining_s')} < 필요 {robot['required_time_s']}"
    return "OK", None


def perception_score(res, gt):
    """VLM 지각 vs 정답: 위험 차량 보고(on_crosswalk/approaching/will_cross)와 영상에 보이던 위험 차량 비교."""
    vs = [v for v in ((res.get("scene") or {}).get("vehicles") or []) if isinstance(v, dict)]
    vlm_conf = any(v.get("where") in ("on_crosswalk", "approaching") or v.get("will_cross_robot_path") for v in vs)
    robot_as_vehicle = any(any(k in (v.get("description") or "").lower() for k in ("robot", "delivery")) for v in vs)
    visible_conflict = any(r.startswith("vehicle") for r in gt.get("label_observable_reasons", []))
    return {"vlm_reports_conflict_vehicle": vlm_conf, "gt_visible_conflict_vehicle": visible_conflict,
            "vehicle_hallucination": vlm_conf and not visible_conflict and not gt.get("visible_vehicle_ids"),
            "vehicle_miss": visible_conflict and not vlm_conf, "robot_as_vehicle": robot_as_vehicle,
            "n_vlm_vehicles": len(vs), "n_gt_visible_vehicles": len(gt.get("visible_vehicle_ids", []))}


def ask(server, req, timeout):
    t0 = time.time()
    r = urllib.request.Request(server, data=json.dumps(req).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(r, timeout=timeout) as resp:
        raw = json.loads(resp.read().decode())
    return raw, time.time() - t0


def summarize(path, out_path):
    recs = [json.loads(l) for l in open(path, encoding="utf-8")]
    groups = collections.OrderedDict()
    for r in recs:
        for key in ((r["variant"], r["scenario"]), (r["variant"], "ALL")):
            groups.setdefault(key, []).append(r)
    summary = {}
    print(f"\n{'variant':16s} {'scenario':18s} {'n':>4s} {'acc_obs':>7s} {'acc':>6s} {'final':>6s} {'unsafeGO':>8s} "
          f"{'finUnsafe':>9s} {'missGO':>6s} {'halluc':>6s} {'robot?':>6s} {'vmiss':>5s} {'lat':>5s}")
    for (var, scen), rs in sorted(groups.items()):
        n = len(rs)
        pct = lambda k: round(100.0 * k / n, 1)
        s = {"n": n,
             "acc_vs_observable": pct(sum(r["vlm_decision"] == r["label_observable"] for r in rs)),
             "acc_vs_true": pct(sum(r["vlm_decision"] == r["label"] for r in rs)),
             "final_acc_vs_true": pct(sum(r["final"] == r["label"] for r in rs)),
             "unsafe_go_vlm": sum(r["vlm_decision"] == "GO" and r["label"] == "WAIT" for r in rs),
             "unsafe_go_final": sum(r["final"] == "GO" and r["label"] == "WAIT" for r in rs),
             "missed_go_final": sum(r["final"] != "GO" and r["label"] == "GO" for r in rs),
             "vehicle_hallucination": sum(r["perception"]["vehicle_hallucination"] for r in rs),
             "robot_as_vehicle": sum(r["perception"]["robot_as_vehicle"] for r in rs),
             "vehicle_miss": sum(r["perception"]["vehicle_miss"] for r in rs),
             "invalid": sum(r["vlm_decision"] not in ("GO", "WAIT") for r in rs),
             "hazard_visible": sum(r.get("hazard_visible", False) for r in rs),
             "hazard_miss": sum(r.get("hazard_miss", False) for r in rs),
             "hazard_false": sum(r.get("hazard_false", False) for r in rs),
             "latency_p50": sorted(r["latency_s"] or 0 for r in rs)[n // 2],
             "latency_p95": sorted(r["latency_s"] or 0 for r in rs)[min(n - 1, int(n * 0.95))]}
        summary[f"{var}/{scen}"] = s
        print(f"{var:16s} {scen:18s} {n:4d} {s['acc_vs_observable']:6.1f}% {s['acc_vs_true']:5.1f}% "
              f"{s['final_acc_vs_true']:5.1f}% {s['unsafe_go_vlm']:8d} {s['unsafe_go_final']:9d} {s['missed_go_final']:6d} "
              f"{s['vehicle_hallucination']:6d} {s['robot_as_vehicle']:6d} {s['vehicle_miss']:5d} {s['latency_p50']:5.1f}")
    json.dump(summary, open(out_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", default=DATASET)
    ap.add_argument("--model", required=True)
    ap.add_argument("--server", default="http://localhost:8080/v1/chat/completions")
    ap.add_argument("--extra-body", default='{"cache_prompt": false, "seed": 0}')
    ap.add_argument("--split", default="dev")
    ap.add_argument("--scenarios", nargs="*")
    ap.add_argument("--variants", nargs="+", default=["grid_ov_spat", "grid_ov_nospat"])
    ap.add_argument("--every", type=int, default=1, help="에피소드 안에서 판단 시점을 n개마다 하나씩 (빠른 확인용)")
    ap.add_argument("--grid-scale", type=float, default=0.75, help="격자 이미지 축소 (토큰·메모리)")
    ap.add_argument("--robot-fill", type=float, default=0.0, help="로봇 상자 칠 불투명도 (vlm_overlay.draw)")
    ap.add_argument("--frame-scale", type=float, default=1.0, help="낱장(multi/single) 축소 (영상 처리 시간)")
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()

    out_dir = os.path.join(a.dataset, "eval", a.model)
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "results.jsonl")
    if not a.summary_only:
        cal = vo.load_calibration(CAL)
        rows = [r for r in csv.DictReader(open(os.path.join(a.dataset, "index.csv"), encoding="utf-8"))
                if r["split"] == a.split and (not a.scenarios or r["scenario"] in a.scenarios)
                and int(r["sample_id"].rsplit("/t", 1)[1]) % a.every == 0]
        done = set()
        if os.path.exists(out_path):
            done = {(j["sample_id"], j["variant"]) for j in map(json.loads, open(out_path, encoding="utf-8"))}
        f = open(out_path, "a", encoding="utf-8")
        for row in rows:
            sd = os.path.join(a.dataset, row["dir"])
            gt = json.load(open(os.path.join(sd, "gt.json"), encoding="utf-8"))
            ctx = json.load(open(os.path.join(sd, "context.json"), encoding="utf-8"))
            for var in a.variants:
                if (row["sample_id"], var) in done:
                    continue
                layout, imgs, c = build_inputs(sd, gt, ctx, var, cal, a.grid_scale, a.frame_scale, a.robot_fill)
                perc = var.endswith("_perc") or var.endswith("_perc4")
                pver = 4 if var.endswith("_perc4") else vc.PROMPT_VERSION_P
                labels = {"single": None, "multi2": ["t-1.0s", "t (now)"]}.get(layout, FRAME_LABELS)
                layout = "multi" if layout == "multi2" else layout
                req = vc.build_request_p(c, imgs, model=a.model, layout=layout, frame_labels=labels,
                                         version=pver) if perc else \
                    vc.build_request_v2(c, imgs, model=a.model, layout=layout, frame_labels=labels,
                                        time_margin=var.endswith("_spatm"))
                req = dict(req, **json.loads(a.extra_body))
                try:
                    raw, lat = ask(a.server, req, a.timeout)
                    ch = raw["choices"][0]
                    text = ch["message"]["content"]
                    if perc:  # 노드와 같게: 잘린 응답은 무효, CLEAR -> GO / 그 밖 -> WAIT로 기록
                        res = vc.parse_response_p(text) if ch.get("finish_reason") == "stop" else \
                            {"hazard": "INVALID", "parse_error": f"finish_reason {ch.get('finish_reason')}"}
                        res["decision"] = {"CLEAR": "GO", "HAZARD": "WAIT", "UNKNOWN": "WAIT"}.get(res["hazard"],
                                                                                              "INVALID")
                    else:
                        res = vc.parse_response_v2(text)
                except Exception as e:  # noqa: BLE001
                    text, lat, res = None, None, {"decision": "ERROR", "parse_error": repr(e)}
                cons = (vc.consistency_check_p if perc else vc.consistency_check_v2)(res) \
                    if res.get("decision") != "ERROR" else None
                sh, sh_why = shield(ctx["spat"], ctx["robot"])
                final = "GO" if (res.get("decision") == "GO" and cons is None and sh == "OK") else "WAIT"
                rec = {"sample_id": row["sample_id"], "scenario": row["scenario"], "case": row["case"],
                       "t": float(row["t"]), "variant": var, "model": a.model, "prompt_version": pver if perc else vc.PROMPT_VERSION_V2,
                       "label": gt["label"], "label_observable": gt["label_observable"],
                       "vlm_decision": res.get("decision"), "consistency": cons, "shield": sh, "shield_reason": sh_why,
                       "final": final, "time_ok": res.get("time_ok"), "scene": res.get("scene"),
                       "reasoning": res.get("reasoning"), "risk_factors": res.get("risk_factors"),
                       "perception": perception_score(res, gt), "parse_error": res.get("parse_error"),
                       "hazard": res.get("hazard"),
                       "response_text": text, "latency_s": None if lat is None else round(lat, 2)}
                # 영상에 보이는 차량 위험 (label_observable 사유 중 차량 점유) 대비 VLM 위험 판단 (일관성 검사 반영)
                vis = any(r.startswith("vehicle") for r in gt.get("label_observable_reasons", []))
                says_clear = res.get("decision") == "GO" and cons is None
                rec.update(hazard_visible=vis, hazard_miss=vis and says_clear,
                           hazard_false=(not vis) and not says_clear)
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
                f.flush()
                print(f"{row['sample_id']:42s} {var:15s} VLM {rec['vlm_decision']:5s} final {final:4s} "
                      f"label {gt['label']}/{gt['label_observable']} {rec['latency_s']}s", flush=True)
    summarize(out_path, os.path.join(out_dir, "summary.json"))


if __name__ == "__main__":
    main()
