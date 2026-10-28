#!/usr/bin/env python3
"""
데이터셋(scenarios/build_dataset.py 출력)에 VLM 적용 + 채점. 요청 형식은 실시간 노드와 같은 vlm_context.

샘플마다 같은 영상·로봇 상태로 SPaT 제공(with_spat) / 미제공(without_spat) 두 번 요청하고 기록:
  VLM 원래 판단, Shield(실제 SPaT로 재검사) 후 최종 판단, 정답(label: 실제 안전 기준,
  label_observable: 영상에 보이는 위험만), VLM이 말한 차량 vs 정답 차량(화면 안) 비교, 지연.

    /usr/bin/python3 scenarios/eval_dataset.py /media/tupa/SAMSUNG/infra_vlm_data/datasets/infra_vlm_v1 \\
        --model qwen3vl8b [--server http://localhost:8080/v1/chat/completions] [--only D1_turning_vehicle]
출력: <dataset>/eval/<model>/results.jsonl (한 줄 = 샘플 × 변형), summary.json, 화면에 요약 표
    --summary-only   요청 없이 기존 results.jsonl로 요약만 다시 계산
"""

import argparse
import collections
import csv
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros2_ws", "scripts"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlm_context as vc  # noqa: E402
from vlm_offline_eval import ask, shield  # noqa: E402

VARIANTS = ("with_spat", "without_spat")


def vlm_vehicle_conflict(res):
    """VLM이 횡단보도 위/접근 중 차량을 보고했는가."""
    vs = res.get("vehicles") or []
    return any(isinstance(v, dict) and v.get("position") in ("on_crosswalk", "approaching_crosswalk") for v in vs)


def evaluate(a, rows, out_path):
    done = set()
    if os.path.exists(out_path):
        for l in open(out_path, encoding="utf-8"):
            r = json.loads(l)
            done.add((r["sample_id"], r["variant"]))
    out = open(out_path, "a", encoding="utf-8")
    lab = None
    for row in rows:
        sdir = os.path.join(a.dataset, row["dir"])
        ctx0 = json.load(open(os.path.join(sdir, "context.json"), encoding="utf-8"))
        gt = json.load(open(os.path.join(sdir, "gt.json"), encoding="utf-8"))
        lab = gt["label_rule"]
        jpg = open(os.path.join(sdir, "image.jpg"), "rb").read()
        spat = {k: v for k, v in ctx0["spat"].items() if k not in ("provided", "age_s")}
        for var in VARIANTS:
            if (row["sample_id"], var) in done:
                continue
            ctx = vc.build_context(robot=ctx0["robot"], image_meta=ctx0["image"], intersection=ctx0["intersection"],
                                   spat=spat, include_spat=(var == "with_spat"))
            req = dict(vc.build_request(ctx, jpg, model=a.model), **json.loads(a.extra_body))
            try:
                raw, lat = ask(a.server, req, a.timeout)
                text = raw["choices"][0]["message"]["content"]
                res = vc.parse_response(text)
            except Exception as e:  # noqa: BLE001
                text, lat, res = None, None, {"decision": "ERROR", "parse_error": repr(e)}
            sh, sh_why = shield(spat, ctx["robot"], lab["safety_margin_s"], lab["clear_margin_m"])
            final = "GO" if (res.get("decision") == "GO" and sh == "OK") else "WAIT"
            gt_seen = [v for v in gt["vehicles"] if v["conflict"] and (v.get("camera") or {}).get("in_view")]
            rec = {"sample_id": row["sample_id"], "scenario": row["scenario"], "variant": var, "model": a.model,
                   "label": gt["label"], "label_observable": gt["label_observable"],
                   "vlm_decision": res.get("decision"), "shield": sh, "shield_reasons": sh_why, "final": final,
                   "vlm_vehicle_conflict": vlm_vehicle_conflict(res), "gt_vehicle_conflict_in_view": bool(gt_seen),
                   "crosswalk_clear": res.get("crosswalk_clear"), "vehicles": res.get("vehicles"),
                   "scene_description": res.get("scene_description"), "reasoning": res.get("reasoning"),
                   "risk_factors": res.get("risk_factors"), "confidence": res.get("confidence"),
                   "parse_error": res.get("parse_error"), "response_text": text,
                   "latency_s": None if lat is None else round(lat, 2),
                   "prompt_version": vc.PROMPT_VERSION, "condition": gt["condition"],
                   "signal_true": gt["signal_true"]}
            out.write(json.dumps(rec, ensure_ascii=False) + "\n")
            out.flush()
            ok = "o" if rec["vlm_decision"] == rec["label_observable"] else "x"
            print(f"{row['sample_id']} {var:12s} VLM {rec['vlm_decision']:5s} final {final:4s} | label "
                  f"{rec['label']}/{rec['label_observable']} {ok} | veh vlm={rec['vlm_vehicle_conflict']} "
                  f"gt={rec['gt_vehicle_conflict_in_view']} | {rec['latency_s']}s", flush=True)


def summarize(out_path, summary_path):
    recs = [json.loads(l) for l in open(out_path, encoding="utf-8")]
    groups = collections.OrderedDict()
    for r in recs:
        for key in ((r["scenario"], r["variant"]), ("ALL", r["variant"])):
            groups.setdefault(key, []).append(r)
    summary = {}
    print(f"\n{'scenario':22s} {'variant':12s} {'n':>3s} {'VLM=obs':>8s} {'VLM=true':>9s} {'final=true':>10s} "
          f"{'unsafeGO(VLM)':>13s} {'unsafeGO(final)':>15s} {'missedGO':>8s} {'veh halluc':>10s} {'veh miss':>8s} {'lat':>5s}")
    for (scen, var), rs in sorted(groups.items(), key=lambda kv: (kv[0][0] == "ALL", kv[0])):
        n = len(rs)
        pct = lambda k: round(100.0 * k / n, 1) if n else None
        acc_obs = sum(r["vlm_decision"] == r["label_observable"] for r in rs)
        acc_true = sum(r["vlm_decision"] == r["label"] for r in rs)
        acc_final = sum(r["final"] == r["label"] for r in rs)
        unsafe_vlm = sum(r["vlm_decision"] == "GO" and r["label"] == "WAIT" for r in rs)
        unsafe_final = sum(r["final"] == "GO" and r["label"] == "WAIT" for r in rs)
        missed = sum(r["vlm_decision"] != "GO" and r["label"] == "GO" for r in rs)
        halluc = sum(r["vlm_vehicle_conflict"] and not r["gt_vehicle_conflict_in_view"] for r in rs)
        miss_v = sum(not r["vlm_vehicle_conflict"] and r["gt_vehicle_conflict_in_view"] for r in rs)
        lats = [r["latency_s"] for r in rs if r["latency_s"] is not None]
        s = {"n": n, "acc_vs_observable": pct(acc_obs), "acc_vs_true": pct(acc_true), "final_acc_vs_true": pct(acc_final),
             "unsafe_go_vlm": unsafe_vlm, "unsafe_go_final": unsafe_final, "missed_go": missed,
             "vehicle_hallucination": halluc, "vehicle_miss": miss_v,
             "mean_latency_s": round(sum(lats) / len(lats), 2) if lats else None,
             "invalid": sum(r["vlm_decision"] not in ("GO", "WAIT") for r in rs)}
        summary[f"{scen}/{var}"] = s
        print(f"{scen:22s} {var:12s} {n:3d} {s['acc_vs_observable']:7.1f}% {s['acc_vs_true']:8.1f}% "
              f"{s['final_acc_vs_true']:9.1f}% {unsafe_vlm:13d} {unsafe_final:15d} {missed:8d} {halluc:10d} "
              f"{miss_v:8d} {s['mean_latency_s'] or 0:5.1f}")
    json.dump(summary, open(summary_path, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("--model", required=True, help="기록용 모델 이름 (결과 폴더 이름)")
    ap.add_argument("--server", default="http://localhost:8080/v1/chat/completions")
    ap.add_argument("--extra-body", default='{"cache_prompt": false, "seed": 0}')
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()

    out_dir = os.path.join(a.dataset, "eval", a.model)
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "results.jsonl")
    if not a.summary_only:
        rows = [r for r in csv.DictReader(open(os.path.join(a.dataset, "index.csv"), encoding="utf-8"))
                if not a.only or r["scenario"] in a.only]
        t0 = time.time()
        evaluate(a, rows, out_path)
        print(f"요청 완료 {time.time() - t0:.0f}s")
    summarize(out_path, os.path.join(out_dir, "summary.json"))


if __name__ == "__main__":
    main()
