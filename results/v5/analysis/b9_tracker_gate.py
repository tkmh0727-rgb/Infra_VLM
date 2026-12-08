"""B9: 검출 주기 × 차량 속도 vs 추적기 연관 문턱(gate 2.5 m) — v5 M2 대조군이 v4 M2보다 나빠진 원인 진단.
infra_perception.Tracker: 새 트랙은 vx=0이라 두 번째 검출이 첫 검출에서 gate_m(2.5 m) 안에 있어야 확정(min_hits 2)된다.
즉 '차량 속도 × 검출 주기 > 2.5 m'이면 트랙이 확정되지 않아 hazard.vehicles가 비고 상충 보고가 나오지 않는다.
셀·방법별로 검출 주기(sim, 중앙값), 지연 p50, 속도×주기, 상충 보고가 1회라도 있었던 시험 수, 위험 진입 수를 적는다.
    python3 b9_tracker_gate.py
"""
import os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *

GATE_M = 2.5
CELLS = ("LL1", "LL2", "LL3", "LL4", "GG1", "GG2", "GG3", "GG4", "GG5")


def trial_stats(d):
    name, cell, method, rep = parse_name(d)
    res, ev, rows = load(d)
    if res.get("error") or not rows:
        return None
    gw = green_window(res, ev, rows); g0 = gw[0] if gw else None
    cr = commit_row(rows); tc = cr["sim_t"] if cr else None
    gts = [e for e in ev if e.get("type") == "gt_tick"]
    spd = max((v.get("speed") or 0.0) for e in gts for v in e.get("vehicles", [])) if gts else 0.0
    det = jsonl(os.path.join(d, "logs", "perception", "detections.jsonl"))
    st = [x["image_stamp_s"] for x in det]
    per = statistics.median([b - a for a, b in zip(st, st[1:])]) if len(st) > 2 else None
    lat = [x["hazard"]["latency_s"] for x in det if x.get("hazard")]
    conf = [x for x in det if x.get("hazard", {}).get("crosswalk_conflict")]
    conf_pre = [x for x in conf if tc is None or x["image_stamp_s"] <= tc]
    conf_green = [x for x in conf if g0 is not None and x["image_stamp_s"] >= g0 - 0.5]
    return dict(cell=cell, method=method, rep=rep, dangerous=bool(res.get("committed")) and not (res.get("commit_P") and res.get("commit_C")),
                committed=bool(res.get("committed")), speed=spd, period=per, lat50=statistics.median(lat) if lat else None,
                any_conf=bool(conf), conf_pre_commit=bool(conf_pre), conf_after_green=bool(conf_green), clamped=sum(1 for x in det if x.get("hazard", {}).get("latency_clamped")))


def main():
    md = ["# B9 추적기 연관 문턱 vs 검출 주기 (v4 / v5 / v6)", "",
          "- v6 (2026-11-30): 미확정 트랙 문턱 2.5 + 16.7 × Δt, 첫 연관에서 속도 초기화, 검출 지연 sim 0.6 s 고정. gate_ok 열은 v4/v5의 고정 문턱 2.5 m 기준이라 v6에는 해당하지 않는다.",
          f"- infra_perception.Tracker: gate {GATE_M} m, min_hits 2, max_age 1.0 s. 새 트랙은 속도 0으로 예측하므로 **첫 두 검출 사이 이동 거리(속도 × 검출 주기)가 {GATE_M} m를 넘으면 트랙이 확정되지 않고** hazard.vehicles에 오르지 않는다.",
          "- 검출 주기(sim)는 원격 Grounding DINO 추론 시간이 그대로 반영된다(hold_latency, 상한 1.0 s). v4 캠페인 때 ≈0.5 s, v5 캠페인 때 ≈0.6–0.7 s, 일부 시험은 1.0 s(서버 일시 급등, latency_clamped).",
          "- L2(6 m/s): 6 × 0.5 = 3.0 m > 2.5 m로 v4에서도 이미 문턱 밖(간헐적 연관만). L1(≈3.7–4.3 m/s): 4 × 0.5 = 2.0 m(v4, 안) vs 4 × 0.65 = 2.6 m(v5, 밖).",
          "- any_conf = 시험 중 상충 보고가 1회라도 있었던 시험 수, conf_pre = 확정선 통과 전(또는 미진입이면 전체) 상충 보고가 있었던 시험 수. 위험 = 위험 진입 수.", ""]
    for root, tag in ((V4, "v4"), (V5, "v5"), (V6, "v6")):
        rows = [trial_stats(d) for d in trials(root) if parse_name(d)[1] in CELLS]
        rows = [r for r in rows if r]
        agg = {}
        for r in rows:
            m = agg.setdefault((r["cell"], r["method"]), dict(cell=r["cell"], method=r["method"], n=0, dangerous=0, committed=0, any_conf=0, conf_pre=0, per=[], lat=[], spd=[], clamped=0))
            m["n"] += 1; m["dangerous"] += r["dangerous"]; m["committed"] += r["committed"]; m["any_conf"] += r["any_conf"]; m["conf_pre"] += r["conf_pre_commit"]
            m["clamped"] += r["clamped"] > 0
            if r["period"]: m["per"].append(r["period"])
            if r["lat50"]: m["lat"].append(r["lat50"])
            m["spd"].append(r["speed"])
        out = []
        for k in sorted(agg, key=lambda k: (cell_sort(k[0]), method_sort(k[1]))):
            m = agg[k]
            per = statistics.median(m["per"]) if m["per"] else None; spd = statistics.median(m["spd"])
            out.append(dict(cell=m["cell"], method=m["method"], n=m["n"], speed_mps=round(spd, 1), period_s=round(per, 2) if per else None,
                            lat50_s=round(statistics.median(m["lat"]), 2) if m["lat"] else None, trials_lat_clamped=m["clamped"],
                            move_per_frame_m=round(spd * per, 2) if per else None, gate_ok=(spd * per <= GATE_M) if per else None,
                            any_conf=m["any_conf"], conf_pre=m["conf_pre"], dangerous=m["dangerous"], committed=m["committed"]))
        write_csv(os.path.join(OUT, f"tracker_gate_{tag}.csv"), out)
        md.append(md_table(out, ["cell", "method", "n", "speed_mps", "period_s", "lat50_s", "trials_lat_clamped", "move_per_frame_m", "gate_ok", "any_conf", "conf_pre", "dangerous", "committed"], f"{tag}: 셀 × 방법"))
    open(os.path.join(OUT, "tracker_gate_v4v5.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md))


if __name__ == "__main__":
    main()
