"""E5: v6 (속도 인지 연관 문턱 + 고정 검출 지연 0.6 s) L1·L2 재실행 비교.
입력: trials_{v4,v5,v6}_scored.csv (b1_matrix.py --root ... --tag ...) + 각 시험의 logs/perception/detections.jsonl, events.jsonl, timeseries.csv.
출력: results/v5/compare_v6.md, tracker_v6_detail.csv(시험별), tracker_v6_agg.csv(셀×방법×캠페인), latency_v6.csv.
    python3 e5_v6_compare.py
"""
import collections, csv, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *

CELLS = ("LL1", "LL2")
METHODS = ("M0", "M1", "M2", "M2nr", "M2a2", "M2a8", "M5")
CAMPS = ((V4, "v4"), (V5, "v5"), (V6, "v6"))


def pct(v, p):
    if not v:
        return None
    v = sorted(v); k = (len(v) - 1) * p
    i = int(k); f = k - i
    return v[i] if i + 1 >= len(v) else v[i] + (v[i + 1] - v[i]) * f


def r2(x, n=2):
    return None if x is None else round(x, n)


def trial_det(d, tag):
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
    hz = [x.get("hazard") or {} for x in det]
    lat = [h["latency_s"] for h in hz if h.get("latency_s") is not None]
    trackable = [x["image_stamp_s"] for x in det if any(v.get("cls") == "vehicle" and not v.get("robot") and v.get("map") and not v.get("far") and not v.get("offroad") for v in x.get("detections", []))]
    tracked = [x["image_stamp_s"] for x, h in zip(det, hz) if h.get("vehicles")]
    conf = [x["image_stamp_s"] for x, h in zip(det, hz) if h.get("crosswalk_conflict")]
    conf_pre = [t for t in conf if tc is None or t <= tc]
    first_det = trackable[0] if trackable else None
    first_trk = next((t for t in tracked if first_det is not None and t >= first_det), None)
    first_conf = conf[0] if conf else None
    committed = bool(res.get("committed"))
    dangerous = committed and not (res.get("commit_P") and res.get("commit_C"))
    return dict(tag=tag, trial=name, cell=cell, method=method, rep=rep, speed_mps=round(spd, 2), committed=committed, dangerous=dangerous,
                outcome=res.get("category"), collision=bool(res.get("collision")), min_clearance_m=r2(res.get("min_clearance_m")),
                n_frames=len(det), period_p50_s=r2(per), lat_p50_s=r2(statistics.median(lat)) if lat else None, lat_max_s=r2(max(lat)) if lat else None,
                n_clamped=sum(1 for h in hz if h.get("latency_clamped")), n_overrun=sum(1 for h in hz if h.get("latency_overrun")),
                n_trackable_det=len(trackable), n_tracked=len(tracked),
                track_ratio=r2(len(tracked) / len(trackable)) if trackable else None,
                confirm_delay_s=r2(first_trk - first_det) if first_trk is not None else None,
                n_conflict=len(conf), any_conf=bool(conf), conf_pre=bool(conf_pre),
                first_conf_rel_g0_s=r2(first_conf - g0) if first_conf is not None and g0 is not None else None,
                conf_lead_before_commit_s=r2(tc - conf_pre[0]) if committed and conf_pre and tc is not None else None,
                commit_rel_g0_s=r2(tc - g0) if tc is not None and g0 is not None else None,
                n_cancel_pre=sum(1 for e in events(ev) if e.get("from") == "CROSSING" and e.get("to") == "HOLD" and "진입 전" in str(e.get("why", ""))),
                _lat=lat)


def med(v, n=2):
    v = [x for x in v if x is not None]
    return round(statistics.median(v), n) if v else None


def main():
    scored = {tag: [r for r in (csv.DictReader(open(os.path.join(OUT, f"trials_{tag}_scored.csv"), encoding="utf-8")) if os.path.exists(os.path.join(OUT, f"trials_{tag}_scored.csv")) else [])
                    if r["cell"] in CELLS and r["method"] in METHODS] for _, tag in CAMPS}
    # 1) 결과 행렬 v4 / v5 / v6
    def agg_s(rows):
        out = {}
        for r in rows:
            m = out.setdefault((r["cell"], r["method"]), dict(n=0, d=0, s=0, ne=0, mi=0, col=0, nm=0, can=0, ent=[], clr=[]))
            m["n"] += 1; m["d"] += r["dangerous"] == "True"; m["s"] += r["safe_entry"] == "True"; m["ne"] += r["not_entered"] == "True"
            m["mi"] += r.get("missed_opportunity") == "True"; m["col"] += r["collision"] == "True"; m["nm"] += r["near_miss"] == "True"
            m["can"] += int(r["n_cancel_pre"] or 0)
            if r["entry_delay_s"]: m["ent"].append(float(r["entry_delay_s"]))
            if r["min_clearance_m"]: m["clr"].append(float(r["min_clearance_m"]))
        return out
    A = {tag: agg_s(scored[tag]) for _, tag in CAMPS}
    fmt = lambda m: "–" if not m else f"{m['d']}/{m['s']}/{m['ne']}/{m['mi']}"
    rows = []
    for c in CELLS:
        for mth in METHODS:
            r = dict(cell=c, method=mth)
            for _, tag in CAMPS:
                m = A[tag].get((c, mth)); r[tag] = fmt(m)
                r[f"cancels_{tag}"] = m["can"] if m else None
                r[f"entry_{tag}"] = med(m["ent"], 1) if m else None
            m6 = A["v6"].get((c, mth))
            r["col_nm_v6"] = f"{m6['col']}/{m6['nm']}" if m6 else None
            r["min_clr_v6"] = round(min(m6["clr"]), 2) if m6 and m6["clr"] else None
            rows.append(r)
    md = ["# E5 v6 비교: 속도 인지 연관 문턱 + 고정 검출 지연 (L1·L2, 2026-11-30)", "",
          "- v4: 캠페인 2026-11-16 (문턱 2.5 m 고정, 실제 지연 ≈0.47 s). v5: 2026-11-28/29 (같은 코드, 실제 지연 ≈0.60 s; M2는 대조군). v6: 2026-11-30 (미확정 트랙 문턱 2.5 + 16.7 × Δt, 첫 연관 속도 초기화, 검출 지연 sim 0.6 s 고정; L1·L2 × 7 방법 × 10).",
          "- 표기: 위험 진입/안전 진입/미진입/놓친 기회 (n=10). 놓친 기회는 v4 참조 G(같은 rep)가 안전 진입한 rep에서 미진입 (G: L1 2/10, L2 4/10 진입). cancels = 확정선 전 취소 합, entry = 진입 지연 중앙값(s). col/nm = 충돌/근접(v6). min_clr = v6 최소 간격 최솟값(m).", "",
          md_table(rows, ["cell", "method", "v4", "v5", "v6", "cancels_v4", "cancels_v5", "cancels_v6", "entry_v4", "entry_v5", "entry_v6", "col_nm_v6", "min_clr_v6"], "1. 결과 행렬 (v4 / v5 / v6)")]
    # 2) 검출·추적 통계
    detail = []
    for root, tag in CAMPS:
        for d in trials(root):
            _, cell, method, _ = parse_name(d)
            if cell in CELLS and method in METHODS:
                t = trial_det(d, tag)
                if t: detail.append(t)
    write_csv(os.path.join(OUT, "tracker_v6_detail.csv"), [{k: v for k, v in t.items() if not k.startswith("_")} for t in detail])
    agg = collections.OrderedDict()
    for t in detail:
        m = agg.setdefault((t["cell"], t["method"], t["tag"]), [])
        m.append(t)
    arows = []
    for (c, mth, tag), ts in sorted(agg.items(), key=lambda kv: (cell_sort(kv[0][0]), method_sort(kv[0][1]), kv[0][2])):
        lat = [x for t in ts for x in t["_lat"]]
        arows.append(dict(cell=c, method=mth, camp=tag, n=len(ts), speed=med([t["speed_mps"] for t in ts], 1), period=med([t["period_p50_s"] for t in ts]),
                          lat_p50=r2(pct(lat, 0.5)), lat_p90=r2(pct(lat, 0.9)), lat_max=r2(max(lat)) if lat else None,
                          trials_clamped=sum(1 for t in ts if t["n_clamped"]), overrun_frames=sum(t["n_overrun"] for t in ts),
                          det_frames=sum(t["n_trackable_det"] for t in ts), track_frames=sum(t["n_tracked"] for t in ts),
                          track_ratio=r2(sum(t["n_tracked"] for t in ts) / max(1, sum(t["n_trackable_det"] for t in ts))),
                          confirm_delay=med([t["confirm_delay_s"] for t in ts]), trials_tracked=sum(1 for t in ts if t["n_tracked"]),
                          any_conf=sum(1 for t in ts if t["any_conf"]), conf_pre=sum(1 for t in ts if t["conf_pre"]),
                          first_conf_rel_g0=med([t["first_conf_rel_g0_s"] for t in ts]), conf_lead=med([t["conf_lead_before_commit_s"] for t in ts]),
                          committed=sum(1 for t in ts if t["committed"]), dangerous=sum(1 for t in ts if t["dangerous"])))
    write_csv(os.path.join(OUT, "tracker_v6_agg.csv"), arows)
    md += ["", "- 검출·추적: period = 검출 주기(sim) 중앙값, lat = 벽시계 추론 지연(p50/p90/max, 전체 프레임), trials_clamped = 1.0 s 상한에 걸린 시험 수(v4/v5), overrun_frames = 고정 0.6 s보다 실제 지연이 긴 프레임 수(v6). det_frames = 추적 가능한 차량 검출이 있는 프레임(로봇·원거리·도로 밖 제외), track_frames = 확정 트랙이 있는 프레임, track_ratio = 둘의 비. confirm_delay = 첫 추적 가능 검출 → 첫 확정 트랙(s). any_conf/conf_pre = 상충 보고가 1회라도 있던 시험 / 확정선 전에 있던 시험. first_conf_rel_g0 = 첫 상충 보고 시각(g0 기준 s) 중앙값, conf_lead = 진입 시험에서 첫 상충 보고 → 확정선 통과까지(s) 중앙값. M0·M1은 로봇 전방 카메라 검출(같은 검출기·추적기).", "",
           md_table(arows, ["cell", "method", "camp", "n", "speed", "period", "lat_p50", "lat_p90", "lat_max", "trials_clamped", "overrun_frames", "det_frames", "track_frames", "track_ratio", "confirm_delay", "trials_tracked", "any_conf", "conf_pre", "first_conf_rel_g0", "conf_lead", "committed", "dangerous"], "2. 검출·추적 통계 (셀 × 방법 × 캠페인)")]
    # 3) 지연 분포 (캠페인별, 인프라 검출 M2 계열 + M5)
    lrows = []
    for _, tag in CAMPS:
        for grp, mths in (("infra(M2,M2nr,M2a2,M2a8,M5)", ("M2", "M2nr", "M2a2", "M2a8", "M5")), ("robot(M0,M1)", ("M0", "M1"))):
            lat = [x for t in detail if t["tag"] == tag and t["method"] in mths for x in t["_lat"]]
            if lat:
                lrows.append(dict(camp=tag, group=grp, frames=len(lat), p10=r2(pct(lat, 0.1)), p50=r2(pct(lat, 0.5)), p90=r2(pct(lat, 0.9)), p99=r2(pct(lat, 0.99)), max=r2(max(lat)),
                                  over_0_6=round(sum(1 for x in lat if x > 0.6) / len(lat), 3), over_1_0=round(sum(1 for x in lat if x > 1.0) / len(lat), 3)))
    write_csv(os.path.join(OUT, "latency_v6.csv"), lrows)
    md += ["", md_table(lrows, ["camp", "group", "frames", "p10", "p50", "p90", "p99", "max", "over_0_6", "over_1_0"], "3. 검출 서버 벽시계 지연 분포 (L1·L2 시험, 프레임 단위)")]
    # 4) v6 위험 진입·충돌 시험 목록
    bad = [t for t in detail if t["tag"] == "v6" and (t["dangerous"] or t["collision"])]
    md += ["", md_table(sorted(bad, key=lambda t: (cell_sort(t["cell"]), method_sort(t["method"]), t["rep"])), ["cell", "method", "rep", "outcome", "dangerous", "collision", "min_clearance_m", "n_tracked", "n_conflict", "first_conf_rel_g0_s", "commit_rel_g0_s", "conf_lead_before_commit_s", "n_cancel_pre"], "4. v6 위험 진입·충돌 시험")]
    open(os.path.join(OUT, "compare_v6.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md))


if __name__ == "__main__":
    main()
