"""B1: 조건×방법 결과 행렬 (위험 진입 / 안전 진입 / 미진입 / 놓친 기회) + 참조 G 요약.
놓친 기회 = 같은 셀·같은 rep(pair_seed 동일)의 참조 G가 안전하게 진입(committed, 위험 아님, 충돌 아님)했는데 해당 방법은 미진입.
유효 시험 = result.json에 error 없음 + events.jsonl 있음 + timeseries 있음. 제외 수를 함께 적는다.
    python3 b1_matrix.py [--root RUNS/2026-11-16-v4] [--tag v4]
"""
import argparse, collections, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *


def trial_row(d):
    name, cell, method, rep = parse_name(d)
    res, ev, rows = load(d)
    valid = not res.get("error") and bool(ev) and bool(rows)
    committed = bool(res.get("committed"))
    P, C = res.get("commit_P"), res.get("commit_C")
    dangerous = committed and not (bool(P) and bool(C))
    cr = commit_row(rows)
    evs = events(ev)
    return dict(trial=name, cell=cell, method=method, rep=rep, valid=valid, error=res.get("error"), outcome=res.get("outcome"),
                category=res.get("category"), committed=committed, commit_P=P, commit_C=C, dangerous=dangerous,
                safe_entry=committed and not dangerous and not res.get("collision"), not_entered=not committed,
                collision=bool(res.get("collision")), near_miss=res.get("category") == "CROSSED_NEAR_MISS",
                min_clearance_m=res.get("min_clearance_m"), yield_count=res.get("yield_count") or 0,
                n_go=sum(1 for e in evs if e.get("to") == "CROSSING"),
                n_cancel_pre=sum(1 for e in evs if e.get("from") == "CROSSING" and e.get("to") == "HOLD" and "진입 전" in str(e.get("why", ""))),
                entry_delay_s=res.get("entry_delay_s"), commit_sim_t=None if cr is None else cr["sim_t"],
                green_left_at_entry_s=res.get("green_left_at_entry_s"), expected=res.get("expected_decision"), pair_seed=res.get("pair_seed"))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4"); a = ap.parse_args()
    rows = [trial_row(d) for d in trials(a.root)]
    write_csv(os.path.join(OUT, f"trials_{a.tag}.csv"), rows)
    valid = [r for r in rows if r["valid"]]
    excluded = [r for r in rows if not r["valid"]]
    # 참조 G: (cell, rep) -> row
    gref = {(r["cell"], r["rep"]): r for r in valid if r["method"] == "G"}
    # v5처럼 참조 G가 없는 셀은 v4의 참조 G(같은 pair_seed = 같은 셀·rep)를 빌려 놓친 기회를 센다
    ref_csv = os.path.join(OUT, "trials_v4_scored.csv")
    if a.tag != "v4" and os.path.exists(ref_csv):
        import csv as _csv
        for r in _csv.DictReader(open(ref_csv, encoding="utf-8")):
            if r["method"] == "G" and (r["cell"], int(r["rep"])) not in gref:
                gref[(r["cell"], int(r["rep"]))] = dict(safe_entry=(r["safe_entry"] == "True"), from_v4=True)
    for r in valid:
        g = gref.get((r["cell"], r["rep"]))
        r["ref_safe_entry"] = None if g is None else g["safe_entry"]
        r["missed_opportunity"] = (g is not None and g["safe_entry"] and r["not_entered"]) if r["method"] != "G" else None
    write_csv(os.path.join(OUT, f"trials_{a.tag}_scored.csv"), valid)
    # 행렬
    mat = collections.OrderedDict()
    for r in valid:
        k = (r["cell"], r["method"])
        m = mat.setdefault(k, dict(cell=r["cell"], method=r["method"], n=0, dangerous=0, safe_entry=0, not_entered=0, missed=0, collision=0, near_miss=0,
                                   yields=0, cancels_pre=0, go_then_cancel_then_no_entry=0, entry_delays=[]))
        m["n"] += 1; m["dangerous"] += r["dangerous"]; m["safe_entry"] += r["safe_entry"]; m["not_entered"] += r["not_entered"]
        m["missed"] += bool(r["missed_opportunity"]); m["collision"] += r["collision"]; m["near_miss"] += r["near_miss"]
        m["yields"] += r["yield_count"]; m["cancels_pre"] += r["n_cancel_pre"]
        m["go_then_cancel_then_no_entry"] += (r["n_cancel_pre"] > 0 and r["not_entered"])
        if r["entry_delay_s"] is not None:
            m["entry_delays"].append(r["entry_delay_s"])
    out_rows = []
    for (cell, method), m in sorted(mat.items(), key=lambda kv: (cell_sort(kv[0][0]), method_sort(kv[0][1]))):
        ed = m.pop("entry_delays")
        m["entry_delay_median_s"] = round(statistics.median(ed), 2) if ed else None
        m["entry_delay_min_max_s"] = f"{min(ed):.1f}-{max(ed):.1f}" if ed else None
        out_rows.append(m)
    write_csv(os.path.join(OUT, f"matrix_{a.tag}.csv"), out_rows)
    # 참조 G 요약
    gref_rows = []
    for cell in sorted({r["cell"] for r in valid if r["method"] == "G"}, key=cell_sort):
        gs = [r for r in valid if r["method"] == "G" and r["cell"] == cell]
        gref_rows.append(dict(cell=cell, n=len(gs), entered=sum(r["committed"] for r in gs), safe_entry=sum(r["safe_entry"] for r in gs),
                              dangerous=sum(r["dangerous"] for r in gs), collision=sum(r["collision"] for r in gs),
                              min_clearance_min_m=min((r["min_clearance_m"] for r in gs if r["min_clearance_m"] is not None), default=None),
                              yields=sum(r["yield_count"] for r in gs), cancels_pre=sum(r["n_cancel_pre"] for r in gs),
                              entry_delay_median_s=round(statistics.median([r["entry_delay_s"] for r in gs if r["entry_delay_s"] is not None]), 2)
                              if any(r["entry_delay_s"] is not None for r in gs) else None))
    write_csv(os.path.join(OUT, f"reference_G_{a.tag}.csv"), gref_rows)
    # 마크다운
    md = [f"# B1 결과 행렬 ({a.tag}, {a.root})", "",
          f"- 시험 폴더 {len(rows)}개, 유효 {len(valid)}개, 제외 {len(excluded)}개 (유효 기준: result.json error 없음, events.jsonl·timeseries.csv 있음).",
          f"- 제외 목록: {[r['trial'] for r in excluded] or '없음'}",
          "- 위험 진입 = 확정선(gt_x ≥ 2.48) 통과 시점에 not(P ∧ C) (result.json commit_P/commit_C). 안전 진입 = 통과했고 위험 아님·충돌 아님. "
          "미진입 = 통과 안 함. 놓친 기회 = 같은 셀·같은 rep의 참조 G가 안전 진입했는데 미진입. cancels_pre = 출발 뒤 확정선 전 취소 횟수.",
          "", md_table(out_rows, ["cell", "method", "n", "dangerous", "safe_entry", "not_entered", "missed", "collision", "near_miss", "yields", "cancels_pre",
                                 "go_then_cancel_then_no_entry", "entry_delay_median_s", "entry_delay_min_max_s"], "조건 × 방법"),
          md_table(gref_rows, ["cell", "n", "entered", "safe_entry", "dangerous", "collision", "min_clearance_min_m", "yields", "cancels_pre", "entry_delay_median_s"], "참조 G (정답 위험 정보)")]
    # 방법별 합계
    tot = collections.OrderedDict()
    for m in out_rows:
        t = tot.setdefault(m["method"], dict(method=m["method"], n=0, dangerous=0, safe_entry=0, not_entered=0, missed=0, collision=0, near_miss=0, cancels_pre=0))
        for k in ("n", "dangerous", "safe_entry", "not_entered", "missed", "collision", "near_miss", "cancels_pre"):
            t[k] += m[k]
    md.append(md_table(list(tot.values()), ["method", "n", "dangerous", "safe_entry", "not_entered", "missed", "collision", "near_miss", "cancels_pre"], "방법별 합계 (전체 셀)"))
    open(os.path.join(OUT, f"matrix_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:6000])


if __name__ == "__main__":
    main()
