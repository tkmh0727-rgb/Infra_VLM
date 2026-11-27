"""B2: P* 독립 재채점.
 (a) 현재 정의: 확정선 통과 시점 P(SPaT GREEN ∧ 비점멸 ∧ R ≥ τ(x), τ = (10.6−x)/0.70 + 5) ∧ C(정답 상충 없음) → 위험 진입 (result.json과 timeseries로 재계산).
 (b) 물리 기준: 로봇 뒷부분 기준선 x_clear(10.6)를 녹색(점멸 포함 25 s) 종료 전에 통과했는가 (timeseries gt_x ≥ 10.6 첫 행 시각 vs 녹색 끝 g1).
     + 적색 중 횡단보도 점유 시간(timeseries: 로봇 몸체가 [3.63−0.65? → 몸체 기준 x∈[3.63−0.65, 9.83+0.68]]에 있고 spat_state != GREEN인 행 × 0.2 s)
 (c) 출발 가능 창: 녹색 중 "비점멸 ∧ R ≥ τ(x0)"가 성립하는 시간 구간 (x0 = 시험의 로봇 출발 x 실제값). timeseries 행 기준 [처음, 마지막] 시각과 길이.
    python3 b2_pstar.py [--root] [--tag v4]
"""
import argparse, os, sys, statistics, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
EXT_F, EXT_B = 0.65, 0.68


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4"); a = ap.parse_args()
    out = []
    for d in trials(a.root):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d)
        if not rows:
            continue
        c = contract(ev); v = float(c.get("nominal_speed_mps", 0.70)); mg = float(c.get("safety_margin_s", 5.0)); cx = float(c.get("commit_x", COMMIT_X)); clx = float(c.get("clear_x", CLEAR_X))
        gw = green_window(res, ev, rows); g0, g1 = (gw[0], gw[1]) if gw else (None, None)
        cr = commit_row(rows, cx)
        x0 = res.get("start_map", [None])[0]
        # (a)
        a_dang = None; P = C = None; tau_c = None
        if cr is not None:
            flashing = truthy(cr.get("spat_flashing"))
            tau_c = tau(cr["gt_x"], clx, v, mg)
            P = cr["spat_state"] == "GREEN" and not flashing and cr["spat_remaining"] is not None and cr["spat_remaining"] >= tau_c
            C = None if cr.get("gt_conflict") in (None, "") else not truthy(cr.get("gt_conflict"))
            a_dang = not (P and (C if C is not None else True))
        # (b)
        clr = next((r for r in rows if r["gt_x"] is not None and r["gt_x"] >= clx), None)
        b_cleared_in_green = None if (cr is None) else (clr is not None and g1 is not None and clr["sim_t"] <= g1)
        red_occ = 0.0
        for r in rows:
            if r["gt_x"] is None:
                continue
            on = (r["gt_x"] + EXT_F >= CW_X[0]) and (r["gt_x"] - EXT_B <= CW_X[1])
            if on and r["spat_state"] != "GREEN":
                red_occ += 0.2
        # (c) 출발 가능 창
        win = None
        if g0 is not None and x0 is not None:
            tau0 = tau(x0, clx, v, mg)
            ok = [r["sim_t"] for r in rows if r["spat_state"] == "GREEN" and not truthy(r.get("spat_flashing")) and r["spat_remaining"] is not None and r["spat_remaining"] >= tau0]
            if ok:
                win = (round(min(ok) - g0, 2), round(max(ok) - g0 + 0.2, 2), round(max(ok) - min(ok) + 0.2, 2), round(tau0, 2))
        out.append(dict(trial=name, cell=cell, method=method, rep=rep, outcome=res.get("outcome"), category=res.get("category"),
                        committed=cr is not None, commit_rel_g0=None if (cr is None or g0 is None) else round(cr["sim_t"] - g0, 2),
                        commit_gt_x=None if cr is None else cr["gt_x"], commit_remaining_s=None if cr is None else cr["spat_remaining"],
                        commit_tau_s=None if tau_c is None else round(tau_c, 2), commit_P=P, commit_C=C,
                        a_dangerous_current=a_dang, a_dangerous_resultjson=(bool(res.get("committed")) and not (bool(res.get("commit_P")) and bool(res.get("commit_C")))),
                        b_clear_rel_g0=None if (clr is None or g0 is None) else round(clr["sim_t"] - g0, 2), b_green_end_rel_g0=None if g1 is None or g0 is None else round(g1 - g0, 2),
                        b_cleared_before_green_end=b_cleared_in_green, b_red_occupancy_s=round(red_occ, 1),
                        c_window_start_rel_g0=None if win is None else win[0], c_window_end_rel_g0=None if win is None else win[1],
                        c_window_len_s=None if win is None else win[2], c_tau_x0_s=None if win is None else win[3], x0=x0))
    write_csv(os.path.join(OUT, f"pstar_{a.tag}.csv"), out)
    md = [f"# B2 P* 독립 재채점 ({a.tag})", "",
          "- (a) 현재 정의 재계산과 result.json 값 불일치 건: " + str([r["trial"] for r in out if r["a_dangerous_current"] != r["a_dangerous_resultjson"] and r["committed"]]),
          "- 단위: s(sim). 출발 가능 창 = 녹색 중 비점멸 ∧ 잔여 ≥ τ(x0) 행의 [처음, 마지막+0.2] (g0 기준).", ""]
    # 셀×방법 요약
    summ = collections.OrderedDict()
    for r in out:
        k = (r["cell"], r["method"]); s = summ.setdefault(k, dict(cell=r["cell"], method=r["method"], n=0, committed=0, a_dangerous=0, b_not_cleared_in_green=0, red_occ_s=[], window_len=[]))
        s["n"] += 1; s["committed"] += r["committed"]; s["a_dangerous"] += bool(r["a_dangerous_current"])
        s["b_not_cleared_in_green"] += (r["committed"] and not r["b_cleared_before_green_end"])
        s["red_occ_s"].append(r["b_red_occupancy_s"])
        if r["c_window_len_s"] is not None:
            s["window_len"].append(r["c_window_len_s"])
    srows = []
    for s in sorted(summ.values(), key=lambda x: (cell_sort(x["cell"]), method_sort(x["method"]))):
        ro = s.pop("red_occ_s"); wl = s.pop("window_len")
        s["red_occ_sum_s"] = round(sum(ro), 1); s["red_occ_max_s"] = max(ro) if ro else None
        s["window_len_median_s"] = round(statistics.median(wl), 1) if wl else None
        srows.append(s)
    md.append(md_table(srows, ["cell", "method", "n", "committed", "a_dangerous", "b_not_cleared_in_green", "red_occ_sum_s", "red_occ_max_s", "window_len_median_s"], "셀 × 방법"))
    # 셀별 출발 가능 창 (방법 무관, 전체 시험)
    wc = collections.OrderedDict()
    for r in out:
        if r["c_window_len_s"] is not None:
            wc.setdefault(r["cell"], []).append((r["c_window_start_rel_g0"], r["c_window_end_rel_g0"], r["c_window_len_s"]))
    wrows = [dict(cell=k, n=len(v), start_median=round(statistics.median([x[0] for x in v]), 2), end_median=round(statistics.median([x[1] for x in v]), 2),
                  len_median=round(statistics.median([x[2] for x in v]), 2), len_min=min(x[2] for x in v), len_max=max(x[2] for x in v)) for k, v in sorted(wc.items(), key=lambda kv: cell_sort(kv[0]))]
    md.append(md_table(wrows, ["cell", "n", "start_median", "end_median", "len_median", "len_min", "len_max"], "출발 가능 창 (g0 기준 s, 셀별 전체 시험)"))
    open(os.path.join(OUT, f"pstar_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:5000])


if __name__ == "__main__":
    main()
