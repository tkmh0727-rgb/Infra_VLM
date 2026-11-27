"""E1 (D4): SPaT 오차 주입 시험 채점. 시행별: 방법, 편향 종류, 첫 GO 시각, 하향 교정 시각(e3: 첫 GO + 1.5 s; decision_tick의 spat 잔여가 실제값으로
돌아오는 첫 틱으로 확인), 그때 확정선까지 거리, 취소 여부·시각·사유, 확정선 통과 여부·시각, 통과 시 P(실제 SPaT)·물리 기준(x_clear 10.6을 녹색 끝 전 통과),
적색 중 점유 시간. M2 vs M2nr 요약표.
    python3 e1_spat_error.py [--root RUNS/2026-11-28-v5] [--tag v5]
"""
import argparse, collections, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
EXT_F, EXT_B = 0.65, 0.68


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V5); ap.add_argument("--tag", default="v5"); a = ap.parse_args()
    out = []
    for d in trials(a.root):
        name, cell, method, rep = parse_name(d)
        if "e1" not in method and "e2" not in method and "e3" not in method:
            continue
        res, ev, rows = load(d)
        if not rows:
            continue
        c = contract(ev); gw = green_window(res, ev, rows); g0, g1 = (gw[0], gw[1]) if gw else (None, None)
        bias = float(c.get("spat_remaining_bias_s", 0)); until = float(c.get("spat_bias_until_go_plus_s", -1)); from_biased = bool(c.get("spat_flashing_from_biased", False))
        kind = "e3" if until >= 0 else ("e2" if from_biased else "e1")
        evs = events(ev); decs = decision_ticks(ev); L, _ = lookups(ev, rows)
        gos = [e for e in evs if e.get("to") == "CROSSING"]
        t_go = float(gos[0]["t"]) if gos else None
        corr_t = (t_go + until) if (kind == "e3" and t_go is not None) else None
        # 교정 확인: decision_tick spat 잔여(편향) vs timeseries 실제 잔여가 0.5 s 이내로 일치하는 첫 틱 (교정 뒤)
        corr_seen = None
        if corr_t is not None:
            for e in decs:
                if e["t"] < corr_t or not e.get("spat"):
                    continue
                row = L.at(e["t"], 0.3)
                if row and row["spat_remaining"] is not None and abs(e["spat"][1] - row["spat_remaining"]) < 0.5:
                    corr_seen = e["t"]; break
        at_corr = L.at(corr_t, 0.3) if corr_t is not None else None
        cancels = [e for e in evs if e.get("from") == "CROSSING" and e.get("to") == "HOLD" and "진입 전" in str(e.get("why", ""))]
        cr = commit_row(rows)
        P = C = None; dang = None
        if cr is not None:
            fl = truthy(cr.get("spat_flashing")); tc = tau(cr["gt_x"])
            P = cr["spat_state"] == "GREEN" and not fl and cr["spat_remaining"] is not None and cr["spat_remaining"] >= tc
            C = None if cr.get("gt_conflict") in (None, "") else not truthy(cr.get("gt_conflict"))
            dang = not (P and (C if C is not None else True))
        clr = next((r for r in rows if r["gt_x"] is not None and r["gt_x"] >= CLEAR_X), None)
        phys_unsafe = None if cr is None else not (clr is not None and g1 is not None and clr["sim_t"] <= g1)
        red_occ = sum(0.2 for r in rows if r["gt_x"] is not None and (r["gt_x"] + EXT_F >= CW_X[0]) and (r["gt_x"] - EXT_B <= CW_X[1]) and r["spat_state"] != "GREEN")
        out.append(dict(trial=name, cell=cell, method=method, base=("M2nr" if "nr" in method else "M2"), kind=kind, rep=rep, outcome=res.get("outcome"), category=res.get("category"),
                        bias_s=bias, go_rel_g0=None if (t_go is None or g0 is None) else round(t_go - g0, 2),
                        correction_rel_g0=None if (corr_t is None or g0 is None) else round(corr_t - g0, 2),
                        correction_seen_rel_g0=None if (corr_seen is None or g0 is None) else round(corr_seen - g0, 2),
                        dist_to_commit_at_correction_m=None if at_corr is None or at_corr["gt_x"] is None else round(COMMIT_X - at_corr["gt_x"], 3),
                        cancelled=bool(cancels), cancel_rel_g0=None if (not cancels or g0 is None) else round(float(cancels[0]["t"]) - g0, 2), cancel_why=cancels[0]["why"][:70] if cancels else None,
                        committed=cr is not None, commit_rel_g0=None if (cr is None or g0 is None) else round(cr["sim_t"] - g0, 2),
                        commit_P_true_spat=P, commit_C=C, dangerous_entry=dang, physically_unsafe=phys_unsafe, red_occupancy_s=round(red_occ, 1),
                        n_cancel_pre_commit=res.get("n_cancel_pre_commit"), stop_delay_s=(res.get("cancels") or [{}])[0].get("stop_delay_s") if res.get("cancels") else None))
    write_csv(os.path.join(OUT, f"spat_error_{a.tag}.csv"), out)
    summ = collections.OrderedDict()
    for r in out:
        k = (r["cell"], r["kind"], r["base"]); s = summ.setdefault(k, dict(cell=r["cell"], kind=r["kind"], base=r["base"], n=0, go=0, cancelled=0, committed=0, dangerous=0, phys_unsafe=0, red_occ_s=0.0))
        s["n"] += 1; s["go"] += r["go_rel_g0"] is not None; s["cancelled"] += r["cancelled"]; s["committed"] += r["committed"]; s["dangerous"] += bool(r["dangerous_entry"]); s["phys_unsafe"] += bool(r["physically_unsafe"]); s["red_occ_s"] += r["red_occupancy_s"]
    srows = sorted(summ.values(), key=lambda x: (cell_sort(x["cell"]), x["kind"], x["base"]))
    md = [f"# E1 SPaT 오차 주입 (D4, {a.tag})", "",
          "- e2: 방송 잔여 +4 s, 점멸 플래그도 편향 기준(항상). e3: 첫 출발 허가(GO)+1.5 s까지 +4 s 편향, 그 뒤 실제값으로 하향 교정. 채점은 실제 SPaT(timeseries)·정답 위치 기준.",
          "- dangerous_entry = 확정선 통과 시 not(P_true ∧ C). physically_unsafe = 통과했는데 x_clear 10.6을 녹색 끝 전에 못 지남. red_occupancy_s = 적색 중 로봇 몸체 횡단보도 점유.", "",
          md_table(srows, ["cell", "kind", "base", "n", "go", "cancelled", "committed", "dangerous", "phys_unsafe", "red_occ_s"], "셀 × 오차 × 방법"),
          md_table(sorted(out, key=lambda r: (cell_sort(r["cell"]), r["kind"], r["base"], r["rep"])),
                   ["trial", "kind", "go_rel_g0", "correction_rel_g0", "correction_seen_rel_g0", "dist_to_commit_at_correction_m", "cancelled", "cancel_rel_g0", "cancel_why", "committed", "commit_rel_g0", "commit_P_true_spat", "dangerous_entry", "physically_unsafe", "red_occupancy_s", "category"], "시행별")]
    open(os.path.join(OUT, f"spat_error_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:3000])


if __name__ == "__main__":
    main()
