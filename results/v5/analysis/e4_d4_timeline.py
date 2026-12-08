"""E4: Fig.4용 D4(SPaT 오차 e3) 시간축 CSV — T3 e3의 같은 반복 M2 1회 + M2nr 1회, 0.2 s 간격.
열: sim_t, t_rel_go(첫 GO 기준), t_rel_g0, gate_remaining_s(관문이 쓴 잔여, 편향 포함 = decision_tick spat[1]), true_remaining_s(timeseries spat_remaining),
    bias_s(차이), tau_s(decision_tick), gt_x, dist_to_commit_m(2.48−gt_x), speed_mps(|gt_vx|), est_x, state, P, event(GO/correction/cancel/stop/commit).
대표 반복 = M2e3의 취소 시각(g0 기준)이 10회 중앙값에 가장 가까운 것.
    python3 e4_d4_timeline.py [--rep N]
"""
import argparse, csv, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *

FS = os.path.join(OUT, "figures_src")


def timeline(d):
    res, ev, rows = load(d); g0 = green_window(res, ev, rows)[0]
    ticks = decision_ticks(ev); evs = events(ev)
    t_go = next((e["t"] for e in evs if e.get("to") == "CROSSING"), None)
    c = contract(ev); until = float(c.get("spat_bias_until_go_plus_s", -1))
    t_corr = None if t_go is None or until < 0 else t_go + until
    t_cancel = next((e["t"] for e in evs if e.get("from") == "CROSSING" and e.get("to") == "HOLD"), None)
    t_stop = (res.get("cancels") or [{}])[0].get("stop_t")
    cr = commit_row(rows); t_commit = None if cr is None else cr["sim_t"]
    tl = Lookup([k["t"] for k in ticks], ticks)
    marks = [(t_go, "GO"), (t_corr, "correction"), (t_cancel, "cancel"), (t_stop, "stop"), (t_commit, "commit")]
    out = []
    for r in rows:
        t = r["sim_t"]; k = tl.at(t, tol=0.11) or {}
        gate = (k.get("spat") or [None, None])[1]
        ev_here = ",".join(n for tt, n in marks if tt is not None and abs(tt - t) < 0.1)
        out.append(dict(sim_t=round(t, 2), t_rel_go=None if t_go is None else round(t - t_go, 2), t_rel_g0=round(t - g0, 2),
                        gate_remaining_s=None if gate is None else round(gate, 2), true_remaining_s=r["spat_remaining"],
                        bias_s=None if gate is None or r["spat_remaining"] is None else round(gate - r["spat_remaining"], 2),
                        tau_s=k.get("tau_s"), gt_x=r["gt_x"], dist_to_commit_m=None if r["gt_x"] is None else round(COMMIT_X - r["gt_x"], 3),
                        speed_mps=None if r["gt_vx"] is None else round(abs(r["gt_vx"]), 3), est_x=r["est_x"], state=k.get("state"), P=k.get("P"),
                        spat_state=r["spat_state"], flashing=r["spat_flashing"], event=ev_here))
    meta = dict(trial=os.path.basename(d), g0=round(g0, 3), t_go=t_go, t_correction=t_corr, t_cancel=t_cancel, t_stop=t_stop, t_commit=t_commit,
                outcome=res.get("outcome"), category=res.get("category"), bias_s=c.get("spat_remaining_bias_s"), bias_until_go_plus_s=until,
                commit_P=res.get("commit_P"), commit_C=res.get("commit_C"), pair_seed=res.get("pair_seed"))
    return out, meta


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--rep", type=int, default=0); a = ap.parse_args()
    os.makedirs(FS, exist_ok=True)
    # 대표 반복 선정: M2e3 취소 시각(g0 기준) 중앙값에 가장 가까운 rep
    cands = {}
    for d in trials(V5, "T_timing/TT3_short_M2e3_rep*"):
        _, meta = timeline(d)
        if meta["t_cancel"] is not None:
            cands[int(meta["trial"].split("rep")[-1])] = round(meta["t_cancel"] - meta["g0"], 3)
    med = statistics.median(cands.values())
    rep = a.rep or min(cands, key=lambda r: (abs(cands[r] - med), r))
    sel = {"cancel_rel_g0_by_rep": cands, "median": med, "chosen_rep": rep, "rule": "M2e3 취소 시각(g0 기준)이 10회 중앙값에 가장 가까운 반복 (동률이면 작은 번호)"}
    md = ["# D4 (T3 + e3) 시간축 CSV — Fig.4", "", f"- 선정: {sel['rule']}. 취소 시각(g0 기준) {cands}, 중앙값 {med:.3f} s → **rep{rep}**.",
          "- 열: sim_t, t_rel_go(첫 GO 기준 s), t_rel_g0, gate_remaining_s(관문이 쓴 잔여 = decision_tick spat[1], 편향 포함), true_remaining_s(실제 SPaT, timeseries), bias_s, tau_s(τ(x)), gt_x, dist_to_commit_m(2.48−gt_x), speed_mps, est_x, state, P, spat_state, flashing, event(GO/correction/cancel/stop/commit, ±0.1 s 행에 표시).",
          "- 0.2 s 간격은 timeseries 기준이고 decision_tick(0.2 s)은 가장 가까운 틱(±0.11 s)을 붙였다. correction = 첫 GO + spat_bias_until_go_plus_s(1.5 s), stop = 정답 속도 < 0.03 m/s 2행 연속 첫 시각(result.json cancels[0].stop_t), commit = 정답 x ≥ 2.48 첫 행.", ""]
    for m in ("M2e3", "M2nre3"):
        d = os.path.join(V5, "T_timing", f"TT3_short_{m}_rep{rep}")
        tl, meta = timeline(d)
        p = os.path.join(FS, f"D4_T3_e3_{m}_rep{rep}_timeline.csv")
        write_csv(p, tl)
        md.append(f"## {meta['trial']} → `figures_src/{os.path.basename(p)}`")
        md.append("")
        md.append(md_table([dict(k=k, v=v) for k, v in meta.items()], ["k", "v"]))
        md.append("")
    open(os.path.join(FS, "D4_timeline_README.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:2500])


if __name__ == "__main__":
    main()
