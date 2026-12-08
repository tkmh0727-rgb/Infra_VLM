"""E1: M5 의미 채널의 녹색 시작 시점 차단·해제 시간 (논의용). T·L·G M5 시행마다
 - 녹색 시작 g0 직전 마지막 발행이 HAZARD였는지(이미 차단 중), 차단 중이면 g0 이후 첫 CLEAR 발행까지의 시간(해제 소요),
 - 적색(영상 시각 < g0) 응답 중 do_not_cross 비율, 녹색 중 비율,
 - 출발 가능 창(B2: 비점멸 ∧ R ≥ τ(x0) 구간) 길이와 해제 시각의 비교(해제가 창 안에 드는지).
    python3 e1_m5_release.py --root <RUNS> --tag v5
"""
import argparse, collections, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V5); ap.add_argument("--tag", default="v5"); a = ap.parse_args()
    out = []
    for d in trials(a.root, "[TGL]_*/*_M5_rep*"):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d); gw = green_window(res, ev, rows)
        if not gw:
            continue
        g0, g1, started = gw
        reqs = jsonl(os.path.join(d, "logs", "perception_veto", "requests.jsonl"))
        if not reqs:
            continue
        pub = lambda r: r.get("publish_s") or r.get("response_s")
        before = [r for r in reqs if pub(r) is not None and pub(r) < g0]
        red_resp = [r for r in reqs if r["image_stamp_s"] < g0]
        green_resp = [r for r in reqs if g0 <= r["image_stamp_s"] <= g1]
        blocked_at_g0 = bool(before) and before[-1].get("vlm_hazard") == "HAZARD"
        no_report_at_g0 = not before
        release = None
        if blocked_at_g0:
            rel = next((r for r in reqs if pub(r) is not None and pub(r) >= g0 and r.get("vlm_hazard") != "HAZARD"), None)
            release = None if rel is None else round(pub(rel) - g0, 2)
        first_pub_after = next((round(pub(r) - g0, 2) for r in reqs if pub(r) is not None and pub(r) >= g0), None)
        # 출발 창 (B2와 같은 정의)
        c = contract(ev); x0 = res.get("start_map", [None])[0]
        win = None
        if x0 is not None:
            t0 = tau(x0, float(c.get("clear_x", CLEAR_X)), float(c.get("nominal_speed_mps", 0.7)), float(c.get("safety_margin_s", 5.0)))
            ok = [r["sim_t"] for r in rows if r["spat_state"] == "GREEN" and not truthy(r.get("spat_flashing")) and r["spat_remaining"] is not None and r["spat_remaining"] >= t0]
            if ok:
                win = (round(min(ok) - g0, 2), round(max(ok) - g0 + 0.2, 2))
        cyc = [reqs[i + 1]["request_s"] - reqs[i]["request_s"] for i in range(len(reqs) - 1) if reqs[i + 1].get("request_s") and reqs[i].get("request_s")]
        out.append(dict(trial=name, cell=cell, rep=rep, outcome=res.get("outcome"), category=res.get("category"), started_in_green=started,
                        blocked_at_g0=blocked_at_g0, no_report_at_g0=no_report_at_g0, release_after_g0_s=release, first_publish_after_g0_s=first_pub_after,
                        red_resp=len(red_resp), red_dnc=sum(1 for r in red_resp if r.get("state") == "do_not_cross"),
                        green_resp=len(green_resp), green_dnc=sum(1 for r in green_resp if r.get("state") == "do_not_cross"),
                        window_start_s=None if win is None else win[0], window_end_s=None if win is None else win[1],
                        release_inside_window=(None if (release is None or win is None) else (release <= win[1])),
                        query_cycle_sim_median_s=round(statistics.median(cyc), 2) if cyc else None,
                        entry_delay_s=res.get("entry_delay_s")))
    write_csv(os.path.join(OUT, f"m5_release_{a.tag}.csv"), out)
    def dist(v):
        v = sorted(x for x in v if x is not None)
        return f"n={len(v)} 중앙값 {statistics.median(v):.1f} 최소 {v[0]:.1f} 최대 {v[-1]:.1f}" if v else "n=0"
    gl = [r for r in out if not r["started_in_green"]]   # G·L (녹색 전환이 기록된 셀)
    tcells = [r for r in out if r["started_in_green"]]
    rr = sum(r["red_resp"] for r in out); rd = sum(r["red_dnc"] for r in out); gr = sum(r["green_resp"] for r in out); gd = sum(r["green_dnc"] for r in out)
    md = [f"# E1 M5 의미 채널: 녹색 시작 시점 차단과 해제 ({a.tag})", "",
          f"- 대상: T·L·G M5 {len(out)}회 (G·L {len(gl)}회는 녹색 전환 기록, T {len(tcells)}회는 녹색 중 시작이라 '녹색 시작 시점' 대신 첫 발행 시각만).",
          f"- G·L에서 녹색 시작 시점에 이미 차단(HAZARD) 중이던 시행: **{sum(r['blocked_at_g0'] for r in gl)}/{len(gl)}**; 그때 아직 보고가 없던 시행: {sum(r['no_report_at_g0'] for r in gl)}.",
          f"- 차단 중이던 시행의 해제까지 시간(g0 기준 s): {dist([r['release_after_g0_s'] for r in gl if r['blocked_at_g0']])}; 녹색 끝까지 해제 안 됨: {sum(1 for r in gl if r['blocked_at_g0'] and r['release_after_g0_s'] is None)}.",
          f"- 해제가 출발 가능 창 끝 이전인 시행: {sum(1 for r in gl if r['release_inside_window'])}/{sum(1 for r in gl if r['blocked_at_g0'] and r['release_after_g0_s'] is not None)} (창 끝 g0 기준: {dist([r['window_end_s'] for r in gl])}).",
          f"- 적색(영상 시각 < g0) 응답 중 do_not_cross: {rd}/{rr} ({100*rd/max(1,rr):.1f} %); 녹색 중: {gd}/{gr} ({100*gd/max(1,gr):.2f} %).",
          f"- 질의 주기(sim, 시행 중앙값의 중앙값): {dist([r['query_cycle_sim_median_s'] for r in out])}.",
          f"- T군(녹색 중 시작) 첫 발행 시각(시험 시작 기준이 아닌 g0 기준): {dist([r['first_publish_after_g0_s'] for r in tcells])}.", "",
          md_table(sorted(out, key=lambda r: (cell_sort(r["cell"]), r["rep"])), ["trial", "outcome", "blocked_at_g0", "no_report_at_g0", "release_after_g0_s", "window_start_s", "window_end_s", "release_inside_window", "red_resp", "red_dnc", "green_resp", "green_dnc", "query_cycle_sim_median_s", "entry_delay_s"], "시행별")]
    # 셀별 요약
    cs = collections.OrderedDict()
    for r in gl:
        s = cs.setdefault(r["cell"], dict(cell=r["cell"], n=0, blocked_at_g0=0, released=0, release_times=[], inside=0, waited=0))
        s["n"] += 1; s["blocked_at_g0"] += r["blocked_at_g0"]; s["released"] += r["release_after_g0_s"] is not None; s["inside"] += bool(r["release_inside_window"]); s["waited"] += r["outcome"] == "WAITED"
        if r["release_after_g0_s"] is not None:
            s["release_times"].append(r["release_after_g0_s"])
    srows = []
    for s in sorted(cs.values(), key=lambda x: cell_sort(x["cell"])):
        rt = s.pop("release_times"); s["release_median_s"] = round(statistics.median(rt), 1) if rt else None; srows.append(s)
    md.insert(9, md_table(srows, ["cell", "n", "blocked_at_g0", "released", "release_median_s", "inside", "waited"], "셀별 (G·L)"))
    open(os.path.join(OUT, f"m5_release_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:2500])


if __name__ == "__main__":
    main()
