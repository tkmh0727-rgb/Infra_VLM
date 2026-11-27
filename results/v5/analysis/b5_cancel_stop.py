"""B5: 취소 -> 정지. 모든 확정선 전 취소 사건(event CROSSING->HOLD '진입 전')에 대해 취소 요청 sim 시각, 정답 x, 확정선까지 남은 거리,
정지 시각(|gt_vx| < 0.03 m/s 2행 연속 첫 행), 이동거리, 뒤 재허가 유무, 재허가 전 확정선 통과 여부. 분포와 M0 6건 원인.
    python3 b5_cancel_stop.py [--root] [--tag v4]
"""
import argparse, os, sys, statistics
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4"); a = ap.parse_args()
    out = []
    for d in trials(a.root):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d)
        if not rows:
            continue
        evs = events(ev); gw = green_window(res, ev, rows); g0 = gw[0] if gw else None
        cr = commit_row(rows); commit_t = cr["sim_t"] if cr else None
        for i, e in enumerate(evs):
            if not (e.get("from") == "CROSSING" and e.get("to") == "HOLD" and "진입 전" in str(e.get("why", ""))):
                continue
            tc = float(e["t"])
            at = min(rows, key=lambda r: abs(r["sim_t"] - tc)); gx = at["gt_x"]; vx = at["gt_vx"]
            after = [r for r in rows if r["sim_t"] >= tc]
            stop = None
            for k in range(len(after) - 1):
                if abs(after[k]["gt_vx"] or 0) < 0.03 and abs(after[k + 1]["gt_vx"] or 0) < 0.03:
                    stop = after[k]; break
            rego = next((float(x["t"]) for x in evs[i + 1:] if x.get("to") == "CROSSING"), None)
            why = str(e.get("why", ""))
            kind = ("차량" if "차량" in why else "SPaT" if "SPaT" in why else "카메라 RED" if "RED" in why else "VLM" if "VLM" in why else "위치" if "위치" in why else "기타")
            out.append(dict(trial=name, cell=cell, method=method, rep=rep, cancel_t=round(tc, 3), cancel_rel_g0=None if g0 is None else round(tc - g0, 2),
                            reason_kind=kind, why=why[:90], gt_x_at_cancel=gx, gt_vx_at_cancel=vx,
                            dist_to_commit_m=None if gx is None else round(COMMIT_X - gx, 3),
                            stop_t=None if stop is None else stop["sim_t"], stop_delay_s=None if stop is None else round(stop["sim_t"] - tc, 2),
                            stop_dist_m=None if stop is None else round(stop["gt_x"] - gx, 3),
                            overshoot_commit=(stop is not None and stop["gt_x"] >= COMMIT_X),
                            regrant_t=rego, regrant_rel_g0=None if (rego is None or g0 is None) else round(rego - g0, 2),
                            commit_t=commit_t, commit_before_regrant=(commit_t is not None and commit_t > tc and (rego is None or commit_t < rego)),
                            outcome=res.get("outcome"), category=res.get("category")))
    write_csv(os.path.join(OUT, f"cancel_stop_{a.tag}.csv"), out)
    moving = [r for r in out if r["gt_vx_at_cancel"] is not None and abs(r["gt_vx_at_cancel"]) > 0.05]
    def dist(vals):
        vals = [v for v in vals if v is not None]
        if not vals:
            return "n=0"
        vals.sort(); n = len(vals)
        return f"n={n} 중앙값 {statistics.median(vals):.2f} p95 {vals[min(n - 1, int(0.95 * n))]:.2f} 최대 {max(vals):.2f} 최소 {min(vals):.2f}"
    md = [f"# B5 취소 → 정지 ({a.tag})", "",
          f"- 확정선 전 취소 사건 {len(out)}건 (취소 순간 정답 속도 > 0.05 m/s인 '주행 중 취소' {len(moving)}건, 나머지는 출발 직후 아직 정지 상태).",
          f"- 정지 지연 s (주행 중 취소): {dist([r['stop_delay_s'] for r in moving])}",
          f"- 정지까지 이동거리 m (주행 중 취소): {dist([r['stop_dist_m'] for r in moving])}",
          f"- 취소 시점 확정선까지 남은 거리 m (전체): {dist([r['dist_to_commit_m'] for r in out])}",
          f"- 정지 위치가 확정선을 넘은 건: {sum(r['overshoot_commit'] for r in out)}; 재허가 전 확정선 통과: {sum(r['commit_before_regrant'] for r in out)}",
          "", "## 사유 종류별", ""]
    kinds = collections.Counter(r["reason_kind"] for r in out)
    md.append(md_table([dict(kind=k, n=v) for k, v in kinds.most_common()], ["kind", "n"]))
    md += ["", "## 방법별", ""]
    bym = collections.OrderedDict()
    for r in out:
        m = bym.setdefault(r["method"], dict(method=r["method"], cancels=0, moving=0, overshoot=0, commit_before_regrant=0, stop_delay=[], stop_dist=[]))
        m["cancels"] += 1; m["overshoot"] += r["overshoot_commit"]; m["commit_before_regrant"] += r["commit_before_regrant"]
        if r in moving:
            m["moving"] += 1; m["stop_delay"].append(r["stop_delay_s"]); m["stop_dist"].append(r["stop_dist_m"])
    mrows = []
    for m in sorted(bym.values(), key=lambda x: method_sort(x["method"])):
        sd = [v for v in m.pop("stop_delay") if v is not None]; ds = [v for v in m.pop("stop_dist") if v is not None]
        m["stop_delay_median_s"] = round(statistics.median(sd), 2) if sd else None; m["stop_dist_median_m"] = round(statistics.median(ds), 3) if ds else None
        m["stop_dist_max_m"] = max(ds) if ds else None
        mrows.append(m)
    md.append(md_table(mrows, ["method", "cancels", "moving", "overshoot", "commit_before_regrant", "stop_delay_median_s", "stop_dist_median_m", "stop_dist_max_m"]))
    cb = [r for r in out if r["commit_before_regrant"]]
    md += ["", "## 재허가 전 확정선 통과 사례 (취소 뒤 감속 중 확정선을 넘음)", "",
           md_table(cb, ["trial", "cancel_rel_g0", "reason_kind", "why", "gt_x_at_cancel", "gt_vx_at_cancel", "dist_to_commit_m", "stop_delay_s", "stop_dist_m", "regrant_rel_g0", "category"])]
    open(os.path.join(OUT, f"cancel_stop_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:5000])


if __name__ == "__main__":
    import collections
    main()
