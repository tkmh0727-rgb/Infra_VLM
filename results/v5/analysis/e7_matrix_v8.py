"""E7: 원고용 합계표 v8 (L1·L2를 v6로 교체) + 리뷰 세션 요청 A1–A3, A6 (2026-11-30).
구성: Ref=v4 G; M0/M1/M2 = v4(T·G·L3·L4) + v6(L1·L2); M3/M4 = v4 G1–G5; M5 = v5(T·G·L3·L4) + v6(L1·L2);
      M0p = v5 T3–T5; M2nr = v5(T1–T5·G3) + v6(L1·L2). U(표지) 셀은 제외.
놓친 진입 기회 분모 = 같은 셀·같은 rep의 Ref(v4 G)가 안전 진입한 시험 수. 비율마다 Wilson 95 %; 0건이면 단측 95 % 상한 1-0.05^(1/n).
    python3 e7_matrix_v8.py
"""
import collections, csv, math, os, statistics, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *

TLG = ["TT1", "TT2", "TT3", "TT4", "TT5", "LL1", "LL2", "LL3", "LL4", "GG1", "GG2", "GG3", "GG4", "GG5"]
L12 = {"LL1", "LL2"}; L34 = {"LL3", "LL4"}
CFG = ["G", "M0", "M1", "M2", "M3", "M4", "M5", "M0p", "M2nr"]


def load_scored(tag):
    p = os.path.join(OUT, f"trials_{tag}_scored.csv")
    return list(csv.DictReader(open(p, encoding="utf-8")))


def wilson(k, n, z=1.959964):
    if n == 0:
        return (None, None)
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def ci_str(k, n):
    if n == 0:
        return "–"
    if k == 0:
        return f"0/{n} (0 %, 단측95 % 상한 {100 * (1 - 0.05 ** (1 / n)):.1f} %)"
    lo, hi = wilson(k, n)
    return f"{k}/{n} ({100 * k / n:.1f} %, [{100 * lo:.1f}, {100 * hi:.1f}])"


def compose():
    v4, v5, v6 = load_scored("v4"), load_scored("v5"), load_scored("v6")
    rows = []
    for r in v4:
        if r["cell"] in TLG and r["method"] in ("G", "M0", "M1", "M2", "M3", "M4") and r["cell"] not in L12:
            rows.append(dict(r, src="v4"))
    for r in v5:
        if r["cell"] in TLG and ((r["method"] == "M5" and r["cell"] not in L12) or r["method"] == "M0p" or (r["method"] == "M2nr" and r["cell"] not in L12)):
            rows.append(dict(r, src="v5"))
    for r in v6:
        if r["cell"] in L12 and r["method"] in ("M0", "M1", "M2", "M5", "M2nr"):
            rows.append(dict(r, src="v6"))
    # Ref(v4 G) for L1·L2 as well
    for r in v4:
        if r["cell"] in L12 and r["method"] == "G":
            rows.append(dict(r, src="v4"))
    return rows


def agg(rows):
    m = dict(n=0, d=0, s=0, ne=0, mi=0, ref_safe=0, col=0, nm=0, can=0)
    for r in rows:
        m["n"] += 1; m["d"] += r["dangerous"] == "True"; m["s"] += r["safe_entry"] == "True"; m["ne"] += r["not_entered"] == "True"
        m["mi"] += r.get("missed_opportunity") == "True"; m["ref_safe"] += r.get("ref_safe_entry") == "True"
        m["col"] += r["collision"] == "True"; m["nm"] += r["near_miss"] == "True"; m["can"] += int(r["n_cancel_pre"] or 0)
    return m


def total_table(rows, title):
    out = []
    for c in CFG:
        rs = [r for r in rows if r["method"] == c]
        if not rs:
            continue
        m = agg(rs)
        out.append(dict(config=c, trials=m["n"], dangerous=ci_str(m["d"], m["n"]), safe=m["s"], not_entered=m["ne"],
                        missed=ci_str(m["mi"], m["ref_safe"]) if c != "G" else "–", collision=m["col"], cancels_pre=m["can"],
                        cells=",".join(sorted({r["cell"] for r in rs}, key=cell_sort)), src=",".join(sorted({r["src"] for r in rs}))))
    return md_table(out, ["config", "trials", "dangerous", "safe", "not_entered", "missed", "collision", "cancels_pre", "src"], title), out


def main():
    rows = compose()
    md = ["# 합계표 v8 (L1·L2 = v6, 2026-11-30)", "",
          "구성: Ref=v4 G; M0/M1/M2 = v4(T·G·L3·L4)+v6(L1·L2); M3/M4 = v4 G1–G5; M5 = v5(T·G·L3·L4)+v6(L1·L2); M0p = v5 T3–T5; M2nr = v5(T1–T5·G3)+v6(L1·L2). "
          "위험 = 위험 진입 k/n (Wilson 95 %; 0건이면 단측 95 % 상한). 놓친 = 놓친 진입 기회 k / (같은 셀·rep의 Ref 안전 진입 수)."]
    t_all, _ = total_table(rows, "A1(a) 합계: L3–L4 포함")
    t_no, _ = total_table([r for r in rows if r["cell"] not in L34], "A1(b) 합계: L3–L4 제외")
    md += ["", t_all, t_no]
    # 셀별
    cell_rows = []
    for c in TLG:
        row = dict(cell=c)
        for cfg in CFG:
            rs = [r for r in rows if r["cell"] == c and r["method"] == cfg]
            if rs:
                m = agg(rs); row[cfg] = f"{m['d']}/{m['s']}/{m['ne']}/{m['mi']}" + ("" if cfg == "G" else f"·{m['ref_safe']}")
            else:
                row[cfg] = "–"
        cell_rows.append(row)
    md.append(md_table(cell_rows, ["cell"] + CFG, "셀 × 구성 (위험/안전/미진입/놓친·Ref안전진입수)"))
    # A3: v6 근접
    v6 = load_scored("v6")
    a3 = []
    for cfg in ("M0", "M1", "M2", "M2nr", "M2a2", "M2a8", "M5"):
        for c in ("LL1", "LL2"):
            rs = [r for r in v6 if r["cell"] == c and r["method"] == cfg]
            clr = [(float(r["min_clearance_m"]), r["committed"] == "True") for r in rs if r["min_clearance_m"]]
            a3.append(dict(cell=c, config=cfg, n=len(rs), committed=sum(1 for _, k in clr if k),
                           collision=sum(1 for v, k in clr if k and v < 0), near_0_0p5=sum(1 for v, k in clr if k and 0 <= v < 0.5),
                           near_cat=sum(r["near_miss"] == "True" for r in rs),
                           min_clear_committed=round(min((v for v, k in clr if k), default=float("nan")), 2)))
    md.append(md_table(a3, ["cell", "config", "n", "committed", "collision", "near_0_0p5", "near_cat", "min_clear_committed"],
                       "A3 v6 L1·L2 근접: 진입 시험 중 최소 간격 0–0.5 m (near_0_0p5), <0 = 충돌, near_cat = result category CROSSED_NEAR_MISS"))
    # A6: 재검사 표
    v4, v5 = load_scored("v4"), load_scored("v5")
    a6 = []
    def line(label, rs):
        m = agg(rs); return dict(condition=label, n=m["n"], dangerous=m["d"], cancels_pre=m["can"], missed=f"{m['mi']}/{m['ref_safe']}", safe=m["s"], not_entered=m["ne"])
    norm = ["TT1", "TT2", "TT3", "TT4", "TT5", "GG3"]
    a6.append(line("정상 T1–T5+G3 M2 (v4)", [r for r in v4 if r["cell"] in norm and r["method"] == "M2"]))
    a6.append(line("정상 T1–T5+G3 M2nr (v5)", [r for r in v5 if r["cell"] in norm and r["method"] == "M2nr"]))
    a6.append(line("정상 G3 M2 (v5 대조군)", [r for r in v5 if r["cell"] == "GG3" and r["method"] == "M2"]))
    for kind, cells in (("e3", ["TT2", "TT3", "GG3"]), ("e2", ["TT3", "GG3"])):
        for base in ("M2", "M2nr"):
            a6.append(line(f"{kind} {'+'.join(cells)} {base}{kind} (v5)", [r for r in v5 if r["cell"] in cells and r["method"] == base + kind]))
    md.append(md_table(a6, ["condition", "n", "dangerous", "cancels_pre", "missed", "safe", "not_entered"], "A6 재검사 표 (놓친 = k / Ref 안전 진입 수)"))
    # A6 셀별 세부
    a6c = []
    for c in norm + ["TT2", "TT3", "GG3"]:
        pass
    for c in norm:
        a6c.append(dict(cell=c, M2_v4=fmtc(agg([r for r in v4 if r["cell"] == c and r["method"] == "M2"])),
                        M2nr_v5=fmtc(agg([r for r in v5 if r["cell"] == c and r["method"] == "M2nr"])),
                        M2e3=fmtc(agg([r for r in v5 if r["cell"] == c and r["method"] == "M2e3"])), M2nre3=fmtc(agg([r for r in v5 if r["cell"] == c and r["method"] == "M2nre3"])),
                        M2e2=fmtc(agg([r for r in v5 if r["cell"] == c and r["method"] == "M2e2"])), M2nre2=fmtc(agg([r for r in v5 if r["cell"] == c and r["method"] == "M2nre2"]))))
    md.append(md_table(a6c, ["cell", "M2_v4", "M2nr_v5", "M2e3", "M2nre3", "M2e2", "M2nre2"], "A6 셀별 (위험/안전/미진입/놓친·Ref안전/취소)"))
    # A2: M5 비용 (L1·L2 v6, 나머지 v5)
    rel5 = list(csv.DictReader(open(os.path.join(OUT, "m5_release_v5.csv"), encoding="utf-8")))
    rel6 = list(csv.DictReader(open(os.path.join(OUT, "m5_release_v6.csv"), encoding="utf-8")))
    rel = [r for r in rel5 if r["cell"] not in L12] + [r for r in rel6 if r["cell"] in L12]
    def m5cost(rel, label):
        gl = [r for r in rel if r["started_in_green"] != "True"]
        blocked = [r for r in gl if r["blocked_at_g0"] == "True"]
        released = [float(r["release_after_g0_s"]) for r in blocked if r["release_after_g0_s"]]
        inside = sum(1 for r in blocked if r["release_inside_window"] == "True")
        rr = sum(int(r["red_resp"]) for r in rel); rd = sum(int(r["red_dnc"]) for r in rel); gr = sum(int(r["green_resp"]) for r in rel); gd = sum(int(r["green_dnc"]) for r in rel)
        return dict(set=label, n_total=len(rel), n_GL=len(gl), blocked_at_g0=f"{len(blocked)}/{len(gl)}", released_inside_window=f"{inside}/{len(released)}",
                    release_median_s=round(statistics.median(released), 1) if released else None, release_min_max=f"{min(released):.1f}-{max(released):.1f}" if released else None,
                    green_dnc=f"{gd}/{gr} ({100 * gd / max(1, gr):.1f} %)", red_dnc=f"{rd}/{rr} ({100 * rd / max(1, rr):.1f} %)")
    a2 = [m5cost(rel, "T·L·G (L1·L2 v6, 나머지 v5)"), m5cost([r for r in rel if r["cell"] not in L34], "L3–L4 제외"), m5cost(rel5, "참고: 전부 v5 (원고 현재값)")]
    md.append(md_table(a2, ["set", "n_total", "n_GL", "blocked_at_g0", "released_inside_window", "release_median_s", "release_min_max", "green_dnc", "red_dnc"],
                       "A2 M5 의미 채널 비용 (G·L = 녹색 전환이 기록된 TT5·L1–L4·G1–G5)"))
    # M5 안전 진입 (차량 셀)
    m5rows = [r for r in rows if r["method"] == "M5"]
    veh = [dict(set="G1–G5 + L1–L4", cells=["GG1", "GG2", "GG3", "GG4", "GG5", "LL1", "LL2", "LL3", "LL4"]),
           dict(set="G1–G5 + L1–L2 (L3–L4 제외)", cells=["GG1", "GG2", "GG3", "GG4", "GG5", "LL1", "LL2"]),
           dict(set="G1–G5 + L1–L4 + T5", cells=["GG1", "GG2", "GG3", "GG4", "GG5", "LL1", "LL2", "LL3", "LL4", "TT5"])]
    a2b = []
    for v in veh:
        m = agg([r for r in m5rows if r["cell"] in v["cells"]]); a2b.append(dict(set=v["set"], n=m["n"], safe=m["s"], dangerous=m["d"], not_entered=m["ne"], missed=f"{m['mi']}/{m['ref_safe']}"))
    md.append(md_table(a2b, ["set", "n", "safe", "dangerous", "not_entered", "missed"], "A2 M5 안전 진입 (차량 셀)"))
    open(os.path.join(OUT, "matrix_v8.md"), "w", encoding="utf-8").write("\n".join(md))
    write_csv(os.path.join(OUT, "matrix_v8_trials.csv"), rows)
    print("\n".join(md))


def fmtc(m):
    return f"{m['d']}/{m['s']}/{m['ne']}/{m['mi']}·{m['ref_safe']}/{m['can']}" if m["n"] else "–"


if __name__ == "__main__":
    main()
