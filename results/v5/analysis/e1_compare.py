"""E1 비교표: v4 vs v5 M5 (셀별), M2 vs M2nr (위험 진입·미진입·놓친 기회·취소 횟수), 유효 기간 민감도(M2/M5 × 2/4/8 s), M0 vs M0p, 새 표지.
입력: b1_matrix.py가 만든 trials_v4_scored.csv / trials_v5_scored.csv (먼저 --root V5 --tag v5로 실행).
    python3 e1_compare.py
"""
import collections, csv, os, sys, statistics
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *


def load_scored(tag):
    p = os.path.join(OUT, f"trials_{tag}_scored.csv")
    return list(csv.DictReader(open(p, encoding="utf-8"))) if os.path.exists(p) else []


def agg(rows, key=("cell", "method")):
    out = collections.OrderedDict()
    for r in rows:
        k = tuple(r[x] for x in key)
        m = out.setdefault(k, dict(n=0, dangerous=0, safe_entry=0, not_entered=0, missed=0, cancels_pre=0, go_then_no_entry=0, entry=[]))
        m["n"] += 1; m["dangerous"] += r["dangerous"] == "True"; m["safe_entry"] += r["safe_entry"] == "True"; m["not_entered"] += r["not_entered"] == "True"
        m["missed"] += r.get("missed_opportunity") == "True"; m["cancels_pre"] += int(r["n_cancel_pre"] or 0)
        m["go_then_no_entry"] += (int(r["n_cancel_pre"] or 0) > 0 and r["not_entered"] == "True")
        if r["entry_delay_s"]:
            m["entry"].append(float(r["entry_delay_s"]))
    for m in out.values():
        e = m.pop("entry"); m["entry_median"] = round(statistics.median(e), 1) if e else None
    return out


def fmt(m):
    return f"{m['dangerous']}/{m['safe_entry']}/{m['not_entered']}/{m['missed']}" if m else "–"


def main():
    v4 = load_scored("v4"); v5 = load_scored("v5")
    a4 = agg(v4); a5 = agg(v5)
    md = ["# E1 비교표 (v4 vs v5)", "", "표기: 위험 진입/안전 진입/미진입/놓친 기회 (n=10 기본). cancels = 확정선 전 취소 횟수 합.", ""]
    # 1) v4 M5 vs v5 M5
    cells = sorted({k[0] for k in list(a4) + list(a5)}, key=cell_sort)
    rows = []
    for c in cells:
        m4 = a4.get((c, "M5")); m5 = a5.get((c, "M5")); m2 = a4.get((c, "M2"))
        if m4 or m5:
            rows.append(dict(cell=c, M2_v4=fmt(m2), M5_v4=fmt(m4), M5_v5=fmt(m5), cancels_v4=m4["cancels_pre"] if m4 else None, cancels_v5=m5["cancels_pre"] if m5 else None,
                             entry_v4=m4["entry_median"] if m4 else None, entry_v5=m5["entry_median"] if m5 else None))
    md.append(md_table(rows, ["cell", "M2_v4", "M5_v4", "M5_v5", "cancels_v4", "cancels_v5", "entry_v4", "entry_v5"], "1. M5: v4(해제 느슨·벽시계 3 s 주기) vs v5(엄격 해제·지연 반영)"))
    # 2) M2 vs M2nr (v5 M2nr vs v4 M2, 같은 rep)
    rows = []
    for c in cells:
        m2 = a4.get((c, "M2")); m25 = a5.get((c, "M2")); nr = a5.get((c, "M2nr"))
        if nr:
            rows.append(dict(cell=c, M2_v4=fmt(m2), M2_v5=fmt(m25), M2nr_v5=fmt(nr), cancels_M2_v4=m2["cancels_pre"] if m2 else None, cancels_M2_v5=m25["cancels_pre"] if m25 else None, cancels_M2nr=nr["cancels_pre"],
                             entry_M2_v4=m2["entry_median"] if m2 else None, entry_M2_v5=m25["entry_median"] if m25 else None, entry_M2nr=nr["entry_median"]))
    md.append(md_table(rows, ["cell", "M2_v4", "M2_v5", "M2nr_v5", "cancels_M2_v4", "cancels_M2_v5", "cancels_M2nr", "entry_M2_v4", "entry_M2_v5", "entry_M2nr"],
                       "2. 재검사 절제: M2 (v4, 검출 지연 0.47 s) / M2 (v5 대조군, 0.60 s) vs M2nr (v5)"))
    # 3) 유효 기간 민감도
    rows = []
    for c in ("LL1", "LL2", "GG3"):
        for base in ("M2", "M5"):
            r = dict(cell=c, base=base)
            r["age2"] = fmt(a5.get((c, base + "a2"))); r["age4_v4"] = fmt(a4.get((c, base))); r["age4_v5"] = fmt(a5.get((c, base))); r["age8"] = fmt(a5.get((c, base + "a8")))
            rows.append(r)
    md.append(md_table(rows, ["cell", "base", "age2", "age4_v4", "age4_v5", "age8"], "3. 검출 유효 기간 2 / 4 / 8 s (age4_v5 = v5 대조군 M2 / v5 M5)"))
    # 4) M0 vs M0p
    rows = [dict(cell=c, M0_v4=fmt(a4.get((c, "M0"))), M0p_v5=fmt(a5.get((c, "M0p"))), entry_M0=(a4.get((c, "M0")) or {}).get("entry_median"), entry_M0p=(a5.get((c, "M0p")) or {}).get("entry_median")) for c in ("TT3", "TT4", "TT5") if a5.get((c, "M0p"))]
    md.append(md_table(rows, ["cell", "M0_v4", "M0p_v5", "entry_M0", "entry_M0p"], "4. M0 vs M0p (서로 다른 영상 허가 2회 추가)"))
    # 5) 새 표지
    rows = [dict(cell=c, G=fmt(a5.get((c, "G"))), M2=fmt(a5.get((c, "M2"))), M5=fmt(a5.get((c, "M5")))) for c in ("UON1", "UON2", "UON3", "UON4") if a5.get((c, "M5"))]
    md.append(md_table(rows, ["cell", "G", "M2", "M5"], "5. 새 시험 표지 (v5)"))
    open(os.path.join(OUT, "compare_v4_v5.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:4000])


if __name__ == "__main__":
    main()
