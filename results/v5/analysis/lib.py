"""v4/v5 결과 재분석 공용 (2026-11-28, 심사 반영 B단계). 읽기 전용: 시험 폴더를 바꾸지 않는다."""
import bisect, csv, glob, json, os, statistics

RUNS = "/media/tupa/SAMSUNG/infra_vlm_data/runs"
V4 = os.path.join(RUNS, "2026-11-16-v4")
V5 = os.path.join(RUNS, "2026-11-28-v5")
V6 = os.path.join(RUNS, "2026-11-30-v6")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, ".."))
CW_X = (3.63, 9.83); CW_Y = (-1.835, 1.165)
COMMIT_X, CLEAR_X = 2.48, 10.6
GREEN_S, FLASH_S = 25.0, 6.0
CELL_ORDER = ["TT1", "TT2", "TT3", "TT4", "TT5", "LL1", "LL2", "LL3", "LL4", "GG1", "GG2", "GG3", "GG4", "GG5",
              "UOD1", "UOD2", "UOD3", "UOD6", "UOT3", "UOT4", "UOT5", "UOT6", "UON1", "UON2", "UON3", "UON4"]
METHOD_ORDER = ["G", "M0", "M1", "M2", "M3", "M4", "M5", "M2nr", "M0p", "M2e1", "M2e2", "M2e3", "M2nre1", "M2nre2", "M2nre3",
                "M2a2", "M2a8", "M5a2", "M5a8"]


def trials(root=V4, pattern="*/*_rep*"):
    for d in sorted(glob.glob(os.path.join(root, pattern))):
        if ".prev-" in d or not os.path.isdir(d) or not os.path.exists(os.path.join(d, "result.json")):
            continue
        yield d


def parse_name(d):
    name = os.path.basename(d)
    cell = name.split("_")[0]
    method = name.split("_")[-2]
    rep = int(name.split("_rep")[-1])
    return name, cell, method, rep


def jsonl(p):
    out = []
    if not os.path.exists(p):
        return out
    with open(p, encoding="utf-8") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


def load(d):
    res = json.load(open(os.path.join(d, "result.json"), encoding="utf-8"))
    ev = jsonl(os.path.join(d, "logs", "events.jsonl"))
    rows = list(csv.DictReader(open(os.path.join(d, "timeseries.csv"), encoding="utf-8"))) if os.path.exists(os.path.join(d, "timeseries.csv")) else []
    for r in rows:
        for k in ("sim_t", "est_x", "est_y", "gt_x", "gt_y", "gt_vx", "err_xy", "spat_remaining"):
            try:
                r[k] = float(r[k])
            except (ValueError, KeyError, TypeError):
                r[k] = None
    return res, ev, rows


def truthy(v):
    return v in (True, 1, "1", "True", "true")


def green_window(res, ev, rows):
    """score_events events-2와 같은 g0 정의. (g0, g1=g0+25, started_in_green) 또는 None."""
    ts = [r["sim_t"] for r in rows]
    i0 = next((i for i, r in enumerate(rows) if r["spat_state"] == "GREEN"), None)
    if i0 is None:
        return None
    i1 = i0
    while i1 + 1 < len(rows) and rows[i1 + 1]["spat_state"] == "GREEN":
        i1 += 1
    g0 = ts[i0]; rem0 = rows[i0]["spat_remaining"]
    started = (i0 == 0 and rem0 is not None)
    if started:
        ends = [ts[i] + rows[i]["spat_remaining"] for i in range(i0, i1 + 1)
                if rows[i]["spat_remaining"] is not None and rows[i]["spat_remaining"] < rem0 - 0.05]
        g0 = (statistics.median(ends) if ends else g0 + rem0) - GREEN_S
    else:
        g0 = g0 - (GREEN_S - rem0) if rem0 is not None else g0
    return g0, g0 + GREEN_S, started


class Lookup:
    def __init__(self, ts, items):
        self.ts, self.items = ts, items

    def at(self, t, tol=0.6):
        i = bisect.bisect_left(self.ts, t)
        c = [j for j in (i - 1, i) if 0 <= j < len(self.items)]
        if not c:
            return None
        j = min(c, key=lambda k: abs(self.ts[k] - t))
        return self.items[j] if abs(self.ts[j] - t) <= tol else None


def lookups(ev, rows):
    gts = [e for e in ev if e.get("type") == "gt_tick"]
    return Lookup([r["sim_t"] for r in rows], rows), Lookup([e["recv_t"] for e in gts], gts)


def contract(ev):
    c = next((e for e in ev if e.get("type") == "contract"), None)
    return (c or {}).get("params", {})


def tau(x, clear_x=CLEAR_X, v=0.70, margin=5.0):
    return max(0.0, clear_x - x) / v + margin


def commit_row(rows, commit_x=COMMIT_X):
    return next((r for r in rows if r["gt_x"] is not None and r["gt_x"] >= commit_x), None)


def events(ev):
    return [e for e in ev if e.get("type") == "event"]


def decision_ticks(ev):
    return [e for e in ev if e.get("type") == "decision_tick"]


def write_csv(path, rows, fields=None):
    if not rows:
        open(path, "w").close(); return
    fields = fields or list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore"); w.writeheader(); w.writerows(rows)


def md_table(rows, fields, title=None):
    out = [] if title is None else [f"### {title}", ""]
    out.append("| " + " | ".join(fields) + " |")
    out.append("|" + "---|" * len(fields))
    for r in rows:
        out.append("| " + " | ".join("" if r.get(k) is None else str(r.get(k)) for k in fields) + " |")
    return "\n".join(out) + "\n"


def cell_sort(c):
    return CELL_ORDER.index(c) if c in CELL_ORDER else 99


def method_sort(m):
    return METHOD_ORDER.index(m) if m in METHOD_ORDER else 99
