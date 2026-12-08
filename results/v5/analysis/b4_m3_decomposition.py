"""B4: M3 분해. 녹색 중 대기(WAIT/HOLD) 판단 틱에서 P 참·정답 무상충(C*)인 틱을 세고, 그때 VLM 위험 보고를
 (i) 원응답 자체 HAZARD, (ii) 원응답 CLEAR인데 일관성 검사로 HAZARD 덮어씀, (iii) UNKNOWN/확인 미완/오래됨 으로 나눈다.
오프라인 재평가: (ii)를 CLEAR로 돌리면 인식 노드 발행 규칙(서로 다른 영상 CLEAR 2회, 두 영상 간격 ≤ pair_max_span_s 2.5, 각 응답 시점 영상 나이 ≤ 4 s)과
판단 노드 신선도(영상 나이 ≤ 4 s)를 만족하는 틱이 생기는지 → 틱 수·시행 수.
    python3 b4_m3_decomposition.py [--root] [--tag v4]
"""
import argparse, collections, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
PAIR_SPAN, MAX_AGE = 2.5, 4.0


def permit_ticks(resps, decs, g0, g1, G, treat_override_as_clear):
    """resps: [(publish_s, image_stamp, raw, final, consistency)]. 각 틱에서 최신 CLEAR 2회(서로 다른 영상, span, age) 규칙 만족 여부."""
    out = []
    for e in decs:
        t = e["t"]
        if not (g0 <= t <= g1) or e["state"] not in ("WAIT", "HOLD") or not e.get("P"):
            continue
        g = G.at(t)
        if g is None or g.get("crosswalk_conflict"):
            continue
        hist = [r for r in resps if r[0] <= t]
        def hz(r):
            raw, final, cons = r[2], r[3], r[4]
            if treat_override_as_clear and raw == "CLEAR" and cons:
                return "CLEAR"
            return final
        clear = [r for r in hist if hz(r) == "CLEAR" and (r[0] - r[1]) <= MAX_AGE]
        ok = False
        if len(clear) >= 2:
            a, b = clear[-2], clear[-1]
            if a[1] != b[1] and abs(b[1] - a[1]) <= PAIR_SPAN and (t - b[1]) <= MAX_AGE and hist and hist[-1] is b:
                ok = True
        out.append((t, ok, hz(hist[-1]) if hist else None))
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4"); a = ap.parse_args()
    tick_cls = collections.Counter(); trial_rows = []; resp_cls = collections.Counter()
    for d in trials(a.root, "G_conflict/GG*_M3_rep*"):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d); g0, g1, _ = green_window(res, ev, rows); L, G = lookups(ev, rows)
        reqs = jsonl(os.path.join(d, "logs", "perception", "requests.jsonl"))
        resps = []
        for r in reqs:
            rs = r.get("result") or {}; tm = rs.get("timing") or {}
            if tm.get("image_stamp_s") is None:
                continue
            raw = rs.get("hazard"); cons = rs.get("consistency")
            final = raw
            if cons:
                final = "HAZARD" if raw == "CLEAR" else ("UNKNOWN" if raw == "HAZARD" else raw)
            resps.append((tm.get("publish_s") or tm.get("response_s"), tm["image_stamp_s"], raw, final, cons))
            st = tm["image_stamp_s"]; g = G.at(st); row = L.at(st)
            if row is not None and row["spat_state"] == "GREEN" and g0 <= st <= g1 and g is not None and not g.get("crosswalk_conflict"):
                k = "raw_HAZARD" if raw == "HAZARD" else ("CLEAR_overridden_by_consistency" if (raw == "CLEAR" and cons) else ("raw_CLEAR" if raw == "CLEAR" else f"raw_{raw}"))
                resp_cls[k] += 1
        resps.sort()
        decs = decision_ticks(ev)
        # 틱 분류 (실제 기록)
        n_pc = 0; cls = collections.Counter()
        for e in decs:
            t = e["t"]
            if not (g0 <= t <= g1) or e["state"] not in ("WAIT", "HOLD") or not e.get("P"):
                continue
            g = G.at(t)
            if g is None or g.get("crosswalk_conflict"):
                continue
            n_pc += 1
            hr = str(e.get("hazard_reason") or "")
            last = next((r for r in reversed(resps) if r[0] <= t), None)
            if not e.get("hazard_fresh"):
                k = "stale_or_missing"
            elif e.get("hazard_conflict"):
                if last and last[2] == "HAZARD":
                    k = "(i) raw HAZARD"
                elif last and last[2] == "CLEAR" and last[4]:
                    k = "(ii) CLEAR overridden by consistency"
                else:
                    k = "(iii) UNKNOWN/other conflict: " + hr[:25]
            elif e.get("go"):
                k = "GO"
            else:
                k = "clear-but-wait: " + str(e.get("reason"))[:30]
            cls[k] += 1; tick_cls[k] += 1
        actual = permit_ticks(resps, decs, g0, g1, G, False); offline = permit_ticks(resps, decs, g0, g1, G, True)
        trial_rows.append(dict(trial=name, cell=cell, rep=rep, outcome=res.get("outcome"), pc_ticks=n_pc, **{k: v for k, v in cls.items()},
                               permit_ok_ticks_actual=sum(1 for t in actual if t[1]), permit_ok_ticks_if_override_clear=sum(1 for t in offline if t[1]),
                               first_permit_rel_g0_if_override=next((round(t[0] - g0, 2) for t in offline if t[1]), None)))
    fields = ["trial", "cell", "rep", "outcome", "pc_ticks", "(i) raw HAZARD", "(ii) CLEAR overridden by consistency", "stale_or_missing", "GO", "permit_ok_ticks_actual",
              "permit_ok_ticks_if_override_clear", "first_permit_rel_g0_if_override"]
    extra = sorted({k for r in trial_rows for k in r if k not in fields})
    write_csv(os.path.join(OUT, f"m3_decomposition_{a.tag}.csv"), trial_rows, fields + extra)
    tot = sum(tick_cls.values())
    md = [f"# B4 M3 분해 ({a.tag})", "",
          f"- 녹색 중 대기 틱 가운데 P 참 ∧ 정답 무상충(C*) 틱: **{tot}** (논문 1,008과 비교).", "",
          md_table([dict(cls=k, ticks=v, pct=round(100 * v / max(1, tot), 1)) for k, v in tick_cls.most_common()], ["cls", "ticks", "pct"], "틱 분류 (판단 틱 시점의 최신 VLM 응답 기준)"),
          md_table([dict(cls=k, responses=v) for k, v in resp_cls.most_common()], ["cls", "responses"], "응답 단위 (영상 시각이 녹색·C*인 응답)"),
          "## 오프라인 재평가: (ii)를 CLEAR로 되돌렸을 때 허가 조건(서로 다른 영상 CLEAR 2회, 간격 ≤ 2.5 s, 영상 나이 ≤ 4 s) 충족 틱", "",
          f"- 실제 규칙: 충족 틱 {sum(r['permit_ok_ticks_actual'] for r in trial_rows)}, 시행 {sum(1 for r in trial_rows if r['permit_ok_ticks_actual'])}/{len(trial_rows)}",
          f"- (ii)→CLEAR: 충족 틱 {sum(r['permit_ok_ticks_if_override_clear'] for r in trial_rows)}, 시행 {sum(1 for r in trial_rows if r['permit_ok_ticks_if_override_clear'])}/{len(trial_rows)}",
          "- 주의: 카메라 녹색 1 s 유지·허가 2회(CLEAR 2회 메시지 1건이 허가 2회로 계산됨)는 충족한다고 가정한 근사. 셀별:", "",
          md_table(sorted(trial_rows, key=lambda r: (cell_sort(r["cell"]), r["rep"])), fields)]
    open(os.path.join(OUT, f"m3_decomposition_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:4000])


if __name__ == "__main__":
    main()
