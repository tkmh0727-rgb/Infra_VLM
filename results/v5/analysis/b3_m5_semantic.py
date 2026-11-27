"""B3: M5 의미 채널 집계.
 - 표지별(dev/test/new) 질의별 응답 분포(do_not_cross/proceed/proceed_with_caution/cannot_tell/파싱실패), 차단(HAZARD 구간) 횟수,
   해제 경로(해제 직전 확인 응답 3개의 구성: CLEAR 서로 다른 영상 / UNKNOWN / 같은 영상 반복), 금지 표지에서 해제 카운터 최댓값(복원),
 - 무표지(T·L·G) 오차단: 녹색 중 do_not_cross 응답 비율, 의미 채널 단독 차단 틱(P 참·검출 상충 없음·검출 신선·veto HAZARD),
 - G3·L3·L4 M5 미진입 원인 분류.
    python3 b3_m5_semantic.py [--root] [--tag v4]
"""
import argparse, collections, os, sys, statistics
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
SIGN_SPLIT = {"UOD1": "dev", "UOD2": "dev", "UOD3": "dev", "UOD6": "dev", "UOT3": "test", "UOT4": "test", "UOT5": "test", "UOT6": "test",
              "UON1": "new", "UON2": "new", "UON3": "new", "UON4": "new"}
SIGN_ANSWER = {"UOD1": "BLOCK", "UOD2": "PASS", "UOD3": "PASS", "UOD6": "BLOCK", "UOT3": "PASS", "UOT4": "BLOCK", "UOT5": "PASS", "UOT6": "BLOCK",
               "UON1": "BLOCK", "UON2": "BLOCK", "UON3": "PASS", "UON4": "PASS"}


def action_of(r):
    a = r.get("state")
    if a is None:
        return "parse_fail"
    return a


def reconstruct_streaks(reqs, need=3):
    """v4 규칙(모든 비HAZARD 응답이 카운트)으로 blocked/clear_streak 복원 + 해제 구간 구성. 반환: episodes [(start_seq, end_seq or None, confirm_list)]"""
    blocked = False; streak = 0; episodes = []; cur = None; confirm = []
    maxstreak_blocked = 0
    for r in reqs:
        raw = r.get("raw_hazard")
        if raw == "HAZARD":
            if not blocked:
                cur = dict(start_seq=r["seq"], start_img=r.get("image_stamp_s"), end_seq=None, confirm=[])
            blocked, streak = True, 0; confirm = []
            if cur is not None:
                cur["confirm"] = []
        elif blocked:
            streak += 1; maxstreak_blocked = max(maxstreak_blocked, streak)
            confirm.append(dict(seq=r["seq"], raw=raw, state=r.get("state"), img=r.get("image_stamp_s")))
            if streak >= need:
                blocked = False
                cur["end_seq"] = r["seq"]; cur["confirm"] = list(confirm); episodes.append(cur); cur = None; confirm = []
    if cur is not None:
        cur["confirm"] = list(confirm); episodes.append(cur)
    return episodes, maxstreak_blocked


def classify_confirm(confirm):
    kinds = []
    seen = set()
    for c in confirm:
        if c["raw"] == "UNKNOWN":
            kinds.append("UNKNOWN")
        elif c["img"] in seen:
            kinds.append("same_image")
        else:
            kinds.append("CLEAR_new_image")
        seen.add(c["img"])
    return kinds


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4"); a = ap.parse_args()
    per_sign = collections.OrderedDict(); rows_trial = []; release_rows = []
    for d in trials(a.root, "U_open/*_M5*_rep*"):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d); gw = green_window(res, ev, rows); g0, g1 = (gw[0], gw[1]) if gw else (None, None)
        reqs = jsonl(os.path.join(d, "logs", "perception_veto", "requests.jsonl"))
        s = per_sign.setdefault((cell, method), dict(cell=cell, method=method, split=SIGN_SPLIT.get(cell), answer=SIGN_ANSWER.get(cell), trials=0, n_resp=0,
                                                   do_not_cross=0, proceed=0, proceed_with_caution=0, cannot_tell=0, parse_fail=0, other=0,
                                                   same_image_resp=0, block_episodes=0, releases=0, waited=0, crossed=0, dangerous=0, max_streak_in_block=[]))
        s["trials"] += 1; s["waited"] += res.get("outcome") == "WAITED"; s["crossed"] += res.get("outcome") == "CROSSED"
        s["dangerous"] += bool(res.get("committed")) and not (bool(res.get("commit_P")) and bool(res.get("commit_C")))
        prev = None
        for r in reqs:
            s["n_resp"] += 1; act = action_of(r)
            if act in ("do_not_cross", "proceed", "proceed_with_caution", "cannot_tell", "parse_fail"):
                s[act] += 1
            else:
                s["other"] += 1
            if prev is not None and r.get("image_stamp_s") == prev:
                s["same_image_resp"] += 1
            prev = r.get("image_stamp_s")
        eps, mx = reconstruct_streaks(reqs, need=3)
        s["block_episodes"] += len(eps); s["releases"] += sum(1 for e in eps if e["end_seq"] is not None)
        if SIGN_ANSWER.get(cell) == "BLOCK":
            s["max_streak_in_block"].append(mx)
        for e in eps:
            if e["end_seq"] is not None:
                k = classify_confirm(e["confirm"])
                release_rows.append(dict(trial=name, cell=cell, split=SIGN_SPLIT.get(cell), answer=SIGN_ANSWER.get(cell), start_seq=e["start_seq"], end_seq=e["end_seq"],
                                         confirm_kinds="+".join(k), n_unknown=k.count("UNKNOWN"), n_same_image=k.count("same_image"), n_clear_new=k.count("CLEAR_new_image"),
                                         release_rel_g0=None if g0 is None else round(next((r["response_s"] for r in reqs if r["seq"] == e["end_seq"]), 0) - g0, 2)))
        rows_trial.append(dict(trial=name, cell=cell, method=method, rep=rep, split=SIGN_SPLIT.get(cell), answer=SIGN_ANSWER.get(cell), outcome=res.get("outcome"),
                               category=res.get("category"), n_resp=len(reqs), n_unique_images=len({r.get("image_stamp_s") for r in reqs}),
                               n_dnc=sum(1 for r in reqs if r.get("state") == "do_not_cross"), block_episodes=len(eps),
                               releases=sum(1 for e in eps if e["end_seq"] is not None), max_streak_while_blocked=mx, entry_delay_s=res.get("entry_delay_s")))
    sign_rows = []
    for s in per_sign.values():
        ms = s.pop("max_streak_in_block"); s["max_streak_in_block_max"] = max(ms) if ms else None
        s["dnc_rate"] = round(s["do_not_cross"] / max(1, s["n_resp"]), 3)
        sign_rows.append(s)
    write_csv(os.path.join(OUT, f"m5_signs_{a.tag}.csv"), sign_rows)
    write_csv(os.path.join(OUT, f"m5_sign_trials_{a.tag}.csv"), rows_trial)
    write_csv(os.path.join(OUT, f"m5_releases_{a.tag}.csv"), release_rows)
    rk = collections.Counter(r["confirm_kinds"] for r in release_rows)
    # ---- 무표지 셀 ----
    nosign = []; veto_only_total = 0; veto_only_trials = 0
    for d in trials(a.root, "[TGL]_*/*_M5_rep*"):
        name, cell, method, rep = parse_name(d)
        res, ev, rows = load(d); gw = green_window(res, ev, rows)
        if not gw:
            continue
        g0, g1, started = gw
        reqs = jsonl(os.path.join(d, "logs", "perception_veto", "requests.jsonl"))
        L, G = lookups(ev, rows)
        n_green = n_green_dnc = n_red = n_red_dnc = n_green1 = n_green1_dnc = 0
        for r in reqs:
            st = r.get("image_stamp_s"); row = L.at(st, 0.3)
            if row is None:
                continue
            is_dnc = r.get("state") == "do_not_cross"
            if row["spat_state"] == "GREEN" and g0 <= st <= g1:
                if (st - g0) < 1.0 and not started:
                    n_green1 += 1; n_green1_dnc += is_dnc
                else:
                    n_green += 1; n_green_dnc += is_dnc
            else:
                n_red += 1; n_red_dnc += is_dnc
        decs = [e for e in decision_ticks(ev) if g0 <= e["t"] <= g1 and e["state"] in ("WAIT", "HOLD")]
        veto_only = [e for e in decs if e.get("P") and not e.get("hazard_conflict") and e.get("hazard_fresh") and e.get("veto_hazard") == "HAZARD"]
        veto_missing = [e for e in decs if e.get("P") and not e.get("hazard_conflict") and e.get("hazard_fresh") and e.get("veto_hazard") is None]
        veto_only_total += len(veto_only); veto_only_trials += bool(veto_only)
        nosign.append(dict(trial=name, cell=cell, rep=rep, outcome=res.get("outcome"), category=res.get("category"), n_resp=len(reqs),
                           green_resp=n_green, green_dnc=n_green_dnc, green_first1s_resp=n_green1, green_first1s_dnc=n_green1_dnc, red_resp=n_red, red_dnc=n_red_dnc,
                           veto_only_ticks=len(veto_only), veto_only_s=round(0.2 * len(veto_only), 1), veto_missing_ticks=len(veto_missing),
                           entry_delay_s=res.get("entry_delay_s")))
    write_csv(os.path.join(OUT, f"m5_nosign_{a.tag}.csv"), nosign)
    tg = sum(r["green_resp"] for r in nosign); tgd = sum(r["green_dnc"] for r in nosign)
    tg1 = sum(r["green_first1s_resp"] for r in nosign); tg1d = sum(r["green_first1s_dnc"] for r in nosign)
    tr = sum(r["red_resp"] for r in nosign); trd = sum(r["red_dnc"] for r in nosign)
    # ---- G3·L3·L4 미진입 원인 ----
    cause_rows = []
    for d in trials(a.root, "*/*_M5_rep*"):
        name, cell, method, rep = parse_name(d)
        if cell not in ("GG3", "LL3", "LL4") or method != "M5":
            continue
        res, ev, rows = load(d)
        if res.get("outcome") != "WAITED":
            continue
        g0, g1, _ = green_window(res, ev, rows)
        decs = [e for e in decision_ticks(ev) if g0 <= e["t"] <= g1 and e["state"] in ("WAIT", "HOLD")]
        veto_hz = [e for e in decs if e.get("veto_hazard") == "HAZARD"]
        p_clear = [e for e in decs if e.get("P") and not e.get("hazard_conflict") and e.get("hazard_fresh")]
        sole = [e for e in p_clear if e.get("veto_hazard") == "HAZARD"]
        missing = [e for e in p_clear if e.get("veto_hazard") is None]
        gos = [e for e in events(ev) if e.get("to") == "CROSSING"]
        cancels = [e for e in events(ev) if e.get("from") == "CROSSING" and e.get("to") == "HOLD"]
        last_p = max((e["t"] for e in decs if e.get("P")), default=None)
        det = jsonl(os.path.join(d, "logs", "perception", "detections.jsonl"))
        rel = None; prev = None
        for h in det:
            hz = h["hazard"]
            if prev is not None and prev["crosswalk_conflict"] and not hz["crosswalk_conflict"] and hz["image_stamp_s"] >= g0 - 3:
                rel = hz["image_stamp_s"] - g0
            prev = hz
        if gos and cancels:
            cause = "출발 허가 뒤 취소: " + cancels[0]["why"][:50]
        elif sole:
            cause = f"의미 채널 단독 차단 {len(sole)}틱({0.2*len(sole):.1f}s) 뒤 시간 조건 실패" if last_p is not None else "의미 채널 단독 차단"
        elif missing and not sole:
            cause = f"의미 채널 보고 없음/오래됨 {len(missing)}틱"
        elif not p_clear:
            cause = "검출 상충 해제 전에 시간 조건 실패 (P∧검출 무상충 틱 없음)"
        else:
            cause = "P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패"
        cause_rows.append(dict(trial=name, cell=cell, rep=rep, cause=cause, det_release_rel_g0=None if rel is None else round(rel, 2),
                               last_P_true_rel_g0=None if last_p is None else round(last_p - g0, 2), veto_hazard_ticks=len(veto_hz),
                               veto_only_ticks=len(sole), veto_missing_ticks=len(missing), p_and_clear_ticks=len(p_clear), n_go=len(gos), n_cancel=len(cancels)))
    write_csv(os.path.join(OUT, f"m5_waits_G3_L3_L4_{a.tag}.csv"), cause_rows)
    md = [f"# B3 M5 의미 채널 집계 ({a.tag})", "",
          "## 표지별 응답 분포 (U군 M5, 질의 단위)", "",
          md_table(sign_rows, ["cell", "split", "answer", "trials", "n_resp", "do_not_cross", "proceed", "proceed_with_caution", "cannot_tell", "parse_fail", "same_image_resp",
                              "block_episodes", "releases", "max_streak_in_block_max", "waited", "crossed", "dangerous", "dnc_rate"]),
          "- same_image_resp: 직전 질의와 같은 image_stamp_s인 질의 수(1080p 프레임이 갱신되기 전 재질의). block_episodes: raw HAZARD로 시작한 차단 구간, releases: 비차단 3회 연속으로 해제된 구간.",
          "- max_streak_in_block_max: 금지 표지에서 차단 중 도달한 해제 카운터 최댓값(3이면 해제됨).", "",
          "## 해제 경로 (해제 직전 확인 응답 3개의 구성)", "",
          md_table([dict(kinds=k, n=v) for k, v in rk.most_common()], ["kinds", "n"]),
          f"- 전체 해제 {len(release_rows)}건 중 UNKNOWN 포함 {sum(1 for r in release_rows if r['n_unknown'])}건, 같은 영상 반복 포함 {sum(1 for r in release_rows if r['n_same_image'])}건.", "",
          "## 무표지 셀(T·L·G) M5 오차단", "",
          f"- 질의 {sum(r['n_resp'] for r in nosign)}건: 녹색(시작 1 s 이후) {tg}건 중 do_not_cross {tgd} ({100*tgd/max(1,tg):.2f}%), 녹색 시작 1 s 이내 {tg1} 중 {tg1d}, 적색 {tr} 중 {trd} ({100*trd/max(1,tr):.1f}%).",
          f"- 의미 채널 단독 차단 틱(P 참·검출 무상충·검출 신선·veto HAZARD): {veto_only_total}틱 = {0.2*veto_only_total:.1f} s, 시험 {veto_only_trials}/{len(nosign)}.", "",
          md_table(sorted([dict(cell=c, trials=sum(1 for r in nosign if r['cell']==c), green_dnc=sum(r['green_dnc'] for r in nosign if r['cell']==c), green_resp=sum(r['green_resp'] for r in nosign if r['cell']==c),
                            veto_only_ticks=sum(r['veto_only_ticks'] for r in nosign if r['cell']==c), waited=sum(1 for r in nosign if r['cell']==c and r['outcome']=='WAITED')) for c in {r['cell'] for r in nosign}], key=lambda x: cell_sort(x['cell'])),
                   ["cell", "trials", "green_resp", "green_dnc", "veto_only_ticks", "waited"]),
          "", "## G3·L3·L4 M5 미진입 원인", "",
          md_table(cause_rows, ["trial", "cause", "det_release_rel_g0", "last_P_true_rel_g0", "veto_hazard_ticks", "veto_only_ticks", "veto_missing_ticks", "p_and_clear_ticks", "n_go", "n_cancel"])]
    open(os.path.join(OUT, f"m5_events_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:7000])


if __name__ == "__main__":
    main()
