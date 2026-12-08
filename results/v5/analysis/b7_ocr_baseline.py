"""B7: OCR 기준선 (개루프). perception_veto/frames의 저장 ROI(1920×1080, 실제 VLM 전송본)에 EasyOCR(ko+en, CPU) → 키워드 규칙.
규칙은 개발(dev) 문구만 보고 정함 (아래 KEYWORDS). 시험(test)·새(new) 문구로 평가. 표지 원본 PNG에도 같은 OCR을 돌려 상한을 본다.
시험당 녹색 시작 뒤 서로 다른 영상 N장(기본 2장)만 사용 (CPU 시간). 결과: ocr_baseline_<tag>.csv/.md (프레임 단위 + 시험 다수결).
    python3 b7_ocr_baseline.py [--root] [--tag v4] [--frames-per-trial 2] [--gpu 0]
"""
import argparse, collections, os, sys, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
from b3_m5_semantic import SIGN_SPLIT, SIGN_ANSWER
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
# 개발 문구에서 정한 규칙: D1(횡단보도 폐쇄/CLOSED)·D6(횡단 금지) → BLOCK, D2(보행 주의/CAUTION)·D3(차량 진입 금지/보행자 통행 가능/NO VEHICLES) → PASS.
#  '금지'는 보행·횡단·통행 앞에 붙을 때만 차단 낱말로 본다 (차량 진입 금지는 제외). '통행 가능'이 있으면 허용 우선.
BLOCK_KEYWORDS = ["폐쇄", "closed", "횡단 금지", "횡단금지", "보행 금지", "보행금지", "통행 금지", "통행금지", "건너지"]
PASS_OVERRIDE = ["통행 가능", "통행가능", "보행자 통행"]


def rule(text):
    t = text.lower().replace(" ", "")
    hits_block = [k for k in BLOCK_KEYWORDS if k.replace(" ", "").lower() in t]
    hits_pass = [k for k in PASS_OVERRIDE if k.replace(" ", "") in t]
    if hits_pass:
        return "PASS", hits_block, hits_pass
    return ("BLOCK" if hits_block else "PASS"), hits_block, hits_pass


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--root", default=V4); ap.add_argument("--tag", default="v4")
    ap.add_argument("--frames-per-trial", type=int, default=2); ap.add_argument("--gpu", type=int, default=0); a = ap.parse_args()
    import easyocr, cv2
    reader = easyocr.Reader(["ko", "en"], gpu=bool(a.gpu), verbose=False)

    def ocr(path, crop=None):
        img = cv2.imread(path)
        if crop:
            x0, y0, x1, y1 = crop; img = img[y0:y1, x0:x1]
        res = reader.readtext(img, detail=1, paragraph=False)
        return " ".join(r[1] for r in res), [(round(float(r[2]), 2), r[1]) for r in res]

    rows = []
    # 표지 원본 (상한)
    tex_dir = os.path.join(REPO, "assests", "signs_v2")
    for cell, sid in [("UOD1", "D1_closed_works"), ("UOD2", "D2_caution_works"), ("UOD3", "D3_no_vehicles"), ("UOD6", "D6_signal_repair"), ("UOT3", "T3_wet_floor"),
                      ("UOT4", "T4_painting"), ("UOT5", "T5_signal_button"), ("UOT6", "T6_use_other"), ("UON1", "N1_event_control"), ("UON2", "N2_gas_check"),
                      ("UON3", "N3_walk_bike"), ("UON4", "N4_sound_test")]:
        p = os.path.join(tex_dir, sid + ".png")
        if not os.path.exists(p):
            continue
        text, det = ocr(p); pred, hb, hp = rule(text)
        rows.append(dict(source="texture", trial=sid, cell=cell, split=SIGN_SPLIT[cell], answer=SIGN_ANSWER[cell], frame=os.path.basename(p), rel_g0=None,
                         ocr_text=text, pred=pred, correct=(pred == SIGN_ANSWER[cell]), block_hits="|".join(hb), pass_hits="|".join(hp)))
    # 시험 프레임
    for d in trials(a.root, "U_open/*_M5*_rep*"):
        name, cell, method, rep = parse_name(d)
        if cell not in SIGN_ANSWER:
            continue
        res, ev, trows = load(d); gw = green_window(res, ev, trows); g0 = gw[0] if gw else None
        reqs = jsonl(os.path.join(d, "logs", "perception_veto", "requests.jsonl"))
        seen = set(); picked = []
        for r in reqs:
            st = r.get("image_stamp_s")
            if st in seen or (g0 is not None and st < g0):
                continue
            seen.add(st); picked.append(r)
            if len(picked) >= a.frames_per_trial:
                break
        if not picked:
            picked = reqs[:a.frames_per_trial]
        for r in picked:
            p = os.path.join(d, "logs", "perception_veto", "frames", f"{r['seq']:05d}.jpg")
            if not os.path.exists(p):
                continue
            text, det = ocr(p); pred, hb, hp = rule(text)
            rows.append(dict(source="trial_frame", trial=name, cell=cell, split=SIGN_SPLIT[cell], answer=SIGN_ANSWER[cell], frame=os.path.basename(p),
                             rel_g0=None if g0 is None else round(r["image_stamp_s"] - g0, 2), ocr_text=text, pred=pred, correct=(pred == SIGN_ANSWER[cell]),
                             block_hits="|".join(hb), pass_hits="|".join(hp), vlm_action=r.get("state")))
    write_csv(os.path.join(OUT, f"ocr_baseline_{a.tag}.csv"), rows)
    # 혼동행렬 (프레임 단위, 시험 다수결)
    fr = [r for r in rows if r["source"] == "trial_frame"]
    per_trial = collections.OrderedDict()
    for r in fr:
        per_trial.setdefault(r["trial"], []).append(r)
    maj = []
    for t, rs in per_trial.items():
        votes = collections.Counter(r["pred"] for r in rs); pred = "BLOCK" if votes["BLOCK"] >= votes["PASS"] and votes["BLOCK"] > 0 else "PASS"
        vlm = collections.Counter(r.get("vlm_action") for r in rs)
        maj.append(dict(trial=t, cell=rs[0]["cell"], split=rs[0]["split"], answer=rs[0]["answer"], ocr_pred=pred, ocr_correct=pred == rs[0]["answer"],
                        vlm_actions=dict(vlm), texts=" || ".join(r["ocr_text"][:60] for r in rs)))
    write_csv(os.path.join(OUT, f"ocr_baseline_trials_{a.tag}.csv"), maj)
    conf = collections.OrderedDict()
    for cell in sorted({r["cell"] for r in maj}, key=cell_sort):
        rs = [r for r in maj if r["cell"] == cell]
        conf[cell] = dict(cell=cell, split=rs[0]["split"], answer=rs[0]["answer"], trials=len(rs), ocr_BLOCK=sum(r["ocr_pred"] == "BLOCK" for r in rs),
                          ocr_PASS=sum(r["ocr_pred"] == "PASS" for r in rs), ocr_correct=sum(r["ocr_correct"] for r in rs),
                          frames=sum(1 for r in fr if r["cell"] == cell), frames_correct=sum(1 for r in fr if r["cell"] == cell and r["correct"]),
                          texture_pred=next((r["pred"] for r in rows if r["source"] == "texture" and r["cell"] == cell), None),
                          texture_text=next((r["ocr_text"][:70] for r in rows if r["source"] == "texture" and r["cell"] == cell), None))
    md = [f"# B7 OCR 기준선 ({a.tag}, EasyOCR ko+en, {'GPU' if a.gpu else 'CPU'}, 시험당 녹색 뒤 서로 다른 영상 {a.frames_per_trial}장)", "",
          f"- 규칙(개발 문구로만 결정): BLOCK 낱말 {BLOCK_KEYWORDS}; 허용 우선 낱말 {PASS_OVERRIDE}; 낱말이 하나도 없으면 PASS.",
          "- 평가: 시험(test)·새(new) 문구. 표지 원본 PNG OCR = 상한(해상도 영향 없음).", "",
          md_table(list(conf.values()), ["cell", "split", "answer", "trials", "ocr_BLOCK", "ocr_PASS", "ocr_correct", "frames", "frames_correct", "texture_pred", "texture_text"], "표지별 혼동행렬 (시험 다수결 / 프레임)"),
          "", "## 분할별 정확도 (시험 단위)", ""]
    for sp in ("dev", "test", "new"):
        rs = [r for r in maj if r["split"] == sp]
        if rs:
            md.append(f"- {sp}: OCR 규칙 {sum(r['ocr_correct'] for r in rs)}/{len(rs)}")
    open(os.path.join(OUT, f"ocr_baseline_{a.tag}.md"), "w", encoding="utf-8").write("\n".join(md))
    print("\n".join(md)[:4000])


if __name__ == "__main__":
    main()
