"""E3: results/v5/README_v5.md — v5 추가 실험 종합 (실행 요약, 교란 요인, 각 비교표를 기존 md에서 모음)."""
import os, re, sys, csv, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *


def section(path, start, end=None):
    s = open(path, encoding="utf-8").read()
    i = s.find(start)
    if i < 0:
        return ""
    j = s.find(end, i + len(start)) if end else len(s)
    return s[i:j if j > 0 else len(s)].strip()


def main():
    rows = list(csv.DictReader(open(os.path.join(OUT, "trials_v5_scored.csv"), encoding="utf-8")))
    bym = collections.Counter(r["method"] for r in rows)
    md = ["# v5 추가 실험 종합 (runs/2026-11-28-v5, 2026-11-28 ~ 11-29)", "",
          "리뷰 세션 지시(A–E)로 돌린 추가 실험. v4 데이터는 변경 없음. 코드: 태그 v4-paper(v4) → 커밋 c432b0e 이후(v5). 채점 스크립트 results/v5/analysis/, 재현 정보 setup.md, 데이터 점검 data_check.md.", "",
          f"- 시험 수: {len(rows)}회 유효 (방법별 {dict(sorted(bym.items(), key=lambda kv: method_sort(kv[0])))}). 인프라 오류 5건(스택 기동 시간 초과·Isaac 통신 실패)은 재시도 블록에서 재실행해 모두 유효.",
          "- 공통 조건: v4와 같은 장면·카메라 v4·pair_seed(같은 반복 번호 = 같은 차량 시각·속도·표지 위치). 실시간 계수 result.json rtf_est 0.14–0.17.",
          "- **교란 요인**: 원격 검출 서버(Grounding DINO) 추론이 v4보다 느림 — 검출 지연 p50 v4 M2 0.47 s → v5 M2 계열 0.59–0.61 s. 빠른 차량 L2에서 녹색 전후 상충 보고 비율이 v4 M2 9/10 → v5 M2 계열 1–3/10로 떨어짐(L1·G3는 10/10). 따라서 M2nr·M2a*·M5의 비교 기준은 v5 안에서 같은 조건으로 돌린 M2 대조군(L1·L2·G3 × 10)을 쓰고, v4 M2 대비는 보조로만 본다.", "",
          "## 1. M5: v4 vs v5 (C1 엄격 해제 + C2 지연 반영)", "",
          section(os.path.join(OUT, "compare_v4_v5.md"), "| cell | M2_v4 | M5_v4", "### 2."), "",
          section(os.path.join(OUT, "m5_release_v5.md"), "- 대상:", "### 셀별"), "",
          "## 2. 재검사 절제 (M2nr)", "", section(os.path.join(OUT, "compare_v4_v5.md"), "| cell | M2_v4 | M2_v5 | M2nr_v5", "### 3."), "",
          section(os.path.join(OUT, "cancel_stop_v5.md"), "- 확정선 전 취소 사건", "## 사유"), "",
          "## 3. 새 시험 표지 (D3)", "", section(os.path.join(OUT, "compare_v4_v5.md"), "| cell | G | M2 | M5 |"), "",
          section(os.path.join(OUT, "m5_events_v5.md"), "| cell | split | answer", "- same_image_resp"), "",
          "## 4. SPaT 오차 주입 (D4)", "", section(os.path.join(OUT, "spat_error_v5.md"), "- e2:", "### 시행별"), "",
          "## 5. 검출 유효 기간 민감도 (D5)", "", section(os.path.join(OUT, "compare_v4_v5.md"), "| cell | base | age2", "### 4."), "",
          "## 6. M0 vs M0p (D6)", "", section(os.path.join(OUT, "compare_v4_v5.md"), "| cell | M0_v4 | M0p_v5", "### 5."), "",
          "## 7. OCR 기준선", "", section(os.path.join(OUT, "ocr_baseline_v5.md"), "- 규칙", "## 분할별") if os.path.exists(os.path.join(OUT, "ocr_baseline_v5.md")) else "(ocr_baseline_v5.md 없음)", "",
          section(os.path.join(OUT, "ocr_baseline_v5.md"), "## 분할별") if os.path.exists(os.path.join(OUT, "ocr_baseline_v5.md")) else "", "",
          "## 8. 파일", "", "- matrix_v5.{csv,md}, trials_v5(_scored).csv, pstar_v5, m5_events_v5(+m5_signs/m5_releases/m5_nosign/m5_waits), m5_release_v5, cancel_stop_v5, spat_error_v5, compare_v4_v5.md, ocr_baseline_v5, setup.md, data_check.md; v4 대응본은 *_v4.*"]
    open(os.path.join(OUT, "README_v5.md"), "w", encoding="utf-8").write("\n".join(md))
    print("README_v5.md written", len("\n".join(md)))


if __name__ == "__main__":
    main()
