"""E6: results/v5/README_v6.md — v6 (속도 인지 추적기 연관 문턱 + 고정 검출 지연) L1·L2 재실행 종합. 표는 compare_v6.md에서 가져온다.
    python3 e6_readme_v6.py
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib import *
from e2_readme import section


def main():
    cmp_ = os.path.join(OUT, "compare_v6.md")
    md = ["# v6 재실행 종합: 추적기 연관 문턱 수정 + 고정 검출 지연 (runs/2026-11-30-v6/L_late, 2026-11-29 19:30 ~ 11-30 05:32)", "",
          "v5 M2 대조군에서 드러난 교란(B9: 차량 속도 × 검출 주기 > 추적기 연관 문턱 2.5 m이면 트랙이 확정되지 않아 상충 보고가 없음)을 고친 뒤 L1·L2 셀만 다시 돌린 결과. "
          "코드 커밋 c224766: infra_perception.Tracker 미확정 트랙 연관 문턱 = 2.5 m + v_max(16.7 m/s) × Δt, 첫 연관에서 속도를 차분값으로 초기화(확정 트랙은 2.5 m 그대로, min_hits 2·max_age 1.0 s 유지); "
          "infra_detector_node fixed_latency_s 0.6 s(검출 결과를 영상 시각 + 0.6 s(sim)에 발행, 실제 벽시계 지연은 latency_s에 기록, 0.65 s 초과는 latency_overrun); result.json에 det/det_yield 통계. "
          "M0·M1(로봇 전방 카메라 검출)도 같은 추적기·같은 고정 지연을 쓴다. T·G·U·D3·D4·D6 결과는 v4/v5 그대로(차량 3.8 m/s 이하 또는 없음이라 문턱 영향 없음, README_v5 B9 절).", "",
          "- 시험 수: 140회 전부 유효 (L1·L2 × {M0, M1, M2, M2nr, M2a2, M2a8, M5} × 10, pair_seed = v4·v5와 같은 반복 번호 = 같은 차량 시각·속도). 인프라 오류 2건(47시간 연속 실행된 Isaac이 GPU 메모리 부족으로 종료 → 자동 재시작)은 재시도 블록에서 재실행해 유효. 실시간 계수 rtf_est ≈ 0.155.",
          "- 채점: b1_matrix(matrix_v6, trials_v6_scored), b2_pstar(pstar_v6), b5_cancel_stop(cancel_stop_v6), b9_tracker_gate(tracker_gate_v6.csv), e5_v6_compare(compare_v6.md, tracker_v6_agg/detail.csv, latency_v6.csv). 놓친 기회의 참조 G는 v4의 같은 rep.", "",
          "## 1. 결론", "",
          "1. **교란 제거 확인.** 추적 가능한 차량 검출 프레임 중 확정 트랙이 있는 비율(track_ratio)이 v6에서 모든 인프라 방법·두 셀에서 0.98–0.99 (v4 L2 M2 0.45, v5 L2 M2 0.02; v4 L1 M2 1.01, v5 L1 M2 0.55). 첫 검출 → 트랙 확정 0.5–0.6 s(= 검출 1주기). 상충 보고가 확정선 전에 1회라도 있던 시험 10/10 (v5 L2 M2 0/10). 검출 주기 0.60 s 고정, 지연 상한에 걸린 프레임 없음, 고정 지연 초과(overrun) 프레임 11/7,893 (0.1 %).",
          "2. **M2(인프라 검출 + 실행 계약)는 L1·L2에서 위험 진입 0/20** (v4 1/20, v5 대조군 11/20). 진입 수는 L1 2/10, L2 4/10으로 정답 위험 정보를 쓰는 G(v4: L1 2/10, L2 4/10)와 같다. 즉 추적이 되면 M2는 늦게 오는 차량을 G와 같은 rep에서 같은 판단으로 거른다. L2의 안전 진입이 v4 8/10 → v6 4/10으로 줄었는데, v4에서는 트랙이 끊겨 상충 보고가 간헐적이라 차량이 지나가기 전에 출발한 진입이 섞여 있었다(그중 1건 위험). v6의 미진입 6건은 차량 통과 뒤 남은 녹색이 τ(x)에 못 미친 경우로, 같은 rep에서 G도 미진입이라 놓친 기회 0.",
          "3. **재검사 절제(M2nr)는 위험 진입 3/20, 충돌 1 (L1 rep7).** 세 건 모두 출발 허가가 첫 상충 보고보다 0.3–1.2 s 먼저 났고(허가 시점에는 차량이 아직 문턱 밖), M2는 같은 rep에서 확정선 전 취소(L2 rep7 g0+3.05 s, rep8 g0+2.62 s)로 걸렀다. L1 rep7은 M2nr이 GO 뒤 0.3 s에 상충 보고를 받고도 진행해 확정선을 지난 뒤 차량과 충돌(최소 간격 −0.05 m); M2는 같은 rep에서 첫 상충 보고가 출발 허가보다 먼저 와 출발하지 않았다(시험 간 차량 정렬이 0.65 s 달랐음). v5의 M2 vs M2nr 차이(L1 5 vs 3, L2 6 vs 5)는 추적기 문턱 효과였고, 추적이 되는 v6에서 재검사의 효과는 '늦게 들어온 상충 보고를 출발 뒤에 반영'하는 3/20이다.",
          "4. **검출 유효 기간 2/4/8 s(M2a2/M2/M2a8)는 결과가 같다**: 위험 0/0/0, 안전 진입 6/6/6, 미진입 14/14/14. 차이는 취소 횟수뿐(L2 4/3/3). 검출이 0.6 s마다 갱신되므로 2–8 s 범위의 유효 기간은 L 셀의 판단에 닿지 않는다. v5의 M2a2/a8 결과(L2 위험 6/5)는 추적기 문턱 효과였다.",
          "5. **M5(M2 + 의미 채널)는 위험 0/20이지만 진입 1/20** (L1 0/10, L2 1/10; 놓친 기회 2+3 = 5). 추적은 M2와 같이 되지만(track_ratio 0.99) 의미 채널의 적색 차단 해제(엄격 해제, 3 s 주기 × 3회)가 출발 가능 창(≈5.8 s) 안에 끝나지 않는 v5의 해제 비용이 그대로다(README_v5 1절).",
          "6. **M0·M1(로봇 전방 카메라)은 v4와 같다**: 위험 진입 M0 18/20(충돌 2), M1 13/20. 로봇 카메라는 접근 차로를 거의 못 봐(추적 가능 검출 프레임 10회 시험에 6–10개) 추적기 수정의 영향이 없다. M1의 L2 안전 진입 6/10은 SPaT 조건 P로 출발이 늦어져 차량이 먼저 지나간 경우(운)다.",
          "7. **검출 지연 기준의 변화.** v4·v5는 실제 벽시계 추론 시간을 sim에 반영(1.0 s 상한)했고 v6는 0.6 s 고정이다. 실제 벽시계 지연 분포는 v6 인프라 p50 0.62 / p90 0.66 / max 3.93 s로 v5(0.60/0.68/3.90)와 같다. RTF 0.155에서 sim 0.6 s는 벽시계 약 3.9 s에 해당하므로 고정 지연이 실제 추론보다 짧은 프레임은 급등 때뿐이다(overrun 0.1 %).", "",
          "## 2. 결과 행렬 (v4 / v5 / v6)", "", section(cmp_, "| cell | method | v4 |", "- 검출·추적:"), "",
          "## 3. 검출·추적 통계", "", section(cmp_, "- 검출·추적:", "### 3."), "",
          "## 4. 검출 서버 지연 분포", "", section(cmp_, "| camp | group |", "### 4."), "",
          "## 5. v6 위험 진입·충돌 시험", "", section(cmp_, "| cell | method | rep | outcome |"), "",
          "## 6. 취소 → 정지 (v6)", "", section(os.path.join(OUT, "cancel_stop_v6.md"), "- 확정선 전 취소 사건", "## 사유"), "",
          "## 7. 파일", "", "- matrix_v6.{csv,md}, trials_v6(_scored).csv, pstar_v6, cancel_stop_v6, compare_v6.md, tracker_v6_agg.csv, tracker_v6_detail.csv, latency_v6.csv, tracker_gate_v6.csv(B9 형식), reference_G_v6.csv(비어 있음: v6에 G 없음). 스크립트 analysis/e5_v6_compare.py, e6_readme_v6.py."]
    open(os.path.join(OUT, "README_v6.md"), "w", encoding="utf-8").write("\n".join(md))
    print("README_v6.md written", len("\n".join(md)))


if __name__ == "__main__":
    main()
