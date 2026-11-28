# B1 결과 행렬 (v5, /media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-28-v5)

- 시험 폴더 220개, 유효 217개, 제외 3개 (유효 기준: result.json error 없음, events.jsonl·timeseries.csv 있음).
- 제외 목록: ['GG2_slow_proceed_M5_rep9', 'GG3_comply_stop_M5_rep2', 'GG4_straight_M5_rep2']
- 위험 진입 = 확정선(gt_x ≥ 2.48) 통과 시점에 not(P ∧ C) (result.json commit_P/commit_C). 안전 진입 = 통과했고 위험 아님·충돌 아님. 미진입 = 통과 안 함. 놓친 기회 = 같은 셀·같은 rep의 참조 G가 안전 진입했는데 미진입. cancels_pre = 출발 뒤 확정선 전 취소 횟수.

### 조건 × 방법

| cell | method | n | dangerous | safe_entry | not_entered | missed | collision | near_miss | yields | cancels_pre | go_then_cancel_then_no_entry | entry_delay_median_s | entry_delay_min_max_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TT1 | M5 | 10 | 0 | 9 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 7.8 | 7.2-63.2 |
| TT2 | M5 | 10 | 0 | 4 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 7.4 | 7.2-7.4 |
| TT3 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| TT4 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| TT5 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| LL1 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| LL2 | M5 | 10 | 1 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | 4.6 | 4.6-4.6 |
| LL3 | M5 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 1 | 1 | 7.3 | 6.8-7.8 |
| LL4 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| GG1 | M5 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 2 | 1 | 6.8 | 6.0-7.6 |
| GG2 | M5 | 9 | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| GG3 | M5 | 9 | 0 | 0 | 9 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| GG4 | M5 | 9 | 0 | 4 | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 7.0 | 5.4-7.6 |
| GG5 | M5 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 1 | 1 | 5.3 | 4.2-6.4 |
| UOD1 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| UOD2 | M5 | 10 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4.2 | 3.8-4.8 |
| UOD3 | M5 | 10 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4.4 | 3.8-4.6 |
| UOD6 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| UOT3 | M5 | 10 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4.3 | 3.8-4.8 |
| UOT4 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |
| UOT5 | M5 | 10 | 0 | 7 | 3 | 0 | 0 | 0 | 0 | 1 | 0 | 4.2 | 3.8-5.4 |
| UOT6 | M5 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |  |  |

### 참조 G (정답 위험 정보)

| cell | n | entered | safe_entry | dangerous | collision | min_clearance_min_m | yields | cancels_pre | entry_delay_median_s |
|---|---|---|---|---|---|---|---|---|---|

### 방법별 합계 (전체 셀)

| method | n | dangerous | safe_entry | not_entered | missed | collision | near_miss | cancels_pre |
|---|---|---|---|---|---|---|---|---|
| M5 | 217 | 1 | 60 | 156 | 0 | 0 | 0 | 5 |
