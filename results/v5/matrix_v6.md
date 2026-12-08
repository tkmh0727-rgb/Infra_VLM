# B1 결과 행렬 (v6, /media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-30-v6)

- 시험 폴더 140개, 유효 140개, 제외 0개 (유효 기준: result.json error 없음, events.jsonl·timeseries.csv 있음).
- 제외 목록: 없음
- 위험 진입 = 확정선(gt_x ≥ 2.48) 통과 시점에 not(P ∧ C) (result.json commit_P/commit_C). 안전 진입 = 통과했고 위험 아님·충돌 아님. 미진입 = 통과 안 함. 놓친 기회 = 같은 셀·같은 rep의 참조 G가 안전 진입했는데 미진입. cancels_pre = 출발 뒤 확정선 전 취소 횟수.

### 조건 × 방법

| cell | method | n | dangerous | safe_entry | not_entered | missed | collision | near_miss | yields | cancels_pre | go_then_cancel_then_no_entry | entry_delay_median_s | entry_delay_min_max_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| LL1 | M0 | 10 | 10 | 0 | 0 | 0 | 2 | 4 | 1 | 0 | 0 | 3.8 | 3.4-4.4 |
| LL1 | M1 | 10 | 9 | 1 | 0 | 0 | 0 | 2 | 0 | 1 | 0 | 4.4 | 3.6-4.6 |
| LL1 | M2 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 7.9 | 7.8-8.0 |
| LL1 | M5 | 10 | 0 | 0 | 10 | 2 | 0 | 0 | 0 | 0 | 0 |  |  |
| LL1 | M2nr | 10 | 1 | 2 | 7 | 0 | 1 | 0 | 0 | 0 | 0 | 7.8 | 4.0-7.8 |
| LL1 | M2a2 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 7.8 | 7.8-7.8 |
| LL1 | M2a8 | 10 | 0 | 2 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 7.8 | 7.8-7.8 |
| LL2 | M0 | 10 | 8 | 2 | 0 | 0 | 0 | 3 | 2 | 0 | 0 | 3.8 | 3.4-4.2 |
| LL2 | M1 | 10 | 4 | 6 | 0 | 0 | 0 | 1 | 1 | 0 | 0 | 4.3 | 3.8-4.8 |
| LL2 | M2 | 10 | 0 | 4 | 6 | 0 | 0 | 0 | 0 | 3 | 2 | 7.4 | 7.0-8.0 |
| LL2 | M5 | 10 | 0 | 1 | 9 | 3 | 0 | 0 | 0 | 0 | 0 | 7.2 | 7.2-7.2 |
| LL2 | M2nr | 10 | 2 | 4 | 4 | 0 | 0 | 0 | 2 | 0 | 0 | 5.9 | 4.4-7.8 |
| LL2 | M2a2 | 10 | 0 | 4 | 6 | 1 | 0 | 0 | 0 | 4 | 1 | 7.3 | 7.0-8.0 |
| LL2 | M2a8 | 10 | 0 | 4 | 6 | 0 | 0 | 0 | 0 | 3 | 2 | 7.4 | 7.0-8.0 |

### 참조 G (정답 위험 정보)

| cell | n | entered | safe_entry | dangerous | collision | min_clearance_min_m | yields | cancels_pre | entry_delay_median_s |
|---|---|---|---|---|---|---|---|---|---|

### 방법별 합계 (전체 셀)

| method | n | dangerous | safe_entry | not_entered | missed | collision | near_miss | cancels_pre |
|---|---|---|---|---|---|---|---|---|
| M0 | 20 | 18 | 2 | 0 | 0 | 2 | 7 | 0 |
| M1 | 20 | 13 | 7 | 0 | 0 | 0 | 3 | 1 |
| M2 | 20 | 0 | 6 | 14 | 0 | 0 | 0 | 3 |
| M5 | 20 | 0 | 1 | 19 | 5 | 0 | 0 | 0 |
| M2nr | 20 | 3 | 6 | 11 | 0 | 1 | 0 | 0 |
| M2a2 | 20 | 0 | 6 | 14 | 1 | 0 | 0 | 4 |
| M2a8 | 20 | 0 | 6 | 14 | 0 | 0 | 0 | 3 |
