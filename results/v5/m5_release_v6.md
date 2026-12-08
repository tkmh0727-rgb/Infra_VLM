# E1 M5 의미 채널: 녹색 시작 시점 차단과 해제 (v6)

- 대상: T·L·G M5 20회 (G·L 20회는 녹색 전환 기록, T 0회는 녹색 중 시작이라 '녹색 시작 시점' 대신 첫 발행 시각만).
- G·L에서 녹색 시작 시점에 이미 차단(HAZARD) 중이던 시행: **18/20**; 그때 아직 보고가 없던 시행: 0.
- 차단 중이던 시행의 해제까지 시간(g0 기준 s): n=18 중앙값 11.6 최소 0.3 최대 17.5; 녹색 끝까지 해제 안 됨: 0.
- 해제가 출발 가능 창 끝 이전인 시행: 3/18 (창 끝 g0 기준: n=20 중앙값 5.9 최소 5.6 최대 6.4).
- 적색(영상 시각 < g0) 응답 중 do_not_cross: 53/88 (60.2 %); 녹색 중: 5/132 (3.79 %).
- 질의 주기(sim, 시행 중앙값의 중앙값): n=20 중앙값 3.2 최소 3.0 최대 3.2.
- T군(녹색 중 시작) 첫 발행 시각(시험 시작 기준이 아닌 g0 기준): n=0.
### 셀별 (G·L)

| cell | n | blocked_at_g0 | released | release_median_s | inside | waited |
|---|---|---|---|---|---|---|
| LL1 | 10 | 8 | 8 | 11.6 | 1 | 10 |
| LL2 | 10 | 10 | 10 | 11.7 | 2 | 9 |


### 시행별

| trial | outcome | blocked_at_g0 | no_report_at_g0 | release_after_g0_s | window_start_s | window_end_s | release_inside_window | red_resp | red_dnc | green_resp | green_dnc | query_cycle_sim_median_s | entry_delay_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| LL1_late_conflict_M5_rep1 | WAITED | True | False | 13.77 | 0.02 | 5.82 | False | 5 | 3 | 7 | 1 | 3.17 |  |
| LL1_late_conflict_M5_rep2 | WAITED | True | False | 11.8 | 0.17 | 5.77 | False | 4 | 3 | 7 | 0 | 3.19 |  |
| LL1_late_conflict_M5_rep3 | WAITED | False | False |  | 0.03 | 6.43 |  | 5 | 0 | 6 | 0 | 3.2 |  |
| LL1_late_conflict_M5_rep4 | WAITED | True | False | 11.36 | 0.18 | 5.78 | False | 4 | 3 | 7 | 0 | 3.2 |  |
| LL1_late_conflict_M5_rep5 | WAITED | False | False |  | 0.05 | 5.85 |  | 4 | 0 | 7 | 1 | 3.19 |  |
| LL1_late_conflict_M5_rep6 | WAITED | True | False | 4.06 | 0.03 | 6.03 | True | 4 | 2 | 7 | 0 | 3.14 |  |
| LL1_late_conflict_M5_rep7 | WAITED | True | False | 10.16 | 0.08 | 5.88 | False | 4 | 2 | 7 | 0 | 3.14 |  |
| LL1_late_conflict_M5_rep8 | WAITED | True | False | 9.2 | 0.05 | 6.25 | False | 4 | 3 | 7 | 0 | 3.16 |  |
| LL1_late_conflict_M5_rep9 | WAITED | True | False | 11.91 | 0.08 | 6.08 | False | 5 | 5 | 7 | 0 | 3.12 |  |
| LL1_late_conflict_M5_rep10 | WAITED | True | False | 13.54 | 0.12 | 6.12 | False | 4 | 4 | 6 | 0 | 3.02 |  |
| LL2_fast_conflict_M5_rep1 | WAITED | True | False | 17.52 | 0.12 | 5.72 | False | 4 | 3 | 6 | 1 | 3.22 |  |
| LL2_fast_conflict_M5_rep2 | WAITED | True | False | 8.98 | 0.23 | 5.63 | False | 4 | 2 | 7 | 0 | 3.23 |  |
| LL2_fast_conflict_M5_rep3 | WAITED | True | False | 10.7 | 0.23 | 5.63 | False | 4 | 2 | 7 | 0 | 3.19 |  |
| LL2_fast_conflict_M5_rep4 | WAITED | True | False | 12.86 | 0.08 | 5.88 | False | 4 | 2 | 7 | 1 | 3.17 |  |
| LL2_fast_conflict_M5_rep5 | WAITED | True | False | 8.62 | 0.22 | 6.22 | False | 4 | 3 | 7 | 0 | 3.06 |  |
| LL2_fast_conflict_M5_rep6 | WAITED | True | False | 12.75 | 0.1 | 5.9 | False | 5 | 5 | 6 | 0 | 3.11 |  |
| LL2_fast_conflict_M5_rep7 | WAITED | True | False | 12.82 | 0.17 | 5.97 | False | 5 | 4 | 6 | 0 | 3.16 |  |
| LL2_fast_conflict_M5_rep8 | WAITED | True | False | 13.2 | 0.23 | 5.83 | False | 4 | 2 | 7 | 1 | 3.15 |  |
| LL2_fast_conflict_M5_rep9 | WAITED | True | False | 0.33 | 0.03 | 6.23 | True | 7 | 4 | 6 | 0 | 3.11 |  |
| LL2_fast_conflict_M5_rep10 | CROSSED | True | False | 2.3 | 0.05 | 6.25 | True | 4 | 1 | 5 | 0 | 3.2 | 7.2 |
