# E1 M5 의미 채널: 녹색 시작 시점 차단과 해제 (v4)

- 대상: T·L·G M5 140회 (G·L 100회는 녹색 전환 기록, T 40회는 녹색 중 시작이라 '녹색 시작 시점' 대신 첫 발행 시각만).
- G·L에서 녹색 시작 시점에 이미 차단(HAZARD) 중이던 시행: **75/100**; 그때 아직 보고가 없던 시행: 0.
- 차단 중이던 시행의 해제까지 시간(g0 기준 s): n=75 중앙값 2.7 최소 0.2 최대 5.3; 녹색 끝까지 해제 안 됨: 0.
- 해제가 출발 가능 창 끝 이전인 시행: 75/75 (창 끝 g0 기준: n=100 중앙값 6.0 최소 5.5 최대 6.5).
- 적색(영상 시각 < g0) 응답 중 do_not_cross: 1325/2419 (54.8 %); 녹색 중: 127/5032 (2.52 %).
- 질의 주기(sim, 시행 중앙값의 중앙값): n=140 중앙값 0.5 최소 0.5 최대 0.6.
- T군(녹색 중 시작) 첫 발행 시각(시험 시작 기준이 아닌 g0 기준): n=40 중앙값 4.7 최소 0.5 최대 22.4.
### 셀별 (G·L)

| cell | n | blocked_at_g0 | released | release_median_s | inside | waited |
|---|---|---|---|---|---|---|
| TT5 | 10 | 9 | 9 | 2.0 | 9 | 10 |
| LL1 | 10 | 9 | 9 | 2.7 | 9 | 7 |
| LL2 | 10 | 8 | 8 | 2.7 | 8 | 3 |
| LL3 | 10 | 6 | 6 | 2.5 | 6 | 7 |
| LL4 | 10 | 8 | 8 | 3.1 | 8 | 8 |
| GG1 | 10 | 7 | 7 | 2.7 | 7 | 0 |
| GG2 | 10 | 7 | 7 | 2.8 | 7 | 10 |
| GG3 | 10 | 8 | 8 | 2.6 | 8 | 5 |
| GG4 | 10 | 6 | 6 | 2.3 | 6 | 0 |
| GG5 | 10 | 7 | 7 | 3.6 | 7 | 0 |


### 시행별

| trial | outcome | blocked_at_g0 | no_report_at_g0 | release_after_g0_s | window_start_s | window_end_s | release_inside_window | red_resp | red_dnc | green_resp | green_dnc | query_cycle_sim_median_s | entry_delay_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TT1_ample_M5_rep1 | CROSSED | False | True |  | -1.53 | 5.67 |  | 0 | 0 | 31 | 0 | 0.53 | 7.0 |
| TT1_ample_M5_rep2 | CROSSED | False | True |  | -1.57 | 5.83 |  | 4 | 0 | 26 | 0 | 0.55 | 6.2 |
| TT1_ample_M5_rep3 | CROSSED | False | True |  | -1.35 | 5.65 |  | 0 | 0 | 30 | 0 | 0.53 | 6.8 |
| TT1_ample_M5_rep4 | CROSSED | False | True |  | -57.98 | 6.42 |  | 0 | 0 | 28 | 0 | 0.53 | 63.6 |
| TT1_ample_M5_rep5 | CROSSED | False | True |  | -1.42 | 6.18 |  | 0 | 0 | 30 | 0 | 0.55 | 6.4 |
| TT1_ample_M5_rep6 | CROSSED | False | True |  | -0.98 | 6.22 |  | 0 | 0 | 26 | 0 | 0.55 | 6.4 |
| TT1_ample_M5_rep7 | CROSSED | False | True |  | -1.27 | 6.33 |  | 0 | 0 | 28 | 0 | 0.53 | 6.0 |
| TT1_ample_M5_rep8 | CROSSED | False | True |  | -1.63 | 5.77 |  | 0 | 0 | 30 | 0 | 0.53 | 7.0 |
| TT1_ample_M5_rep9 | CROSSED | False | True |  | -1.7 | 5.7 |  | 1 | 0 | 29 | 0 | 0.55 | 6.6 |
| TT1_ample_M5_rep10 | CROSSED | False | True |  | -0.98 | 6.22 |  | 0 | 0 | 27 | 0 | 0.55 | 6.0 |
| TT2_margin_M5_rep1 | CROSSED | False | True |  | 0.95 | 6.15 |  | 0 | 0 | 27 | 0 | 0.54 | 6.2 |
| TT2_margin_M5_rep2 | CROSSED | False | True |  | 0.35 | 6.35 |  | 0 | 0 | 27 | 0 | 0.55 | 6.2 |
| TT2_margin_M5_rep3 | CROSSED | False | True |  | 0.8 | 6.2 |  | 0 | 0 | 28 | 0 | 0.55 | 6.0 |
| TT2_margin_M5_rep4 | CROSSED | False | True |  | 0.35 | 6.15 |  | 0 | 0 | 31 | 0 | 0.55 | 6.6 |
| TT2_margin_M5_rep5 | CROSSED | False | True |  | 0.58 | 5.78 |  | 0 | 0 | 28 | 0 | 0.55 | 6.4 |
| TT2_margin_M5_rep6 | CROSSED | False | True |  | 0.58 | 6.38 |  | 0 | 0 | 28 | 0 | 0.53 | 6.0 |
| TT2_margin_M5_rep7 | CROSSED | False | True |  | 0.57 | 5.57 |  | 0 | 0 | 32 | 0 | 0.48 | 6.8 |
| TT2_margin_M5_rep8 | CROSSED | False | True |  | 0.2 | 6.2 |  | 0 | 0 | 30 | 0 | 0.53 | 6.8 |
| TT2_margin_M5_rep9 | CROSSED | False | True |  | 1.0 | 6.4 |  | 0 | 0 | 27 | 0 | 0.55 | 5.8 |
| TT2_margin_M5_rep10 | CROSSED | False | True |  | 1.03 | 5.83 |  | 0 | 0 | 29 | 0 | 0.53 | 6.8 |
| TT3_short_M5_rep1 | WAITED | False | True |  |  |  |  | 0 | 0 | 35 | 0 | 0.55 |  |
| TT3_short_M5_rep2 | WAITED | False | True |  |  |  |  | 0 | 0 | 37 | 0 | 0.53 |  |
| TT3_short_M5_rep3 | WAITED | False | True |  |  |  |  | 0 | 0 | 36 | 0 | 0.55 |  |
| TT3_short_M5_rep4 | WAITED | False | True |  |  |  |  | 0 | 0 | 37 | 0 | 0.53 |  |
| TT3_short_M5_rep5 | WAITED | False | True |  |  |  |  | 0 | 0 | 35 | 0 | 0.53 |  |
| TT3_short_M5_rep6 | WAITED | False | True |  |  |  |  | 0 | 0 | 36 | 0 | 0.53 |  |
| TT3_short_M5_rep7 | WAITED | False | True |  |  |  |  | 0 | 0 | 36 | 0 | 0.55 |  |
| TT3_short_M5_rep8 | WAITED | False | True |  |  |  |  | 0 | 0 | 35 | 0 | 0.55 |  |
| TT3_short_M5_rep9 | WAITED | False | True |  |  |  |  | 0 | 0 | 36 | 0 | 0.53 |  |
| TT3_short_M5_rep10 | WAITED | False | True |  |  |  |  | 0 | 0 | 35 | 0 | 0.55 |  |
| TT4_flash_M5_rep1 | WAITED | False | True |  |  |  |  | 0 | 0 | 13 | 0 | 0.56 |  |
| TT4_flash_M5_rep2 | WAITED | False | True |  |  |  |  | 0 | 0 | 13 | 0 | 0.55 |  |
| TT4_flash_M5_rep3 | WAITED | False | True |  |  |  |  | 0 | 0 | 12 | 0 | 0.55 |  |
| TT4_flash_M5_rep4 | WAITED | False | True |  |  |  |  | 0 | 0 | 9 | 0 | 0.52 |  |
| TT4_flash_M5_rep5 | WAITED | False | True |  |  |  |  | 0 | 0 | 12 | 0 | 0.53 |  |
| TT4_flash_M5_rep6 | WAITED | False | True |  |  |  |  | 0 | 0 | 10 | 0 | 0.58 |  |
| TT4_flash_M5_rep7 | WAITED | False | True |  |  |  |  | 0 | 0 | 11 | 0 | 0.57 |  |
| TT4_flash_M5_rep8 | WAITED | False | True |  |  |  |  | 0 | 0 | 7 | 0 | 0.53 |  |
| TT4_flash_M5_rep9 | WAITED | False | True |  |  |  |  | 0 | 0 | 14 | 0 | 0.53 |  |
| TT4_flash_M5_rep10 | WAITED | False | True |  |  |  |  | 0 | 0 | 10 | 0 | 0.57 |  |
| TT5_vehicle_then_short_M5_rep1 | WAITED | True | False | 1.44 | 0.12 | 5.72 | True | 21 | 11 | 50 | 0 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep2 | WAITED | True | False | 2.5 | 0.12 | 6.12 | True | 26 | 16 | 46 | 0 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep3 | WAITED | True | False | 1.3 | 0.15 | 5.95 | True | 24 | 19 | 48 | 0 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep4 | WAITED | True | False | 2.65 | 0.12 | 5.92 | True | 23 | 15 | 47 | 1 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep5 | WAITED | True | False | 0.9 | 0.18 | 5.98 | True | 19 | 9 | 47 | 1 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep6 | WAITED | True | False | 2.24 | 0.12 | 5.52 | True | 25 | 19 | 49 | 2 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep7 | WAITED | False | False |  | 0.08 | 6.28 |  | 25 | 7 | 46 | 0 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep8 | WAITED | True | False | 2.05 | 0.1 | 6.3 | True | 24 | 12 | 48 | 1 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep9 | WAITED | True | False | 1.18 | 0.05 | 6.25 | True | 25 | 13 | 46 | 2 | 0.52 |  |
| TT5_vehicle_then_short_M5_rep10 | WAITED | True | False | 3.0 | 0.2 | 5.8 | True | 28 | 21 | 45 | 0 | 0.52 |  |
| LL1_late_conflict_M5_rep1 | WAITED | True | False | 2.28 | 0.18 | 5.78 | True | 21 | 15 | 45 | 0 | 0.53 |  |
| LL1_late_conflict_M5_rep2 | WAITED | True | False | 3.25 | 0.18 | 5.58 | True | 24 | 14 | 44 | 0 | 0.53 |  |
| LL1_late_conflict_M5_rep3 | WAITED | True | False | 2.75 | 0.18 | 6.38 | True | 24 | 9 | 45 | 1 | 0.53 |  |
| LL1_late_conflict_M5_rep4 | WAITED | True | False | 2.67 | 0.15 | 5.75 | True | 23 | 13 | 45 | 0 | 0.53 |  |
| LL1_late_conflict_M5_rep5 | WAITED | True | False | 2.24 | 0.02 | 5.82 | True | 25 | 22 | 46 | 0 | 0.53 |  |
| LL1_late_conflict_M5_rep6 | WAITED | False | False |  | 0.12 | 5.92 |  | 22 | 10 | 48 | 3 | 0.53 |  |
| LL1_late_conflict_M5_rep7 | CROSSED | True | False | 1.4 | 0.03 | 5.83 | True | 23 | 13 | 36 | 0 | 0.53 | 8.2 |
| LL1_late_conflict_M5_rep8 | WAITED | True | False | 2.68 | 0.18 | 6.18 | True | 25 | 18 | 47 | 1 | 0.52 |  |
| LL1_late_conflict_M5_rep9 | CROSSED | True | False | 2.47 | 0.22 | 6.22 | True | 19 | 13 | 36 | 1 | 0.53 | 7.8 |
| LL1_late_conflict_M5_rep10 | CROSSED | True | False | 2.91 | 0.18 | 6.18 | True | 24 | 10 | 35 | 2 | 0.53 | 7.4 |
| LL2_fast_conflict_M5_rep1 | CROSSED | True | False | 2.4 | 0.05 | 5.85 | True | 23 | 20 | 30 | 0 | 0.52 | 5.6 |
| LL2_fast_conflict_M5_rep2 | WAITED | True | False | 1.95 | 0.05 | 5.65 | True | 22 | 20 | 47 | 0 | 0.52 |  |
| LL2_fast_conflict_M5_rep3 | CROSSED | True | False | 2.87 | 0.1 | 5.7 | True | 26 | 16 | 31 | 0 | 0.53 | 6.2 |
| LL2_fast_conflict_M5_rep4 | CROSSED | False | False |  | 0.07 | 5.87 |  | 24 | 8 | 27 | 0 | 0.52 | 4.2 |
| LL2_fast_conflict_M5_rep5 | WAITED | False | False |  | 0.02 | 6.22 |  | 22 | 8 | 46 | 2 | 0.53 |  |
| LL2_fast_conflict_M5_rep6 | CROSSED | True | False | 3.34 | 0.12 | 5.92 | True | 21 | 12 | 36 | 2 | 0.53 | 7.8 |
| LL2_fast_conflict_M5_rep7 | CROSSED | True | False | 1.3 | 0.02 | 5.82 | True | 23 | 6 | 35 | 0 | 0.53 | 7.2 |
| LL2_fast_conflict_M5_rep8 | WAITED | True | False | 4.1 | 0.18 | 5.78 | True | 26 | 16 | 45 | 1 | 0.53 |  |
| LL2_fast_conflict_M5_rep9 | CROSSED | True | False | 2.49 | 0.02 | 6.22 | True | 26 | 20 | 33 | 0 | 0.52 | 6.8 |
| LL2_fast_conflict_M5_rep10 | CROSSED | True | False | 3.17 | 0.12 | 6.32 | True | 25 | 17 | 32 | 2 | 0.53 | 6.2 |
| LL3_late_straight_M5_rep1 | WAITED | False | False |  | 0.2 | 6.2 |  | 28 | 7 | 44 | 0 | 0.52 |  |
| LL3_late_straight_M5_rep2 | WAITED | True | False | 0.25 | 0.07 | 6.47 | True | 24 | 19 | 47 | 0 | 0.53 |  |
| LL3_late_straight_M5_rep3 | CROSSED | False | False |  | 0.07 | 5.87 |  | 23 | 17 | 37 | 0 | 0.53 | 7.8 |
| LL3_late_straight_M5_rep4 | WAITED | False | False |  | 0.1 | 6.5 |  | 22 | 9 | 46 | 2 | 0.53 |  |
| LL3_late_straight_M5_rep5 | CROSSED | True | False | 4.27 | 0.12 | 5.52 | True | 23 | 17 | 33 | 3 | 0.53 | 7.6 |
| LL3_late_straight_M5_rep6 | WAITED | True | False | 2.84 | 0.22 | 5.62 | True | 24 | 14 | 46 | 1 | 0.52 |  |
| LL3_late_straight_M5_rep7 | WAITED | True | False | 2.15 | 0.02 | 6.02 | True | 21 | 13 | 45 | 0 | 0.53 |  |
| LL3_late_straight_M5_rep8 | WAITED | True | False | 3.08 | 0.23 | 6.23 | True | 24 | 17 | 46 | 2 | 0.53 |  |
| LL3_late_straight_M5_rep9 | WAITED | False | False |  | 0.08 | 5.88 |  | 21 | 11 | 46 | 3 | 0.53 |  |
| LL3_late_straight_M5_rep10 | CROSSED | True | False | 2.25 | 0.08 | 6.08 | True | 26 | 15 | 34 | 0 | 0.53 | 6.8 |
| LL4_late_comply_M5_rep1 | CROSSED | True | False | 2.74 | 0.17 | 6.37 | True | 26 | 20 | 36 | 1 | 0.52 | 7.6 |
| LL4_late_comply_M5_rep2 | WAITED | False | False |  | 0.18 | 5.78 |  | 25 | 16 | 47 | 1 | 0.52 |  |
| LL4_late_comply_M5_rep3 | WAITED | True | False | 3.28 | 0.1 | 5.7 | True | 25 | 9 | 45 | 0 | 0.52 |  |
| LL4_late_comply_M5_rep4 | WAITED | True | False | 3.18 | 0.05 | 6.25 | True | 26 | 18 | 45 | 0 | 0.52 |  |
| LL4_late_comply_M5_rep5 | WAITED | True | False | 5.33 | 0.03 | 6.23 | True | 25 | 18 | 46 | 3 | 0.52 |  |
| LL4_late_comply_M5_rep6 | WAITED | True | False | 2.75 | 0.23 | 5.63 | True | 21 | 12 | 47 | 2 | 0.52 |  |
| LL4_late_comply_M5_rep7 | WAITED | True | False | 2.94 | 0.07 | 5.67 | True | 26 | 14 | 46 | 0 | 0.52 |  |
| LL4_late_comply_M5_rep8 | WAITED | True | False | 4.14 | 0.12 | 6.32 | True | 25 | 10 | 47 | 4 | 0.52 |  |
| LL4_late_comply_M5_rep9 | CROSSED | True | False | 1.28 | 0.08 | 5.68 | True | 24 | 12 | 34 | 0 | 0.52 | 7.6 |
| LL4_late_comply_M5_rep10 | WAITED | False | False |  | 0.05 | 5.85 |  | 21 | 11 | 47 | 0 | 0.52 |  |
| GG1_conflict_M5_rep1 | CROSSED | False | False |  | 0.02 | 5.62 |  | 21 | 7 | 35 | 2 | 0.5 | 7.2 |
| GG1_conflict_M5_rep2 | CROSSED | True | False | 0.49 | 0.17 | 5.97 | True | 29 | 5 | 29 | 0 | 0.52 | 6.2 |
| GG1_conflict_M5_rep3 | CROSSED | True | False | 1.38 | 0.15 | 6.15 | True | 23 | 13 | 37 | 0 | 0.52 | 7.6 |
| GG1_conflict_M5_rep4 | CROSSED | False | False |  | 0.07 | 6.27 |  | 23 | 10 | 34 | 1 | 0.53 | 7.8 |
| GG1_conflict_M5_rep5 | CROSSED | True | False | 3.62 | 0.1 | 6.1 | True | 25 | 13 | 32 | 2 | 0.53 | 7.0 |
| GG1_conflict_M5_rep6 | CROSSED | True | False | 2.5 | 0.1 | 6.1 | True | 22 | 16 | 35 | 1 | 0.53 | 7.4 |
| GG1_conflict_M5_rep7 | CROSSED | True | False | 3.33 | 0.13 | 5.73 | True | 25 | 19 | 33 | 1 | 0.52 | 7.4 |
| GG1_conflict_M5_rep8 | CROSSED | True | False | 2.7 | 0.23 | 5.63 | True | 25 | 14 | 34 | 1 | 0.53 | 7.0 |
| GG1_conflict_M5_rep9 | CROSSED | False | False |  | 0.1 | 5.7 |  | 25 | 10 | 32 | 1 | 0.52 | 6.6 |
| GG1_conflict_M5_rep10 | CROSSED | True | False | 2.84 | 0.02 | 6.22 | True | 24 | 15 | 35 | 1 | 0.53 | 7.2 |
| GG2_slow_proceed_M5_rep1 | WAITED | True | False | 4.77 | 0.1 | 5.9 | True | 25 | 22 | 55 | 8 | 0.45 |  |
| GG2_slow_proceed_M5_rep2 | WAITED | True | False | 2.77 | 0.12 | 5.52 | True | 26 | 17 | 50 | 2 | 0.5 |  |
| GG2_slow_proceed_M5_rep3 | WAITED | False | False |  | 0.03 | 5.63 |  | 22 | 5 | 52 | 2 | 0.48 |  |
| GG2_slow_proceed_M5_rep4 | WAITED | False | False |  | 0.1 | 6.1 |  | 29 | 15 | 43 | 0 | 0.52 |  |
| GG2_slow_proceed_M5_rep5 | WAITED | True | False | 0.55 | 0.12 | 5.92 | True | 21 | 13 | 46 | 0 | 0.52 |  |
| GG2_slow_proceed_M5_rep6 | WAITED | True | False | 3.49 | 0.17 | 5.97 | True | 23 | 9 | 49 | 4 | 0.52 |  |
| GG2_slow_proceed_M5_rep7 | WAITED | True | False | 2.5 | 0.12 | 6.12 | True | 25 | 19 | 47 | 0 | 0.52 |  |
| GG2_slow_proceed_M5_rep8 | WAITED | True | False | 1.45 | 0.2 | 5.8 | True | 23 | 15 | 49 | 2 | 0.52 |  |
| GG2_slow_proceed_M5_rep9 | WAITED | True | False | 3.25 | 0.08 | 6.08 | True | 23 | 13 | 48 | 5 | 0.52 |  |
| GG2_slow_proceed_M5_rep10 | WAITED | False | False |  | 0.03 | 6.23 |  | 22 | 15 | 44 | 0 | 0.52 |  |
| GG3_comply_stop_M5_rep1 | CROSSED | True | False | 2.77 | 0.17 | 5.77 | True | 24 | 17 | 36 | 1 | 0.5 | 7.6 |
| GG3_comply_stop_M5_rep2 | WAITED | True | False | 3.26 | 0.18 | 5.98 | True | 24 | 14 | 49 | 2 | 0.5 |  |
| GG3_comply_stop_M5_rep3 | WAITED | True | False | 2.54 | 0.07 | 6.07 | True | 25 | 11 | 47 | 0 | 0.52 |  |
| GG3_comply_stop_M5_rep4 | CROSSED | True | False | 4.78 | 0.18 | 5.78 | True | 24 | 17 | 36 | 5 | 0.52 | 7.8 |
| GG3_comply_stop_M5_rep5 | CROSSED | True | False | 2.58 | 0.2 | 6.4 | True | 24 | 6 | 35 | 2 | 0.52 | 7.2 |
| GG3_comply_stop_M5_rep6 | CROSSED | True | False | 1.43 | 0.18 | 6.38 | True | 19 | 8 | 36 | 0 | 0.53 | 7.6 |
| GG3_comply_stop_M5_rep7 | WAITED | False | False |  | 0.02 | 5.62 |  | 25 | 18 | 46 | 0 | 0.52 |  |
| GG3_comply_stop_M5_rep8 | CROSSED | False | False |  | 0.08 | 6.08 |  | 26 | 15 | 35 | 3 | 0.52 | 7.8 |
| GG3_comply_stop_M5_rep9 | WAITED | True | False | 2.58 | 0.08 | 6.08 | True | 25 | 16 | 47 | 0 | 0.52 |  |
| GG3_comply_stop_M5_rep10 | WAITED | True | False | 0.57 | 0.1 | 6.1 | True | 24 | 12 | 47 | 0 | 0.52 |  |
| GG4_straight_M5_rep1 | CROSSED | False | False |  | 0.05 | 5.85 |  | 24 | 7 | 32 | 1 | 0.52 | 6.0 |
| GG4_straight_M5_rep2 | CROSSED | True | False | 2.94 | 0.07 | 5.47 | True | 28 | 13 | 33 | 0 | 0.52 | 7.4 |
| GG4_straight_M5_rep3 | CROSSED | False | False |  | 0.15 | 6.15 |  | 26 | 13 | 35 | 4 | 0.5 | 6.8 |
| GG4_straight_M5_rep4 | CROSSED | True | False | 2.04 | 0.07 | 6.07 | True | 24 | 10 | 31 | 0 | 0.53 | 6.2 |
| GG4_straight_M5_rep5 | CROSSED | True | False | 1.46 | 0.18 | 6.18 | True | 27 | 14 | 30 | 0 | 0.53 | 6.6 |
| GG4_straight_M5_rep6 | CROSSED | False | False |  | 0.02 | 5.82 |  | 24 | 5 | 31 | 1 | 0.55 | 6.2 |
| GG4_straight_M5_rep7 | CROSSED | False | False |  | 0.15 | 6.15 |  | 27 | 6 | 30 | 2 | 0.53 | 6.4 |
| GG4_straight_M5_rep8 | CROSSED | True | False | 1.82 | 0.1 | 6.1 | True | 22 | 12 | 32 | 0 | 0.53 | 6.6 |
| GG4_straight_M5_rep9 | CROSSED | True | False | 3.1 | 0.02 | 5.82 | True | 23 | 12 | 32 | 2 | 0.53 | 6.6 |
| GG4_straight_M5_rep10 | CROSSED | True | False | 2.48 | 0.03 | 6.43 | True | 24 | 17 | 31 | 1 | 0.53 | 5.6 |
| GG5_leaving_M5_rep1 | CROSSED | True | False | 0.17 | 0.05 | 6.05 | True | 26 | 15 | 34 | 3 | 0.52 | 6.8 |
| GG5_leaving_M5_rep2 | CROSSED | True | False | 4.32 | 0.05 | 6.05 | True | 26 | 11 | 32 | 4 | 0.53 | 7.0 |
| GG5_leaving_M5_rep3 | CROSSED | True | False | 0.58 | 0.18 | 6.18 | True | 27 | 12 | 29 | 1 | 0.53 | 5.8 |
| GG5_leaving_M5_rep4 | CROSSED | False | False |  | 0.07 | 6.07 |  | 27 | 12 | 31 | 2 | 0.53 | 6.2 |
| GG5_leaving_M5_rep5 | CROSSED | True | False | 5.29 | 0.02 | 6.42 | True | 25 | 10 | 36 | 7 | 0.53 | 8.0 |
| GG5_leaving_M5_rep6 | CROSSED | False | False |  | 0.07 | 6.07 |  | 24 | 5 | 30 | 2 | 0.53 | 6.6 |
| GG5_leaving_M5_rep7 | CROSSED | True | False | 4.35 | 0.1 | 5.7 | True | 21 | 11 | 35 | 4 | 0.53 | 7.4 |
| GG5_leaving_M5_rep8 | CROSSED | True | False | 3.05 | 0.18 | 6.18 | True | 28 | 23 | 29 | 0 | 0.53 | 6.0 |
| GG5_leaving_M5_rep9 | CROSSED | False | False |  | 0.08 | 5.68 |  | 23 | 1 | 32 | 3 | 0.53 | 6.6 |
| GG5_leaving_M5_rep10 | CROSSED | True | False | 3.64 | 0.07 | 6.27 | True | 29 | 16 | 28 | 0 | 0.53 | 6.4 |
