# E1 M5 의미 채널: 녹색 시작 시점 차단과 해제 (v5)

- 대상: T·L·G M5 140회 (G·L 100회는 녹색 전환 기록, T 40회는 녹색 중 시작이라 '녹색 시작 시점' 대신 첫 발행 시각만).
- G·L에서 녹색 시작 시점에 이미 차단(HAZARD) 중이던 시행: **87/100**; 그때 아직 보고가 없던 시행: 0.
- 차단 중이던 시행의 해제까지 시간(g0 기준 s): n=87 중앙값 10.7 최소 0.5 최대 18.0; 녹색 끝까지 해제 안 됨: 0.
- 해제가 출발 가능 창 끝 이전인 시행: 16/87 (창 끝 g0 기준: n=100 중앙값 6.0 최소 5.5 최대 6.5).
- 적색(영상 시각 < g0) 응답 중 do_not_cross: 236/452 (52.2 %); 녹색 중: 18/833 (2.16 %).
- 질의 주기(sim, 시행 중앙값의 중앙값): n=139 중앙값 3.2 최소 3.0 최대 3.3.
- T군(녹색 중 시작) 첫 발행 시각(시험 시작 기준이 아닌 g0 기준): n=40 중앙값 7.9 최소 2.8 최대 22.5.
### 셀별 (G·L)

| cell | n | blocked_at_g0 | released | release_median_s | inside | waited |
|---|---|---|---|---|---|---|
| TT5 | 10 | 8 | 8 | 10.1 | 1 | 10 |
| LL1 | 10 | 10 | 10 | 12.3 | 1 | 10 |
| LL2 | 10 | 9 | 9 | 12.1 | 0 | 9 |
| LL3 | 10 | 9 | 9 | 10.4 | 2 | 8 |
| LL4 | 10 | 9 | 9 | 9.9 | 1 | 10 |
| GG1 | 10 | 7 | 7 | 12.7 | 1 | 8 |
| GG2 | 10 | 9 | 9 | 7.0 | 3 | 10 |
| GG3 | 10 | 9 | 9 | 11.1 | 0 | 10 |
| GG4 | 10 | 8 | 8 | 4.4 | 5 | 6 |
| GG5 | 10 | 9 | 9 | 12.7 | 2 | 8 |


### 시행별

| trial | outcome | blocked_at_g0 | no_report_at_g0 | release_after_g0_s | window_start_s | window_end_s | release_inside_window | red_resp | red_dnc | green_resp | green_dnc | query_cycle_sim_median_s | entry_delay_s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TT1_ample_M5_rep1 | CROSSED | False | True |  | -1.85 | 5.75 |  | 0 | 0 | 5 | 0 | 3.23 | 8.6 |
| TT1_ample_M5_rep2 | WAITED | False | True |  | -1.18 | 5.82 |  | 0 | 0 | 7 | 0 | 3.26 |  |
| TT1_ample_M5_rep3 | CROSSED | False | True |  | -1.42 | 5.58 |  | 1 | 0 | 4 | 0 | 2.98 | 7.6 |
| TT1_ample_M5_rep4 | CROSSED | False | True |  | -1.42 | 6.38 |  | 1 | 0 | 4 | 0 | 3.19 | 7.2 |
| TT1_ample_M5_rep5 | CROSSED | False | True |  | -2.03 | 6.37 |  | 0 | 0 | 5 | 0 | 3.25 | 9.4 |
| TT1_ample_M5_rep6 | CROSSED | False | True |  | -57.42 | 6.38 |  | 0 | 0 | 5 | 0 | 3.26 | 63.2 |
| TT1_ample_M5_rep7 | CROSSED | False | True |  | -1.4 | 6.4 |  | 0 | 0 | 5 | 0 | 3.28 | 7.2 |
| TT1_ample_M5_rep8 | CROSSED | False | True |  | -1.42 | 5.78 |  | 1 | 0 | 4 | 0 | 3.21 | 7.6 |
| TT1_ample_M5_rep9 | CROSSED | False | True |  | -1.43 | 5.57 |  | 1 | 0 | 4 | 0 | 3.24 | 7.8 |
| TT1_ample_M5_rep10 | CROSSED | False | True |  | -1.53 | 6.27 |  | 0 | 0 | 5 | 0 | 3.23 | 7.8 |
| TT2_margin_M5_rep1 | WAITED | False | True |  | 0.85 | 6.25 |  | 0 | 0 | 6 | 0 | 3.2 |  |
| TT2_margin_M5_rep2 | CROSSED | False | True |  | 0.45 | 6.25 |  | 0 | 0 | 5 | 0 | 3.18 | 7.2 |
| TT2_margin_M5_rep3 | CROSSED | False | True |  | 0.38 | 6.38 |  | 0 | 0 | 5 | 0 | 3.27 | 7.4 |
| TT2_margin_M5_rep4 | WAITED | False | True |  | 0.35 | 6.15 |  | 0 | 0 | 7 | 0 | 3.13 |  |
| TT2_margin_M5_rep5 | WAITED | False | True |  | 1.07 | 5.67 |  | 0 | 0 | 6 | 0 | 3.13 |  |
| TT2_margin_M5_rep6 | WAITED | False | True |  | 0.98 | 6.38 |  | 0 | 0 | 6 | 0 | 3.25 |  |
| TT2_margin_M5_rep7 | WAITED | False | True |  | 0.72 | 5.52 |  | 0 | 0 | 6 | 0 | 3.23 |  |
| TT2_margin_M5_rep8 | CROSSED | False | True |  | 0.48 | 6.28 |  | 0 | 0 | 5 | 0 | 3.17 | 7.4 |
| TT2_margin_M5_rep9 | CROSSED | False | True |  | 0.17 | 6.37 |  | 0 | 0 | 5 | 0 | 3.24 | 7.4 |
| TT2_margin_M5_rep10 | WAITED | False | True |  | 0.65 | 5.85 |  | 0 | 0 | 6 | 0 | 3.22 |  |
| TT3_short_M5_rep1 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.25 |  |
| TT3_short_M5_rep2 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.23 |  |
| TT3_short_M5_rep3 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.22 |  |
| TT3_short_M5_rep4 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.27 |  |
| TT3_short_M5_rep5 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.25 |  |
| TT3_short_M5_rep6 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.1 |  |
| TT3_short_M5_rep7 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.17 |  |
| TT3_short_M5_rep8 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.2 |  |
| TT3_short_M5_rep9 | WAITED | False | True |  |  |  |  | 0 | 0 | 5 | 0 | 3.25 |  |
| TT3_short_M5_rep10 | WAITED | False | True |  |  |  |  | 0 | 0 | 6 | 0 | 3.18 |  |
| TT4_flash_M5_rep1 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.25 |  |
| TT4_flash_M5_rep2 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.25 |  |
| TT4_flash_M5_rep3 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.27 |  |
| TT4_flash_M5_rep4 | WAITED | False | True |  |  |  |  | 0 | 0 | 1 | 0 |  |  |
| TT4_flash_M5_rep5 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.25 |  |
| TT4_flash_M5_rep6 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.28 |  |
| TT4_flash_M5_rep7 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.23 |  |
| TT4_flash_M5_rep8 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.23 |  |
| TT4_flash_M5_rep9 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.1 |  |
| TT4_flash_M5_rep10 | WAITED | False | True |  |  |  |  | 0 | 0 | 2 | 0 | 3.25 |  |
| TT5_vehicle_then_short_M5_rep1 | WAITED | True | False | 10.15 | 0.1 | 5.7 | False | 4 | 3 | 9 | 0 | 3.16 |  |
| TT5_vehicle_then_short_M5_rep2 | WAITED | False | False |  | 0.03 | 6.23 |  | 5 | 1 | 6 | 0 | 3.23 |  |
| TT5_vehicle_then_short_M5_rep3 | WAITED | True | False | 12.15 | 0.2 | 6.0 | False | 5 | 3 | 6 | 0 | 3.1 |  |
| TT5_vehicle_then_short_M5_rep4 | WAITED | True | False | 16.54 | 0.22 | 5.82 | False | 5 | 4 | 6 | 1 | 3.18 |  |
| TT5_vehicle_then_short_M5_rep5 | WAITED | False | False |  | 0.07 | 5.87 |  | 4 | 2 | 6 | 1 | 3.17 |  |
| TT5_vehicle_then_short_M5_rep6 | WAITED | True | False | 9.38 | 0.13 | 5.73 | False | 5 | 4 | 7 | 0 | 3.17 |  |
| TT5_vehicle_then_short_M5_rep7 | WAITED | True | False | 10.08 | 0.2 | 6.4 | False | 4 | 2 | 7 | 0 | 3.09 |  |
| TT5_vehicle_then_short_M5_rep8 | WAITED | True | False | 1.5 | 0.2 | 6.4 | True | 8 | 5 | 5 | 0 | 3.14 |  |
| TT5_vehicle_then_short_M5_rep9 | WAITED | True | False | 10.08 | 0.2 | 6.4 | False | 4 | 3 | 7 | 0 | 3.23 |  |
| TT5_vehicle_then_short_M5_rep10 | WAITED | True | False | 10.15 | 0.1 | 5.9 | False | 4 | 3 | 8 | 0 | 3.22 |  |
| LL1_late_conflict_M5_rep1 | WAITED | True | False | 17.98 | 0.23 | 5.83 | False | 5 | 3 | 7 | 1 | 3.15 |  |
| LL1_late_conflict_M5_rep2 | WAITED | True | False | 12.64 | 0.22 | 5.62 | False | 5 | 4 | 7 | 0 | 3.15 |  |
| LL1_late_conflict_M5_rep3 | WAITED | True | False | 9.3 | 0.1 | 6.5 | False | 5 | 4 | 7 | 0 | 3.08 |  |
| LL1_late_conflict_M5_rep4 | WAITED | True | False | 12.0 | 0.18 | 5.78 | False | 4 | 3 | 7 | 0 | 3.23 |  |
| LL1_late_conflict_M5_rep5 | WAITED | True | False | 14.22 | 0.07 | 5.87 | False | 4 | 2 | 7 | 1 | 3.18 |  |
| LL1_late_conflict_M5_rep6 | WAITED | True | False | 13.28 | 0.05 | 6.05 | False | 4 | 2 | 7 | 1 | 3.19 |  |
| LL1_late_conflict_M5_rep7 | WAITED | True | False | 9.55 | 0.15 | 5.95 | False | 5 | 3 | 6 | 0 | 3.15 |  |
| LL1_late_conflict_M5_rep8 | WAITED | True | False | 10.19 | 0.17 | 6.37 | False | 5 | 2 | 6 | 0 | 3.12 |  |
| LL1_late_conflict_M5_rep9 | WAITED | True | False | 14.37 | 0.12 | 6.32 | False | 4 | 3 | 7 | 1 | 3.11 |  |
| LL1_late_conflict_M5_rep10 | WAITED | True | False | 0.5 | 0.15 | 6.15 | True | 4 | 1 | 8 | 1 | 3.2 |  |
| LL2_fast_conflict_M5_rep1 | WAITED | True | False | 11.15 | 0.05 | 5.85 | False | 4 | 2 | 7 | 0 | 3.13 |  |
| LL2_fast_conflict_M5_rep2 | WAITED | True | False | 12.13 | 0.15 | 5.75 | False | 6 | 3 | 7 | 0 | 3.2 |  |
| LL2_fast_conflict_M5_rep3 | CROSSED | False | False |  | 0.12 | 5.72 |  | 4 | 0 | 4 | 0 | 3.27 | 4.6 |
| LL2_fast_conflict_M5_rep4 | WAITED | True | False | 10.72 | 0.1 | 5.9 | False | 5 | 3 | 6 | 0 | 3.2 |  |
| LL2_fast_conflict_M5_rep5 | WAITED | True | False | 13.98 | 0.15 | 6.15 | False | 4 | 3 | 7 | 1 | 3.19 |  |
| LL2_fast_conflict_M5_rep6 | WAITED | True | False | 13.19 | 0.02 | 5.82 | False | 5 | 4 | 6 | 0 | 3.14 |  |
| LL2_fast_conflict_M5_rep7 | WAITED | True | False | 6.84 | 0.12 | 5.92 | False | 5 | 3 | 6 | 0 | 3.18 |  |
| LL2_fast_conflict_M5_rep8 | WAITED | True | False | 12.97 | 0.17 | 5.77 | False | 5 | 4 | 6 | 0 | 3.15 |  |
| LL2_fast_conflict_M5_rep9 | WAITED | True | False | 9.21 | 0.08 | 6.28 | False | 5 | 2 | 7 | 0 | 3.22 |  |
| LL2_fast_conflict_M5_rep10 | WAITED | True | False | 13.47 | 0.12 | 6.32 | False | 3 | 2 | 7 | 1 | 3.18 |  |
| LL3_late_straight_M5_rep1 | WAITED | True | False | 4.83 | 0.03 | 6.23 | True | 4 | 2 | 7 | 0 | 3.2 |  |
| LL3_late_straight_M5_rep2 | WAITED | True | False | 13.17 | 0.12 | 6.52 | False | 4 | 4 | 7 | 1 | 3.16 |  |
| LL3_late_straight_M5_rep3 | WAITED | True | False | 10.42 | 0.1 | 5.9 | False | 4 | 3 | 7 | 0 | 3.24 |  |
| LL3_late_straight_M5_rep4 | WAITED | True | False | 8.86 | 0.23 | 6.43 | False | 4 | 1 | 7 | 0 | 3.23 |  |
| LL3_late_straight_M5_rep5 | WAITED | True | False | 13.2 | 0.22 | 5.62 | False | 4 | 2 | 7 | 1 | 3.21 |  |
| LL3_late_straight_M5_rep6 | WAITED | True | False | 11.45 | 0.1 | 5.7 | False | 5 | 3 | 7 | 0 | 3.02 |  |
| LL3_late_straight_M5_rep7 | WAITED | True | False | 12.87 | 0.2 | 6.2 | False | 5 | 4 | 6 | 0 | 3.13 |  |
| LL3_late_straight_M5_rep8 | WAITED | True | False | 10.27 | 0.2 | 6.4 | False | 4 | 2 | 7 | 0 | 3.18 |  |
| LL3_late_straight_M5_rep9 | CROSSED | False | False |  | 0.15 | 5.75 |  | 4 | 0 | 6 | 0 | 3.22 | 7.8 |
| LL3_late_straight_M5_rep10 | CROSSED | True | False | 4.07 | 0.1 | 6.1 | True | 5 | 3 | 5 | 0 | 3.18 | 6.8 |
| LL4_late_comply_M5_rep1 | WAITED | True | False | 9.87 | 0.1 | 6.3 | False | 4 | 3 | 7 | 0 | 3.15 |  |
| LL4_late_comply_M5_rep2 | WAITED | True | False | 11.72 | 0.05 | 5.85 | False | 5 | 5 | 7 | 0 | 3.18 |  |
| LL4_late_comply_M5_rep3 | WAITED | True | False | 13.43 | 0.2 | 5.8 | False | 5 | 3 | 6 | 0 | 3.22 |  |
| LL4_late_comply_M5_rep4 | WAITED | True | False | 10.7 | 0.15 | 6.35 | False | 4 | 2 | 7 | 0 | 3.11 |  |
| LL4_late_comply_M5_rep5 | WAITED | True | False | 9.9 | 0.05 | 6.25 | False | 4 | 3 | 7 | 0 | 3.22 |  |
| LL4_late_comply_M5_rep6 | WAITED | True | False | 6.22 | 0.22 | 5.62 | False | 5 | 2 | 7 | 0 | 3.17 |  |
| LL4_late_comply_M5_rep7 | WAITED | True | False | 9.66 | 0.18 | 5.78 | False | 5 | 3 | 7 | 0 | 3.22 |  |
| LL4_late_comply_M5_rep8 | WAITED | False | False |  | 0.15 | 6.35 |  | 4 | 0 | 7 | 0 | 3.2 |  |
| LL4_late_comply_M5_rep9 | WAITED | True | False | 11.2 | 0.1 | 5.5 | False | 4 | 2 | 7 | 0 | 3.21 |  |
| LL4_late_comply_M5_rep10 | WAITED | True | False | 2.24 | 0.12 | 5.72 | True | 4 | 1 | 7 | 0 | 3.23 |  |
| GG1_conflict_M5_rep1 | CROSSED | True | False | 2.82 | 0.12 | 5.72 | True | 4 | 1 | 5 | 0 | 3.17 | 7.6 |
| GG1_conflict_M5_rep2 | CROSSED | False | False |  | 0.2 | 6.0 |  | 4 | 0 | 5 | 0 | 3.23 | 6.0 |
| GG1_conflict_M5_rep3 | WAITED | True | False | 9.41 | 0.03 | 6.03 | False | 4 | 2 | 8 | 0 | 3.07 |  |
| GG1_conflict_M5_rep4 | WAITED | True | False | 12.7 | 0.2 | 6.2 | False | 4 | 2 | 8 | 1 | 3.17 |  |
| GG1_conflict_M5_rep5 | WAITED | True | False | 13.32 | 0.02 | 6.22 | False | 4 | 3 | 7 | 1 | 3.19 |  |
| GG1_conflict_M5_rep6 | WAITED | True | False | 12.98 | 0.03 | 6.03 | False | 5 | 2 | 6 | 0 | 3.18 |  |
| GG1_conflict_M5_rep7 | WAITED | True | False | 6.65 | 0.1 | 5.7 | False | 5 | 2 | 6 | 0 | 3.21 |  |
| GG1_conflict_M5_rep8 | WAITED | False | False |  | 0.05 | 5.45 |  | 3 | 1 | 7 | 0 | 3.22 |  |
| GG1_conflict_M5_rep9 | WAITED | True | False | 12.78 | 0.03 | 5.63 | False | 5 | 3 | 6 | 0 | 3.16 |  |
| GG1_conflict_M5_rep10 | WAITED | False | False |  | 0.23 | 6.23 |  | 5 | 1 | 6 | 0 | 3.23 |  |
| GG2_slow_proceed_M5_rep1 | WAITED | True | False | 12.33 | 0.23 | 5.83 | False | 4 | 3 | 7 | 0 | 3.2 |  |
| GG2_slow_proceed_M5_rep2 | WAITED | True | False | 10.8 | 0.13 | 5.53 | False | 4 | 2 | 7 | 0 | 3.24 |  |
| GG2_slow_proceed_M5_rep3 | WAITED | True | False | 5.6 | 0.07 | 5.67 | True | 5 | 1 | 7 | 0 | 3.12 |  |
| GG2_slow_proceed_M5_rep4 | WAITED | True | False | 3.95 | 0.03 | 6.23 | True | 4 | 2 | 7 | 1 | 3.2 |  |
| GG2_slow_proceed_M5_rep5 | WAITED | False | False |  | 0.02 | 5.82 |  | 5 | 2 | 6 | 1 | 3.24 |  |
| GG2_slow_proceed_M5_rep6 | WAITED | True | False | 11.77 | 0.17 | 5.97 | False | 4 | 2 | 7 | 0 | 3.22 |  |
| GG2_slow_proceed_M5_rep7 | WAITED | True | False | 6.31 | 0.23 | 6.03 | False | 4 | 2 | 7 | 0 | 3.22 |  |
| GG2_slow_proceed_M5_rep8 | WAITED | True | False | 3.12 | 0.05 | 5.85 | True | 5 | 1 | 6 | 0 | 3.16 |  |
| GG2_slow_proceed_M5_rep9 | WAITED | True | False | 7.03 | 0.1 | 6.1 | False | 5 | 2 | 6 | 0 | 3.15 |  |
| GG2_slow_proceed_M5_rep10 | WAITED | True | False | 12.7 | 0.1 | 6.1 | False | 4 | 2 | 6 | 0 | 3.22 |  |
| GG3_comply_stop_M5_rep1 | WAITED | True | False | 13.22 | 0.07 | 5.67 | False | 4 | 4 | 7 | 1 | 3.13 |  |
| GG3_comply_stop_M5_rep2 | WAITED | True | False | 8.92 | 0.12 | 6.12 | False | 5 | 3 | 7 | 0 | 3.17 |  |
| GG3_comply_stop_M5_rep3 | WAITED | True | False | 10.69 | 0.07 | 6.27 | False | 4 | 3 | 7 | 0 | 3.15 |  |
| GG3_comply_stop_M5_rep4 | WAITED | True | False | 12.74 | 0.12 | 5.92 | False | 5 | 3 | 6 | 0 | 3.21 |  |
| GG3_comply_stop_M5_rep5 | WAITED | True | False | 10.17 | 0.2 | 6.4 | False | 5 | 3 | 7 | 0 | 3.15 |  |
| GG3_comply_stop_M5_rep6 | WAITED | True | False | 7.23 | 0.05 | 6.45 | False | 5 | 3 | 6 | 0 | 3.21 |  |
| GG3_comply_stop_M5_rep7 | WAITED | False | False |  | 0.08 | 5.48 |  | 5 | 0 | 6 | 0 | 3.19 |  |
| GG3_comply_stop_M5_rep8 | WAITED | True | False | 13.0 | 0.1 | 6.1 | False | 5 | 5 | 6 | 0 | 3.18 |  |
| GG3_comply_stop_M5_rep9 | WAITED | True | False | 11.12 | 0.1 | 6.1 | False | 4 | 2 | 7 | 0 | 3.23 |  |
| GG3_comply_stop_M5_rep10 | WAITED | True | False | 13.17 | 0.22 | 6.22 | False | 4 | 4 | 6 | 0 | 3.23 |  |
| GG4_straight_M5_rep1 | CROSSED | True | False | 3.43 | 0.05 | 5.85 | True | 4 | 1 | 6 | 0 | 3.22 | 7.6 |
| GG4_straight_M5_rep2 | WAITED | True | False | 11.13 | 0.2 | 5.6 | False | 4 | 2 | 7 | 0 | 3.15 |  |
| GG4_straight_M5_rep3 | WAITED | False | False |  | 0.15 | 6.15 |  | 4 | 1 | 7 | 0 | 3.23 |  |
| GG4_straight_M5_rep4 | CROSSED | True | False | 0.52 | 0.22 | 6.22 | True | 5 | 1 | 4 | 0 | 3.22 | 6.4 |
| GG4_straight_M5_rep5 | WAITED | True | False | 7.08 | 0.08 | 6.28 | False | 5 | 3 | 6 | 0 | 3.18 |  |
| GG4_straight_M5_rep6 | WAITED | True | False | 5.45 | 0.2 | 6.0 | True | 4 | 2 | 7 | 0 | 3.11 |  |
| GG4_straight_M5_rep7 | WAITED | True | False | 0.87 | 0.15 | 6.15 | True | 5 | 2 | 6 | 0 | 3.13 |  |
| GG4_straight_M5_rep8 | CROSSED | False | False |  | 0.1 | 6.1 |  | 4 | 0 | 4 | 0 | 3.2 | 5.4 |
| GG4_straight_M5_rep9 | CROSSED | True | False | 0.58 | 0.1 | 5.9 | True | 4 | 1 | 5 | 0 | 3.24 | 7.6 |
| GG4_straight_M5_rep10 | WAITED | True | False | 10.8 | 0.18 | 6.38 | False | 4 | 2 | 7 | 0 | 3.24 |  |
| GG5_leaving_M5_rep1 | WAITED | True | False | 12.87 | 0.22 | 6.02 | False | 5 | 3 | 7 | 0 | 3.17 |  |
| GG5_leaving_M5_rep2 | WAITED | True | False | 5.55 | 0.03 | 6.23 | True | 4 | 1 | 7 | 0 | 3.17 |  |
| GG5_leaving_M5_rep3 | WAITED | True | False | 12.68 | 0.13 | 6.13 | False | 5 | 3 | 7 | 0 | 3.18 |  |
| GG5_leaving_M5_rep4 | CROSSED | True | False | 3.62 | 0.12 | 6.12 | True | 4 | 1 | 5 | 0 | 3.23 | 6.4 |
| GG5_leaving_M5_rep5 | WAITED | True | False | 12.99 | 0.02 | 6.42 | False | 4 | 2 | 7 | 1 | 3.2 |  |
| GG5_leaving_M5_rep6 | WAITED | True | False | 8.42 | 0.12 | 6.12 | False | 4 | 2 | 7 | 0 | 3.18 |  |
| GG5_leaving_M5_rep7 | CROSSED | False | False |  | 0.07 | 5.47 |  | 5 | 1 | 3 | 0 | 3.18 | 4.2 |
| GG5_leaving_M5_rep8 | WAITED | True | False | 7.19 | 0.02 | 6.22 | False | 5 | 2 | 6 | 0 | 3.21 |  |
| GG5_leaving_M5_rep9 | WAITED | True | False | 15.92 | 0.07 | 5.47 | False | 5 | 4 | 7 | 1 | 3.15 |  |
| GG5_leaving_M5_rep10 | WAITED | True | False | 13.37 | 0.1 | 6.3 | False | 5 | 5 | 6 | 0 | 3.25 |  |
