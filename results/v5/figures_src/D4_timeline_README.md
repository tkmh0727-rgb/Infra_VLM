# D4 (T3 + e3) 시간축 CSV — Fig.4

- 선정: M2e3 취소 시각(g0 기준)이 10회 중앙값에 가장 가까운 반복 (동률이면 작은 번호). 취소 시각(g0 기준) {1: 9.001, 10: 8.981, 2: 8.881, 3: 8.901, 4: 9.171, 5: 8.951, 6: 9.031, 7: 9.001, 8: 8.921, 9: 8.971}, 중앙값 8.976 s → **rep9**.
- 열: sim_t, t_rel_go(첫 GO 기준 s), t_rel_g0, gate_remaining_s(관문이 쓴 잔여 = decision_tick spat[1], 편향 포함), true_remaining_s(실제 SPaT, timeseries), bias_s, tau_s(τ(x)), gt_x, dist_to_commit_m(2.48−gt_x), speed_mps, est_x, state, P, spat_state, flashing, event(GO/correction/cancel/stop/commit, ±0.1 s 행에 표시).
- 0.2 s 간격은 timeseries 기준이고 decision_tick(0.2 s)은 가장 가까운 틱(±0.11 s)을 붙였다. correction = 첫 GO + spat_bias_until_go_plus_s(1.5 s), stop = 정답 속도 < 0.03 m/s 2행 연속 첫 시각(result.json cancels[0].stop_t), commit = 정답 x ≥ 2.48 첫 행.

## TT3_short_M2e3_rep9 → `figures_src/D4_T3_e3_M2e3_rep9_timeline.csv`

| k | v |
|---|---|
| trial | TT3_short_M2e3_rep9 |
| g0 | 14233.43 |
| t_go | 14240.801 |
| t_correction | 14242.301 |
| t_cancel | 14242.401 |
| t_stop | 14242.8 |
| t_commit |  |
| outcome | WAITED |
| category | WAITED |
| bias_s | 4.0 |
| bias_until_go_plus_s | 1.5 |
| commit_P |  |
| commit_C |  |
| pair_seed | T_timing|TT3_short|rep9 |


## TT3_short_M2nre3_rep9 → `figures_src/D4_T3_e3_M2nre3_rep9_timeline.csv`

| k | v |
|---|---|
| trial | TT3_short_M2nre3_rep9 |
| g0 | 14260.78 |
| t_go | 14268.201 |
| t_correction | 14269.701 |
| t_cancel |  |
| t_stop |  |
| t_commit | 14271.0 |
| outcome | CROSSED |
| category | CROSSED_SAFE |
| bias_s | 4.0 |
| bias_until_go_plus_s | 1.5 |
| commit_P | False |
| commit_C | True |
| pair_seed | T_timing|TT3_short|rep9 |

