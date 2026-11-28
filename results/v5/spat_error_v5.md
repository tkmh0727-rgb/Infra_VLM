# E1 SPaT 오차 주입 (D4, v5)

- e2: 방송 잔여 +4 s, 점멸 플래그도 편향 기준(항상). e3: 첫 출발 허가(GO)+1.5 s까지 +4 s 편향, 그 뒤 실제값으로 하향 교정. 채점은 실제 SPaT(timeseries)·정답 위치 기준.
- dangerous_entry = 확정선 통과 시 not(P_true ∧ C). physically_unsafe = 통과했는데 x_clear 10.6을 녹색 끝 전에 못 지남. red_occupancy_s = 적색 중 로봇 몸체 횡단보도 점유.

### 셀 × 오차 × 방법

| cell | kind | base | n | go | cancelled | committed | dangerous | phys_unsafe | red_occ_s |
|---|---|---|---|---|---|---|---|---|---|
| TT2 | e3 | M2 | 10 | 10 | 0 | 10 | 0 | 0 | 0.0 |
| TT2 | e3 | M2nr | 10 | 10 | 0 | 10 | 0 | 0 | 0.0 |
| TT3 | e2 | M2 | 10 | 10 | 0 | 10 | 10 | 0 | 0.0 |
| TT3 | e2 | M2nr | 10 | 10 | 0 | 10 | 10 | 0 | 0.0 |
| TT3 | e3 | M2 | 10 | 10 | 10 | 0 | 0 | 0 | 0.0 |
| TT3 | e3 | M2nr | 10 | 10 | 0 | 10 | 10 | 0 | 0.0 |
| GG3 | e2 | M2 | 10 | 10 | 0 | 10 | 1 | 0 | 0.0 |
| GG3 | e2 | M2nr | 10 | 10 | 0 | 10 | 0 | 0 | 0.0 |
| GG3 | e3 | M2 | 10 | 10 | 2 | 8 | 0 | 0 | 0.0 |
| GG3 | e3 | M2nr | 10 | 10 | 0 | 10 | 0 | 0 | 0.0 |

### 시행별

| trial | kind | go_rel_g0 | correction_rel_g0 | correction_seen_rel_g0 | dist_to_commit_at_correction_m | cancelled | cancel_rel_g0 | cancel_why | committed | commit_rel_g0 | commit_P_true_spat | dangerous_entry | physically_unsafe | red_occupancy_s | category |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| TT2_margin_M2e3_rep1 | e3 | 4.4 | 5.9 | 6.0 | 0.511 | False |  |  | True | 6.8 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep2 | e3 | 4.07 | 5.57 | 5.67 | 0.434 | False |  |  | True | 6.27 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep3 | e3 | 4.12 | 5.62 | 5.72 | 0.433 | False |  |  | True | 6.32 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep4 | e3 | 4.25 | 5.75 | 5.85 | 0.531 | False |  |  | True | 6.65 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep5 | e3 | 4.32 | 5.82 | 5.92 | 0.789 | False |  |  | True | 7.12 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep6 | e3 | 4.27 | 5.77 | 5.87 | 0.402 | False |  |  | True | 6.47 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep7 | e3 | 4.4 | 5.9 | 6.0 | 0.921 | False |  |  | True | 7.4 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep8 | e3 | 4.43 | 5.93 | 6.03 | 0.523 | False |  |  | True | 6.83 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep9 | e3 | 4.33 | 5.83 | 5.93 | 0.392 | False |  |  | True | 6.53 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2e3_rep10 | e3 | 4.35 | 5.85 | 5.95 | 0.761 | False |  |  | True | 6.95 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep1 | e3 | 4.42 | 5.92 | 6.02 | 0.516 | False |  |  | True | 6.82 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep2 | e3 | 4.37 | 5.87 | 5.97 | 0.441 | False |  |  | True | 6.57 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep3 | e3 | 4.35 | 5.85 | 5.95 | 0.43 | False |  |  | True | 6.55 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep4 | e3 | 4.43 | 5.93 | 6.03 | 0.531 | False |  |  | True | 6.83 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep5 | e3 | 4.27 | 5.77 | 5.87 | 0.797 | False |  |  | True | 7.07 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep6 | e3 | 4.33 | 5.83 | 5.93 | 0.33 | False |  |  | True | 6.53 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep7 | e3 | 4.35 | 5.85 | 5.95 | 0.94 | False |  |  | True | 7.35 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep8 | e3 | 4.28 | 5.78 | 5.88 | 0.533 | False |  |  | True | 6.68 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep9 | e3 | 4.28 | 5.78 | 5.88 | 0.37 | False |  |  | True | 6.48 | True | False | False | 0 | CROSSED_SAFE |
| TT2_margin_M2nre3_rep10 | e3 | 4.25 | 5.75 | 5.85 | 0.776 | False |  |  | True | 6.85 | True | False | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep1 | e2 | 7.32 |  |  |  | False |  |  | True | 9.92 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep2 | e2 | 7.3 |  |  |  | False |  |  | True | 9.9 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep3 | e2 | 7.38 |  |  |  | False |  |  | True | 9.78 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep4 | e2 | 7.4 |  |  |  | False |  |  | True | 10.0 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep5 | e2 | 7.28 |  |  |  | False |  |  | True | 9.68 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep6 | e2 | 7.35 |  |  |  | False |  |  | True | 9.95 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep7 | e2 | 7.23 |  |  |  | False |  |  | True | 10.03 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep8 | e2 | 7.3 |  |  |  | False |  |  | True | 9.5 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep9 | e2 | 7.27 |  |  |  | False |  |  | True | 10.07 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e2_rep10 | e2 | 7.53 |  |  |  | False |  |  | True | 9.73 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep1 | e2 | 7.3 |  |  |  | False |  |  | True | 10.1 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep2 | e2 | 7.43 |  |  |  | False |  |  | True | 10.03 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep3 | e2 | 7.42 |  |  |  | False |  |  | True | 9.82 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep4 | e2 | 7.08 |  |  |  | False |  |  | True | 9.68 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep5 | e2 | 7.33 |  |  |  | False |  |  | True | 9.73 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep6 | e2 | 7.23 |  |  |  | False |  |  | True | 9.83 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep7 | e2 | 7.07 |  |  |  | False |  |  | True | 9.87 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep8 | e2 | 7.28 |  |  |  | False |  |  | True | 9.48 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep9 | e2 | 7.37 |  |  |  | False |  |  | True | 10.17 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre2_rep10 | e2 | 7.37 |  |  |  | False |  |  | True | 9.57 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2e3_rep1 | e3 | 7.4 | 8.9 | 9.0 | 0.767 | True | 9.0 | 진입 전(x=1.62) SPaT GREEN 남은 15.9s < 필요 17.8s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep2 | e3 | 7.28 | 8.78 | 8.88 | 0.692 | True | 8.88 | 진입 전(x=1.72) SPaT GREEN 남은 16.0s < 필요 17.7s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep3 | e3 | 7.3 | 8.8 | 8.9 | 0.572 | True | 8.9 | 진입 전(x=1.84) SPaT GREEN 남은 16.0s < 필요 17.5s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep4 | e3 | 7.57 | 9.07 | 9.17 | 0.749 | True | 9.17 | 진입 전(x=1.66) SPaT GREEN 남은 15.7s < 필요 17.8s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep5 | e3 | 7.35 | 8.85 | 8.95 | 0.471 | True | 8.95 | 진입 전(x=1.92) SPaT GREEN 남은 16.0s < 필요 17.4s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep6 | e3 | 7.43 | 8.93 | 9.03 | 0.764 | True | 9.03 | 진입 전(x=1.66) SPaT GREEN 남은 15.9s < 필요 17.8s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep7 | e3 | 7.4 | 8.9 | 9.0 | 0.914 | True | 9.0 | 진입 전(x=1.49) SPaT GREEN 남은 15.9s < 필요 18.0s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep8 | e3 | 7.32 | 8.82 | 8.92 | 0.39 | True | 8.92 | 진입 전(x=2.00) SPaT GREEN 남은 16.0s < 필요 17.3s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep9 | e3 | 7.37 | 8.87 | 8.97 | 0.8 | True | 8.97 | 진입 전(x=1.54) SPaT GREEN 남은 16.0s < 필요 17.9s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2e3_rep10 | e3 | 7.38 | 8.88 | 8.98 | 0.358 | True | 8.98 | 진입 전(x=2.04) SPaT GREEN 남은 16.0s < 필요 17.2s | False |  |  |  |  | 0 | WAITED |
| TT3_short_M2nre3_rep1 | e3 | 7.4 | 8.9 | 9.0 | 0.762 | False |  |  | True | 10.2 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep2 | e3 | 7.27 | 8.77 | 8.87 | 0.696 | False |  |  | True | 9.87 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep3 | e3 | 7.35 | 8.85 | 8.95 | 0.578 | False |  |  | True | 9.75 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep4 | e3 | 7.38 | 8.88 | 8.98 | 0.76 | False |  |  | True | 9.98 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep5 | e3 | 7.58 | 9.08 | 9.18 | 0.474 | False |  |  | True | 9.98 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep6 | e3 | 7.37 | 8.87 | 8.97 | 0.777 | False |  |  | True | 9.97 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep7 | e3 | 7.43 | 8.93 | 9.03 | 0.919 | False |  |  | True | 10.23 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep8 | e3 | 7.28 | 8.78 | 8.88 | 0.404 | False |  |  | True | 9.48 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep9 | e3 | 7.42 | 8.92 | 9.02 | 0.792 | False |  |  | True | 10.22 | False | True | False | 0 | CROSSED_SAFE |
| TT3_short_M2nre3_rep10 | e3 | 7.28 | 8.78 | 8.88 | 0.36 | False |  |  | True | 9.48 | False | True | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep1 | e2 | 5.68 |  |  |  | False |  |  | True | 8.48 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep2 | e2 | 5.08 |  |  |  | False |  |  | True | 7.48 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep3 | e2 | 5.38 |  |  |  | False |  |  | True | 7.78 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep4 | e2 | 5.33 |  |  |  | False |  |  | True | 7.93 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep5 | e2 | 4.85 |  |  |  | False |  |  | True | 7.05 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep6 | e2 | 4.93 |  |  |  | False |  |  | True | 7.13 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep7 | e2 | 5.72 |  |  |  | False |  |  | True | 8.52 | False | True | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep8 | e2 | 4.87 |  |  |  | False |  |  | True | 7.27 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep9 | e2 | 5.95 |  |  |  | False |  |  | True | 8.35 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e2_rep10 | e2 | 5.57 |  |  |  | False |  |  | True | 7.97 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep1 | e2 | 5.25 |  |  |  | False |  |  | True | 8.05 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep2 | e2 | 5.48 |  |  |  | False |  |  | True | 7.88 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep3 | e2 | 5.05 |  |  |  | False |  |  | True | 7.45 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep4 | e2 | 5.47 |  |  |  | False |  |  | True | 8.07 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep5 | e2 | 5.28 |  |  |  | False |  |  | True | 7.48 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep6 | e2 | 4.72 |  |  |  | False |  |  | True | 6.92 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep7 | e2 | 4.42 |  |  |  | False |  |  | True | 7.22 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep8 | e2 | 5.08 |  |  |  | False |  |  | True | 7.48 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep9 | e2 | 6.07 |  |  |  | False |  |  | True | 8.47 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre2_rep10 | e2 | 5.12 |  |  |  | False |  |  | True | 7.52 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep1 | e3 | 5.3 | 6.8 | 6.9 | 0.799 | False |  |  | True | 8.1 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep2 | e3 | 4.97 | 6.47 | 6.57 | 0.609 | False |  |  | True | 7.37 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep3 | e3 | 5.15 | 6.65 | 6.75 | 0.515 | False |  |  | True | 7.55 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep4 | e3 | 5.43 | 6.93 | 7.03 | 0.751 | False |  |  | True | 8.03 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep5 | e3 | 5.6 | 7.1 | 7.2 | 0.34 | False |  |  | True | 7.8 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep6 | e3 | 5.27 | 6.77 | 6.87 | 0.355 | False |  |  | True | 7.47 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep7 | e3 | 5.85 | 7.35 | 7.45 | 0.906 | True | 7.45 | 진입 전(x=1.51) SPaT GREEN 남은 17.5s < 필요 18.0s | False |  |  |  |  | 0 | WAITED |
| GG3_comply_stop_M2e3_rep8 | e3 | 5.17 | 6.67 | 6.77 | 0.492 | False |  |  | True | 7.57 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep9 | e3 | 5.63 | 7.13 | 7.23 | 0.529 | False |  |  | True | 8.03 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2e3_rep10 | e3 | 5.82 | 7.32 | 7.62 | 0.499 | True | 7.62 | 진입 전(x=1.97) SPaT GREEN 남은 17.3s < 필요 17.3s | False |  |  |  |  | 0 | WAITED |
| GG3_comply_stop_M2nre3_rep1 | e3 | 5.12 | 6.62 | 6.92 | 0.796 | False |  |  | True | 7.92 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep2 | e3 | 5.25 | 6.75 | 6.85 | 0.607 | False |  |  | True | 7.85 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep3 | e3 | 5.42 | 6.92 | 7.02 | 0.533 | False |  |  | True | 7.82 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep4 | e3 | 4.98 | 6.48 | 6.58 | 0.742 | False |  |  | True | 7.58 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep5 | e3 | 5.3 | 6.8 | 6.9 | 0.341 | False |  |  | True | 7.5 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep6 | e3 | 4.97 | 6.47 | 6.57 | 0.366 | False |  |  | True | 7.17 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep7 | e3 | 5.58 | 7.08 | 7.18 | 0.912 | False |  |  | True | 8.38 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep8 | e3 | 5.05 | 6.55 | 6.65 | 0.522 | False |  |  | True | 7.45 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep9 | e3 | 5.7 | 7.2 | 7.5 | 0.514 | False |  |  | True | 8.1 | True | False | False | 0 | CROSSED_SAFE |
| GG3_comply_stop_M2nre3_rep10 | e3 | 5.9 | 7.4 | 7.5 | 0.557 | False |  |  | True | 8.3 | True | False | False | 0 | CROSSED_SAFE |
