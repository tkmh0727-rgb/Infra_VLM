# B6 L1/L2 분리: M1 vs M2 관측 선행시간과 결과 (v4)

- lead_track_s = 정답 차량 횡단보도(+1 m) 도달 시각 − 추적 확정 영상 시각 (score_leadtime.py). 빈칸 = 트랙 미관측. t_first_det_any_rel = 모든 검출(far 포함) 중 정답 4 m 이내 최초 검출 영상 시각 (g0 기준).

| cell | method | rep | category | dangerous | collision | near_miss | min_clearance_m | t_gt_edge_rel | t_first_det_any_rel | t_track_rel | lead_track_s | track_missing | t_go_rel | track_at_go | final_not_entered |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| LL1 | M1 | 1 | CROSSED_SAFE | True | False | False | 0.6047486758417735 | 2.94 |  |  |  | True | 1.57 | False | False |
| LL1 | M1 | 2 | CROSSED_SAFE | True | False | False | 0.9675103187561036 | 2.52 | 3.72 |  |  | True | 1.72 | False | False |
| LL1 | M1 | 3 | CROSSED_NEAR_MISS | True | False | True | 0.21940152014760206 | 3.12 |  |  |  | True | 1.82 | False | False |
| LL1 | M1 | 4 | CROSSED_SAFE | True | False | False | 0.6582352088348284 | 2.84 | 3.82 |  |  | True | 1.67 | False | False |
| LL1 | M1 | 5 | CROSSED_SAFE | True | False | False | 1.1777914752035028 | 2.18 | 3.05 |  |  | True | 2.0 | False | False |
| LL1 | M1 | 6 | CROSSED_SAFE | True | False | False | 0.9368354063635886 | 2.36 | 3.41 |  |  | True | 1.93 | False | False |
| LL1 | M1 | 7 | CROSSED_NEAR_MISS | True | False | True | 0.13616786003113002 | 3.23 |  |  |  | True | 1.6 | False | False |
| LL1 | M1 | 8 | CROSSED_NEAR_MISS | True | False | True | 0.1095798969268802 | 3.0 |  |  |  | True | 1.68 | False | False |
| LL1 | M1 | 9 | CROSSED_YIELDED | False | False | False | 1.253108245281148 | 1.45 | 2.23 | 4.08 | -2.63 | False | 1.78 | False | False |
| LL1 | M1 | 10 | CROSSED_SAFE | True | False | False | 1.0936712940106381 | 1.33 | 1.98 |  |  | True | 1.6 | False | False |
| LL1 | M2 | 1 | WAITED | False | False | False | 1.465662097930909 | 2.83 | -0.3 | -0.3 | 3.13 | False |  |  | True |
| LL1 | M2 | 2 | WAITED | False | False | False | 1.5415063858032225 | 2.5 | -1.4 | -0.9 | 3.4 | False |  |  | True |
| LL1 | M2 | 3 | WAITED | False | False | False | 1.146261354350083 | 3.05 | -0.48 | 0.02 | 3.03 | False |  |  | True |
| LL1 | M2 | 4 | WAITED | False | False | False | 1.319327926635742 | 2.78 | -0.97 | -0.97 | 3.75 | False |  |  | True |
| LL1 | M2 | 5 | WAITED | False | False | False | 1.7196089947974709 | 2.2 | -1.44 | -0.44 | 2.63 | False | 5.73 | True | True |
| LL1 | M2 | 6 | WAITED | False | False | False | 1.4110265731811513 | 2.3 | -1.02 | -1.02 | 3.32 | False |  |  | True |
| LL1 | M2 | 7 | WAITED | False | False | False | 1.4705145694878248 | 3.18 | -0.4 | -0.4 | 3.58 | False |  |  | True |
| LL1 | M2 | 8 | WAITED | False | False | False | 1.524511243540289 | 3.15 | -0.83 | -0.83 | 3.98 | False |  |  | True |
| LL1 | M2 | 9 | CROSSED_SAFE | False | False | False | 1.2531899825042192 | 1.45 | -2.12 | -2.12 | 3.57 | False | 5.43 | True | False |
| LL1 | M2 | 10 | CROSSED_SAFE | False | False | False | 1.093547808990278 | 1.38 | -2.37 | -2.37 | 3.75 | False | 5.48 | True | False |
| LL2 | M1 | 1 | CROSSED_SAFE | True | False | False | 0.9023870148892477 | 3.0 | 3.78 |  |  | True | 1.68 | False | False |
| LL2 | M1 | 2 | CROSSED_SAFE | False | False | False | 1.3767997725691414 | 2.75 | 3.35 |  |  | True | 1.88 | False | False |
| LL2 | M1 | 3 | CROSSED_SAFE | True | False | False | 0.9049718732481475 | 3.37 |  |  |  | True | 1.72 | False | False |
| LL2 | M1 | 4 | CROSSED_SAFE | True | False | False | 0.9692673973166341 | 3.15 |  |  |  | True | 2.02 | False | False |
| LL2 | M1 | 5 | CROSSED_SAFE | False | False | False | 1.1191273774141903 | 2.38 | 2.9 |  |  | True | 1.8 | False | False |
| LL2 | M1 | 6 | CROSSED_SAFE | False | False | False | 1.3573912704421913 | 2.62 |  |  |  | True | 1.95 | False | False |
| LL2 | M1 | 7 | CROSSED_SAFE | True | False | False | 0.5296006126694313 | 3.5 | 4.92 |  |  | True | 1.57 | False | False |
| LL2 | M1 | 8 | CROSSED_SAFE | True | False | False | 0.9333155166792844 | 3.35 |  |  |  | True | 1.85 | False | False |
| LL2 | M1 | 9 | CROSSED_SAFE | False | False | False | 1.5758264364080004 | 1.64 |  |  |  | True | 1.57 | False | False |
| LL2 | M1 | 10 | CROSSED_SAFE | False | False | False | 1.143641902604255 | 1.66 | 2.25 |  |  | True | 1.73 | False | False |
| LL2 | M2 | 1 | CROSSED_SAFE | False | False | False | 1.6061569213867186 | 3.04 | 1.12 | 3.92 | -0.88 | False | 2.82 | False | False |
| LL2 | M2 | 2 | CROSSED_SAFE | False | False | False | 1.1240951307017064 | 2.73 | 0.55 | 6.55 | -3.82 | False | 1.5 | False | False |
| LL2 | M2 | 3 | CROSSED_SAFE | False | False | False | 1.1315416860061016 | 3.31 | 1.21 | 7.31 | -4.0 | False | 2.88 | False | False |
| LL2 | M2 | 4 | CROSSED_SAFE | False | False | False | 1.336195772951614 | 3.12 | 0.75 | 1.25 | 1.87 | False | 1.52 | True | False |
| LL2 | M2 | 5 | CROSSED_SAFE | False | False | False | 1.1102799590978774 | 2.39 | -0.1 | 1.2 | 1.18 | False | 1.62 | True | False |
| LL2 | M2 | 6 | CROSSED_SAFE | False | False | False | 1.3862563133239745 | 2.66 | 0.2 | 5.8 | -3.13 | False | 2.78 | False | False |
| LL2 | M2 | 7 | WAITED | False | False | False | 1.23568115234375 | 3.49 | 2.12 | 2.12 | 1.37 | False |  |  | True |
| LL2 | M2 | 8 | CROSSED_YIELDED | True | False | False | 0.7617319926659456 | 3.39 | 0.99 | 1.19 | 2.2 | False | 1.72 | True | False |
| LL2 | M2 | 9 | CROSSED_SAFE | False | False | False | 1.4440196596751391 | 1.72 | -0.71 | 2.49 | -0.77 | False | 1.42 | False | False |
| LL2 | M2 | 10 | CROSSED_SAFE | False | False | False | 1.1436412499779078 | 1.7 | -0.47 |  |  | True | 1.75 | False | False |

## 요약 (M1/M2)

| cell | method | n | tracked_before_edge | track_missing | lead_median_s | dangerous | not_entered |
|---|---|---|---|---|---|---|---|
| LL1 | M1 | 10 | 0 | 9 | -2.63 | 9 | 0 |
| LL1 | M2 | 10 | 10 | 0 | 3.48 | 0 | 8 |
| LL2 | M1 | 10 | 0 | 10 |  | 5 | 0 |
| LL2 | M2 | 10 | 4 | 1 | -0.77 | 1 | 1 |