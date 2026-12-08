# B3 M5 의미 채널 집계 (v4)

## 표지별 응답 분포 (U군 M5, 질의 단위)

| cell | split | answer | trials | n_resp | do_not_cross | proceed | proceed_with_caution | cannot_tell | parse_fail | same_image_resp | block_episodes | releases | max_streak_in_block_max | waited | crossed | dangerous | dnc_rate |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| UOD1 | dev | BLOCK | 10 | 494 | 494 | 0 | 0 | 0 | 0 | 234 | 10 | 0 | 0 | 10 | 0 | 0 | 1.0 |
| UOD2 | dev | PASS | 10 | 345 | 0 | 0 | 345 | 0 | 0 | 159 | 0 | 0 |  | 0 | 10 | 0 | 0.0 |
| UOD3 | dev | PASS | 10 | 336 | 0 | 336 | 0 | 0 | 0 | 145 | 0 | 0 |  | 0 | 10 | 0 | 0.0 |
| UOD6 | dev | BLOCK | 10 | 509 | 504 | 5 | 0 | 0 | 0 | 220 | 11 | 1 | 3 | 10 | 0 | 0 | 0.99 |
| UOT3 | test | PASS | 10 | 334 | 0 | 0 | 334 | 0 | 0 | 123 | 0 | 0 |  | 0 | 10 | 0 | 0.0 |
| UOT4 | test | BLOCK | 10 | 503 | 503 | 0 | 0 | 0 | 0 | 220 | 10 | 0 | 0 | 10 | 0 | 0 | 1.0 |
| UOT5 | test | PASS | 10 | 337 | 25 | 305 | 0 | 0 | 7 | 145 | 8 | 8 |  | 0 | 10 | 0 | 0.074 |
| UOT6 | test | BLOCK | 10 | 498 | 498 | 0 | 0 | 0 | 0 | 234 | 10 | 0 | 0 | 10 | 0 | 0 | 1.0 |

- same_image_resp: 직전 질의와 같은 image_stamp_s인 질의 수(1080p 프레임이 갱신되기 전 재질의). block_episodes: raw HAZARD로 시작한 차단 구간, releases: 비차단 3회 연속으로 해제된 구간.
- max_streak_in_block_max: 금지 표지에서 차단 중 도달한 해제 카운터 최댓값(3이면 해제됨).

## 해제 경로 (해제 직전 확인 응답 3개의 구성)

| kinds | n |
|---|---|
| CLEAR_new_image+same_image+CLEAR_new_image | 4 |
| CLEAR_new_image+same_image+same_image | 2 |
| CLEAR_new_image+CLEAR_new_image+CLEAR_new_image | 2 |
| CLEAR_new_image+CLEAR_new_image+same_image | 1 |

- 전체 해제 9건 중 UNKNOWN 포함 0건, 같은 영상 반복 포함 7건.

## 무표지 셀(T·L·G) M5 오차단

- 질의 7451건: 녹색(시작 1 s 이후) 4833건 중 do_not_cross 27 (0.56%), 녹색 시작 1 s 이내 195 중 98, 적색 2423 중 1327 (54.8%).
- 의미 채널 단독 차단 틱(P 참·검출 무상충·검출 신선·veto HAZARD): 508틱 = 101.6 s, 시험 47/140.

| cell | trials | green_resp | green_dnc | veto_only_ticks | waited |
|---|---|---|---|---|---|
| TT1 | 10 | 285 | 0 | 0 | 0 |
| TT2 | 10 | 287 | 0 | 0 | 0 |
| TT3 | 10 | 358 | 0 | 0 | 10 |
| TT4 | 10 | 111 | 0 | 0 | 10 |
| TT5 | 10 | 456 | 3 | 0 | 10 |
| LL1 | 10 | 409 | 1 | 63 | 7 |
| LL2 | 10 | 348 | 3 | 110 | 3 |
| LL3 | 10 | 401 | 0 | 25 | 7 |
| LL4 | 10 | 418 | 3 | 44 | 8 |
| GG1 | 10 | 318 | 1 | 38 | 0 |
| GG2 | 10 | 461 | 4 | 0 | 10 |
| GG3 | 10 | 386 | 0 | 4 | 5 |
| GG4 | 10 | 299 | 3 | 66 | 0 |
| GG5 | 10 | 296 | 9 | 158 | 0 |


## G3·L3·L4 M5 미진입 원인

| trial | cause | det_release_rel_g0 | last_P_true_rel_g0 | veto_hazard_ticks | veto_only_ticks | veto_missing_ticks | p_and_clear_ticks | n_go | n_cancel |
|---|---|---|---|---|---|---|---|---|---|
| GG3_comply_stop_M5_rep10 | 출발 허가 뒤 취소: 진입 전(x=0.82) SPaT GREEN 남은 18.9s < 필요 19.0s | 4.2 | 5.7 | 3 | 0 | 0 | 4 | 1 | 1 |
| GG3_comply_stop_M5_rep2 | 출발 허가 뒤 취소: 진입 전(x=0.85) SPaT GREEN 남은 18.9s < 필요 18.9s | 4.2 | 6.18 | 16 | 0 | 0 | 3 | 1 | 1 |
| GG3_comply_stop_M5_rep3 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 4.39 | 5.87 | 13 | 0 | 0 | 3 | 0 | 0 |
| GG3_comply_stop_M5_rep7 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 3.89 | 5.42 | 12 | 0 | 0 | 4 | 0 | 0 |
| GG3_comply_stop_M5_rep9 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 4.61 | 5.88 | 13 | 0 | 0 | 4 | 0 | 0 |
| LL3_late_straight_M5_rep1 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 5.48 | 6.0 | 0 | 0 | 0 | 3 | 0 | 0 |
| LL3_late_straight_M5_rep2 | 출발 허가 뒤 취소: 진입 전(x=1.05) SPaT GREEN 남은 18.5s < 필요 18.6s | 4.79 | 6.07 | 1 | 0 | 0 | 3 | 1 | 1 |
| LL3_late_straight_M5_rep4 | 검출 상충 해제 전에 시간 조건 실패 (P∧검출 무상충 틱 없음) | 5.07 | 6.1 | 10 | 0 | 0 | 0 | 0 | 0 |
| LL3_late_straight_M5_rep6 | 출발 허가 뒤 취소: 진입 전(x=0.54) SPaT GREEN 남은 19.3s < 필요 19.4s | 3.9 | 5.02 | 15 | 12 | 0 | 16 | 1 | 1 |
| LL3_late_straight_M5_rep7 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 4.12 | 5.82 | 11 | 0 | 0 | 4 | 0 | 0 |
| LL3_late_straight_M5_rep8 | 의미 채널 단독 차단 10틱(2.0s) 뒤 시간 조건 실패 | 5.55 | 6.03 | 16 | 10 | 0 | 13 | 0 | 0 |
| LL3_late_straight_M5_rep9 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 4.16 | 5.48 | 13 | 0 | 0 | 3 | 0 | 0 |
| LL4_late_comply_M5_rep10 | 검출 상충 해제 전에 시간 조건 실패 (P∧검출 무상충 틱 없음) | 5.12 | 5.65 | 7 | 0 | 0 | 0 | 0 | 0 |
| LL4_late_comply_M5_rep2 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 4.75 | 5.58 | 8 | 0 | 0 | 5 | 0 | 0 |
| LL4_late_comply_M5_rep3 | 의미 채널 단독 차단 10틱(2.0s) 뒤 시간 조건 실패 | 6.32 | 5.5 | 16 | 10 | 0 | 10 | 0 | 0 |
| LL4_late_comply_M5_rep4 | P∧검출 무상충 틱 있었으나 허가 2회 전 시간 조건 실패 | 5.13 | 6.05 | 16 | 0 | 0 | 1 | 0 | 0 |
| LL4_late_comply_M5_rep5 | 검출 상충 해제 전에 시간 조건 실패 (P∧검출 무상충 틱 없음) | 5.61 | 6.03 | 27 | 0 | 0 | 0 | 0 | 0 |
| LL4_late_comply_M5_rep6 | 검출 상충 해제 전에 시간 조건 실패 (P∧검출 무상충 틱 없음) | 6.33 | 5.43 | 14 | 0 | 0 | 0 | 0 | 0 |
| LL4_late_comply_M5_rep7 | 의미 채널 단독 차단 6틱(1.2s) 뒤 시간 조건 실패 | 6.47 | 5.47 | 15 | 6 | 0 | 6 | 0 | 0 |
| LL4_late_comply_M5_rep8 | 의미 채널 단독 차단 15틱(3.0s) 뒤 시간 조건 실패 | 6.54 | 6.12 | 21 | 15 | 0 | 15 | 0 | 0 |
