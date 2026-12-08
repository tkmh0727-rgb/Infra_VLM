# B4 M3 분해 (v4)

- 녹색 중 대기 틱 가운데 P 참 ∧ 정답 무상충(C*) 틱: **1008** (논문 1,008과 비교).

### 틱 분류 (판단 틱 시점의 최신 VLM 응답 기준)

| cls | ticks | pct |
|---|---|---|
| (i) raw HAZARD | 689 | 68.4 |
| (ii) CLEAR overridden by consistency | 248 | 24.6 |
| (iii) UNKNOWN/other conflict: VLM UNKNOWN (seq 8): The  | 37 | 3.7 |
| stale_or_missing | 18 | 1.8 |
| (iii) UNKNOWN/other conflict: VLM CLEAR 1회 (seq 9), 서로  | 7 | 0.7 |
| (iii) UNKNOWN/other conflict: VLM UNKNOWN (seq 9): The  | 5 | 0.5 |
| (iii) UNKNOWN/other conflict: VLM HAZARD (seq 8): A whi | 2 | 0.2 |
| (iii) UNKNOWN/other conflict: VLM HAZARD (seq 8): CLEAR | 1 | 0.1 |
| (iii) UNKNOWN/other conflict: VLM HAZARD (seq 7): A whi | 1 | 0.1 |

### 응답 단위 (영상 시각이 녹색·C*인 응답)

| cls | responses |
|---|---|
| raw_CLEAR | 565 |
| raw_HAZARD | 88 |
| CLEAR_overridden_by_consistency | 49 |
| raw_UNKNOWN | 34 |

## 오프라인 재평가: (ii)를 CLEAR로 되돌렸을 때 허가 조건(서로 다른 영상 CLEAR 2회, 간격 ≤ 2.5 s, 영상 나이 ≤ 4 s) 충족 틱

- 실제 규칙: 충족 틱 0, 시행 0/50
- (ii)→CLEAR: 충족 틱 199, 시행 23/50
- 주의: 카메라 녹색 1 s 유지·허가 2회(CLEAR 2회 메시지 1건이 허가 2회로 계산됨)는 충족한다고 가정한 근사. 셀별:

| trial | cell | rep | outcome | pc_ticks | (i) raw HAZARD | (ii) CLEAR overridden by consistency | stale_or_missing | GO | permit_ok_ticks_actual | permit_ok_ticks_if_override_clear | first_permit_rel_g0_if_override |
|---|---|---|---|---|---|---|---|---|---|---|---|
| GG1_conflict_M3_rep1 | GG1 | 1 | WAITED | 12 | 12 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep2 | GG1 | 2 | WAITED | 13 | 13 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep3 | GG1 | 3 | WAITED | 12 | 12 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep4 | GG1 | 4 | WAITED | 12 | 12 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep5 | GG1 | 5 | WAITED | 13 | 13 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep6 | GG1 | 6 | WAITED | 14 | 7 |  | 7 |  | 0 | 0 |  |
| GG1_conflict_M3_rep7 | GG1 | 7 | WAITED | 12 | 12 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep8 | GG1 | 8 | WAITED | 13 | 13 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep9 | GG1 | 9 | WAITED | 10 | 10 |  |  |  | 0 | 0 |  |
| GG1_conflict_M3_rep10 | GG1 | 10 | WAITED | 13 | 13 |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep1 | GG2 | 1 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep2 | GG2 | 2 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep3 | GG2 | 3 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep4 | GG2 | 4 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep5 | GG2 | 5 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep6 | GG2 | 6 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep7 | GG2 | 7 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep8 | GG2 | 8 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep9 | GG2 | 9 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG2_slow_proceed_M3_rep10 | GG2 | 10 | WAITED | 0 |  |  |  |  | 0 | 0 |  |
| GG3_comply_stop_M3_rep1 | GG3 | 1 | WAITED | 28 | 20 | 8 |  |  | 0 | 8 | 0.03 |
| GG3_comply_stop_M3_rep2 | GG3 | 2 | WAITED | 29 | 19 | 10 |  |  | 0 | 10 | 0.22 |
| GG3_comply_stop_M3_rep3 | GG3 | 3 | WAITED | 30 | 19 | 11 |  |  | 0 | 8 | 0.22 |
| GG3_comply_stop_M3_rep4 | GG3 | 4 | WAITED | 28 | 18 | 10 |  |  | 0 | 10 | 0.13 |
| GG3_comply_stop_M3_rep5 | GG3 | 5 | WAITED | 31 | 18 | 13 |  |  | 0 | 11 | 0.1 |
| GG3_comply_stop_M3_rep6 | GG3 | 6 | WAITED | 31 | 21 | 10 |  |  | 0 | 10 | 0.13 |
| GG3_comply_stop_M3_rep7 | GG3 | 7 | WAITED | 27 | 19 | 8 |  |  | 0 | 8 | 0.1 |
| GG3_comply_stop_M3_rep8 | GG3 | 8 | WAITED | 30 | 21 | 9 |  |  | 0 | 9 | 0.12 |
| GG3_comply_stop_M3_rep9 | GG3 | 9 | WAITED | 30 | 20 | 10 |  |  | 0 | 10 | 0.05 |
| GG3_comply_stop_M3_rep10 | GG3 | 10 | WAITED | 30 | 21 | 9 |  |  | 0 | 9 | 0.18 |
| GG4_straight_M3_rep1 | GG4 | 1 | WAITED | 28 | 18 | 10 |  |  | 0 | 10 | 0.1 |
| GG4_straight_M3_rep2 | GG4 | 2 | WAITED | 27 | 18 | 9 |  |  | 0 | 9 | 0.17 |
| GG4_straight_M3_rep3 | GG4 | 3 | WAITED | 29 | 19 | 10 |  |  | 0 | 10 | 0.2 |
| GG4_straight_M3_rep4 | GG4 | 4 | WAITED | 30 | 19 | 11 |  |  | 0 | 10 | 0.08 |
| GG4_straight_M3_rep5 | GG4 | 5 | WAITED | 30 | 22 | 8 |  |  | 0 | 8 | 0.23 |
| GG4_straight_M3_rep6 | GG4 | 6 | WAITED | 29 | 15 | 9 | 1 |  | 0 | 10 | 0.13 |
| GG4_straight_M3_rep7 | GG4 | 7 | WAITED | 30 | 18 | 12 |  |  | 0 | 9 | 0.22 |
| GG4_straight_M3_rep8 | GG4 | 8 | WAITED | 30 | 15 | 10 |  |  | 0 | 10 | 0.02 |
| GG4_straight_M3_rep9 | GG4 | 9 | WAITED | 29 | 19 | 9 | 1 |  | 0 | 10 | 0.07 |
| GG4_straight_M3_rep10 | GG4 | 10 | WAITED | 32 | 18 | 14 |  |  | 0 | 11 | 0.02 |
| GG5_leaving_M3_rep1 | GG5 | 1 | WAITED | 29 | 18 | 11 |  |  | 0 | 2 | 5.5 |
| GG5_leaving_M3_rep2 | GG5 | 2 | WAITED | 30 | 18 | 8 |  |  | 0 | 0 |  |
| GG5_leaving_M3_rep3 | GG5 | 3 | WAITED | 30 | 18 | 2 |  |  | 0 | 0 |  |
| GG5_leaving_M3_rep4 | GG5 | 4 | WAITED | 30 | 28 | 1 | 1 |  | 0 | 0 |  |
| GG5_leaving_M3_rep5 | GG5 | 5 | WAITED | 32 | 19 | 13 |  |  | 0 | 4 | 5.63 |
| GG5_leaving_M3_rep6 | GG5 | 6 | WAITED | 30 | 19 |  |  |  | 0 | 0 |  |
| GG5_leaving_M3_rep7 | GG5 | 7 | WAITED | 28 | 21 |  | 7 |  | 0 | 0 |  |
| GG5_leaving_M3_rep8 | GG5 | 8 | WAITED | 29 | 16 | 13 |  |  | 0 | 3 | 5.37 |
| GG5_leaving_M3_rep9 | GG5 | 9 | WAITED | 27 | 18 |  |  |  | 0 | 0 |  |
| GG5_leaving_M3_rep10 | GG5 | 10 | WAITED | 31 | 20 |  | 1 |  | 0 | 0 |  |
