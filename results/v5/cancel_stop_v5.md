# B5 취소 → 정지 (v5)

- 확정선 전 취소 사건 5건 (취소 순간 정답 속도 > 0.05 m/s인 '주행 중 취소' 4건, 나머지는 출발 직후 아직 정지 상태).
- 정지 지연 s (주행 중 취소): n=4 중앙값 0.40 p95 0.80 최대 0.80 최소 0.40
- 정지까지 이동거리 m (주행 중 취소): n=4 중앙값 0.15 p95 0.16 최대 0.16 최소 0.13
- 취소 시점 확정선까지 남은 거리 m (전체): n=5 중앙값 1.46 p95 1.69 최대 1.69 최소 -0.01
- 정지 위치가 확정선을 넘은 건: 1; 재허가 전 확정선 통과: 0

## 사유 종류별

| kind | n |
|---|---|
| 차량 | 2 |
| SPaT | 2 |
| VLM | 1 |


## 방법별

| method | cancels | moving | overshoot | commit_before_regrant | stop_delay_median_s | stop_dist_median_m | stop_dist_max_m |
|---|---|---|---|---|---|---|---|
| M5 | 5 | 4 | 1 | 0 | 0.4 | 0.146 | 0.156 |


## 재허가 전 확정선 통과 사례 (취소 뒤 감속 중 확정선을 넘음)

| trial | cancel_rel_g0 | reason_kind | why | gt_x_at_cancel | gt_vx_at_cancel | dist_to_commit_m | stop_delay_s | stop_dist_m | regrant_rel_g0 | category |
|---|---|---|---|---|---|---|---|---|---|---|
