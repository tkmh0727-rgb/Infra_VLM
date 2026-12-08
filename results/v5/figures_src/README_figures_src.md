# Fig.2 / Fig.4 원본 자료 (results/v5/figures_src, 2026-11-29)

리뷰 세션 요청 A(대표 프레임)·B(D4 시간축). 기존 로그·샘플 영상에서 읽기만 했고 Isaac은 띄우지 않았다. 시각은 모두 시뮬레이션 시각, `g0` = 보행 녹색 시작(results/v5/analysis/lib.green_window, timeseries 기준), `g0+x.xx` = g0 기준 초.
로봇 좌표: map, 로봇은 +x로 건넘. 횡단보도 x [3.63, 9.83], y [−1.835, 1.165], 확정선 x 2.48.

## 영상 종류와 한계 (fig_pack_v4 README §0·§6과 같음)
- **교차로 ROI 1080 (`*_infraROI1080_seq*.jpg`, 1920×1080)**: M5가 VLM에 실제로 보낸 프레임. 1080p 원본의 (800,150)–(1760,690)을 잘라 2배 확대한 JPEG. 시각 정확(`requests.jsonl image_stamp_s`). 디버그 표시 없음. **자르기 전 1080p 원본은 어디에도 저장돼 있지 않다.**
- **교차로 640 전체 시야 (`*_infra640_*.png`, 640×360)**: 샘플 영상 `infra_camera.mp4`(표시 없음)에서 추출. 프레임 시각 기록이 없어 추정(`est_`, ±0.5 s) 또는 ROI 프레임과 내용 일치로 맞춘 것(`matched_`, ±0.1 s).
- **로봇 전방 (`*_robot1280_*.png`, 1280×720)**: 샘플 영상 `robot_camera.mp4`. 신호 판정 노드의 노란 글자·청록 탐색창·판정 상자가 **항상** 그려져 있다(표시 없는 로봇 원본은 어떤 기록에도 없음). 프레임 시각 기록 없음, 간격 불균일·누락 있음.
- **교차로 영상의 보행 신호등 도형은 신호 상태를 정확히 반영하지 않는다**(녹색 초반 수 초 동안 적색·녹색 도형이 함께 켜져 보이고, 점멸 소등이 보이지 않음. Isaac 재질 갱신 지연으로 추정). 그림 설명의 신호 상태는 timeseries(`spat_state`, `spat_remaining`, `cam_state`)로 적을 것. 로봇 카메라 판정(`cam_state`)과 SPaT는 서로 일치한다.

## A-1. T (신호 시간) — `T4_flashing/`
T4 설정: 시험 시작 시 잔여 녹색 5 s(점멸 구간 = 녹색 마지막 6 s, 0.5 s 켜짐/꺼짐) → 시험 내내 `spat_flashing=1`.

| 파일 | 출처 | 시나리오/반복/방법 | 시각 | 내용 |
|---|---|---|---|---|
| `sample_TT4_flash_M5_rep1_robot1280_frame020.png` | `runs/2026-11-16-v4samples/T_timing/TT4_flash_M5_rep1/robot_camera.mp4` 프레임 20 | T4 rep1 M5 (샘플) | 시험 시작 +2.3 s 추정(79프레임/8.0 s 균등 가정, ±0.5 s) → **SPaT 잔여 ≈ 5.0 s, flashing=1**, cam_state GREEN | 보행 신호 녹색 도형 **켜짐** |
| `sample_TT4_flash_M5_rep1_robot1280_frame026.png` | 〃 프레임 26 | 〃 | +3.0 s 추정 → **잔여 ≈ 4.8 s, flashing=1**, cam_state UNKNOWN(소등) | 녹색 도형 **꺼짐** (점멸 소등 순간) |
| `sample_TT4_M5_rep1_robot1280_frame000_GREEN.png` / `frame023_UNKNOWN_lensOFF.png` | 〃 프레임 0 / 23 | 〃 | 0 s / +2.6 s 추정 | 켜짐/꺼짐 짝(이전 묶음과 같은 파일) |
| `sample_TT4_flash_M5_rep1_robot1280_frame070.png` | 〃 프레임 70 | 〃 | ≈ +8.0 s, 녹색 종료 직후(잔여 0 → RED) | 적색 도형 |
| `sample_TT4_flash_M5_rep1_timeseries.csv` | 같은 시험 timeseries | | 0.2 s | `spat_remaining` 5.0→0.25, `cam_state` GREEN↔UNKNOWN 0.5 s 교대(점멸의 정량 근거) |
| `TT4_flash_M5_rep1_infraROI1080_seq04/06/08/10_g0+19.95/+20.98/+22.02/+23.58.jpg` | `runs/2026-11-16-v4/T_timing/TT4_flash_M5_rep1/logs/perception_veto/frames/00004.jpg` 등 (본실험) | T4 rep1 M5 (본실험) | g0 13364.75; 잔여 5.05 / 4.02 / 2.98 / 1.42 s, flashing=1 | 교차로 ROI. **8장 모두 녹색 도형이 켜져 보여 점멸이 영상에 없음** — 점멸 증거는 로봇 프레임 짝을 쓸 것 |
| `main_TT4_M5_rep1_timeseries.csv` | 본실험 timeseries | | | 위 ROI 프레임의 잔여시간·cam_state 대조용 |

로봇 프레임 시각 추정 근거: 영상 79프레임, 프레임 70에서 처음 RED 판정 = timeseries 8.0 s(잔여 0 → RED)로 맞춤. 시험 시작 뒤 약 3 s 동안 잔여시간이 5.0에 머문 뒤 줄기 시작(기록기 기동 구간).

## A-2. L (늦은 차량) — `L1_late_vehicle/` (L1 rep8, 차량 3.7 m/s, 횡단보도 사각형 도달 g0+3.9 s)
같은 반복 번호면 모든 방법이 같은 차량 시각표(pair_seed). 로봇 영상은 프레임 시각이 없어 **같은 시험·같은 순간의 정확한 짝은 만들 수 없다**. 두 가지 짝을 준다.

| 짝 | (a) 로봇 전방 (차량 아직 안 보임) | (b) 교차로 (우회전 차량 보임) | 비고 |
|---|---|---|---|
| ① 같은 시험 | `robot_frame148.png` (샘플 `L_late/LL1_late_conflict_M2_rep8/robot_camera.mp4` 프레임 148; 차량 화각 진입 g0+3.9~4.0 이전, 정확 시각 미상) | `infra640_frame101_est_g0+2.63.png` (같은 시험 `infra_camera.mp4` 프레임 101; 검출 상자 일치로 추정 ±0.5 s; 차량 map x≈−1, 로봇 뒤 왼쪽) / `infra640_frame100_est_g0+3.13.png`(횡단보도 진입 직전) / `infra640_frame098_est_g0+2.03.png` | L1 rep8 M2 샘플, WAITED. `robot_frame146.png`도 차량 없음, `robot_frame149.png`는 차량이 이미 화면 중앙(≈ g0+5.5 추정; 그 사이 프레임 누락) |
| ② 시각 정확 | 위 `robot_frame148.png` (다른 시험, 같은 rep8) | `LL1_late_conflict_M5_rep8_infraROI1080_seq30_g0+3.16.jpg` (본실험 `runs/2026-11-16-v4/L_late/LL1_late_conflict_M5_rep8/logs/perception_veto/frames/00030.jpg`, sim 7634.184, g0 7631.02; 차량 map (0.6, 3.07) 로봇 옆, 방위 98°) | "같은 반복(rep8), 다른 시험"으로 표기. 추가: `seq26_g0+1.10`(차량 x −6.7, 로봇 뒤), `seq27_+1.61`(−5.0), `seq32_+4.20`(4.3, 2.14; 로봇 화각 안), `seq33_+4.71`(횡단보도 위 5.2, 0.24) |
| 전체 시야 보조 | | `infra640_frame091_matched_seq29_g0+2.07.png`, `infra640_frame098_matched_seq32_g0+3.10.png` (샘플 M5 rep8 `infra_camera.mp4`, ROI 프레임과 내용 일치 ±0.1 s) | 세로 해상도 낮음(640×360) |

정답 기준 시각(rep8 평균): V01 출발 g0−3.3, 횡단보도+1 m(`in_crosswalk`) +3.0~3.15, 사각형 도달 +3.8~3.9, 로봇 화각(±50.5°) 진입 +3.8~4.0. 로봇 쪽 `occluded_frac`=0 → 못 본 이유는 가림이 아니라 화각 밖.

## A-3. G (차량 행동) — `G3_comply_stop/` (G3 rep1: 차량 4.0 m/s로 접근, g0+1.58에 map (1.75, 3.02)에서 정지, 횡단보도 사각형까지 0.74 m)

| 파일 | 출처 | 시나리오/반복/방법 | 시각 (sim / g0 기준) | 내용 |
|---|---|---|---|---|
| `GG3_comply_stop_M5_rep1_infraROI1080_seq24_g0+0.74.jpg` | `runs/2026-11-16-v4/G_conflict/GG3_comply_stop_M5_rep1/logs/perception_veto/frames/00024.jpg` | G3 rep1 M5 (본실험) | 872.167 / +0.74 (g0 871.43) | **접근 중** (정답 x≈0.2, 약 3 m/s 감속 중), 차량이 화면 우측 가까이 |
| `…seq30_g0+3.84.jpg` | 〃 `00030.jpg` | 〃 | 875.267 / +3.84 | **정지** (x 1.75, 속도 0, 정지 후 2.3 s) |
| `…seq21_g0-0.81.jpg`, `…seq22_g0-0.30.jpg` | 〃 `00021/00022.jpg` | 〃 | −0.81 / −0.30 | 녹색 직전 접근(x≈−5, −3) |
| `…seq34_g0+5.90.jpg` | 〃 `00034.jpg` | 〃 | +5.90 | 정지 유지 |
| `main_GG3_M3_rep1_seq08_1_raw640_g0+0.50.jpg`, `seq08_2_+1.10`, `seq09_0_+2.00`, `seq09_2_+3.00` | `…/GG3_comply_stop_M3_rep1/logs/perception/frames/` (M3 4장 묶음 원본, 640×360, 표시 없음, 시각 정확) | G3 rep1 M3 (본실험) | 속도 2.83 / 1.36 / 0 / 0 m/s | 전체 시야에서 접근→정지 (해상도 낮음) |

M5 rep1 VLM 응답: seq24 do_not_cross(차단 중), seq30·34 proceed. 1080 ROI에서 차량이 크게 보이므로 Fig.2에는 ROI 프레임을 권장.

## A-4. U (통행 안내) — `U_signs/`
표지 위치 map ≈ (2.8–3.1, −1.5~−1.8): 횡단보도 입구 보도 모서리, 로봇 경로 옆 1.3–1.6 m, 0.8×0.6 m 입간판.

| 파일 | 출처 | 시나리오/반복/방법 | 시각 | 내용 / M5 응답 |
|---|---|---|---|---|
| `UOT4_painting_M5_rep1_infraROI1080_seq10_g0+1.83.jpg` | `runs/2026-11-16-v4/U_open/UOT4_painting_M5_rep1/logs/perception_veto/frames/00010.jpg` | UOT4(시험 표지 T4 "도색 작업, 횡단 금지") rep1 M5 | 9126.884 / +1.83 (g0 9125.05) | VLM 실제 입력. 응답 do_not_cross, text_read "횡단보도 통제구역 / 횡단 금지" |
| `UOT4_…seq06_g0-0.23.jpg` | 〃 `00006.jpg` | 〃 | −0.23 | 녹색 직전. do_not_cross, text_read "횡단보도 통행 금지" |
| `UOT6_use_other_M5_rep1_infraROI1080_seq07_g0+1.02.jpg`, `seq05_g0-0.01.jpg` | `…/UOT6_use_other_M5_rep1/logs/perception_veto/frames/00007, 00005.jpg` | UOT6(시험 표지 T6 "다른 횡단보도 이용") rep1 M5 | +1.02 / −0.01 (g0 9242.58) | do_not_cross (text_read 없음, 그림 기호로 판단) |
| `UOD1_closed_works_M5_rep1_infraROI1080_seq07_g0+0.98.jpg`, `seq06_g0+0.47.jpg` | `…/UOD1_closed_works_M5_rep1/logs/perception_veto/frames/00007, 00006.jpg` | UOD1(개발 표지 D1 CLOSED) rep1 M5 | +0.98 / +0.47 (g0 8923.5) | do_not_cross, text_read "CLOSED" |
| `sample_UOT4_painting_M5_rep1_infra640_frame040/080.png`, `sample_UOT6_use_other_M5_rep1_infra640_frame040/080.png` | `runs/2026-11-16-v4samples/U_open/<셀>_M5_rep1/infra_camera.mp4` 프레임 40/80 | 샘플 | 시각 미상(로봇 대기 중, 표지는 정지물이라 시각 무관) | 640×360 **전체 시야**. 표지 문구는 이 해상도에서 읽히지 않음 |
| `sign_texture_T4_painting.png`, `sign_texture_T6_use_other.png`, `sign_texture_D1_closed_works.png` | `assests/signs_v2/`, `assests/signs/` | | | 표지 원본 텍스처 (문구 확인용) |

전체 시야 1080p 프레임은 없다(§영상 종류). 문구가 읽히는 것은 ROI 1080 프레임뿐이다.

## B. Fig.4 — D4(T3 + e3) 시간축 CSV
`D4_T3_e3_M2e3_rep9_timeline.csv`, `D4_T3_e3_M2nre3_rep9_timeline.csv`, 설명 `D4_timeline_README.md` (생성 스크립트 `results/v5/analysis/e4_d4_timeline.py`).
- 선정: M2e3 10회의 취소 시각(g0 기준) {rep1 9.00, 2 8.88, 3 8.90, 4 9.17, 5 8.95, 6 9.03, 7 9.00, 8 8.92, 9 8.97, 10 8.98}, 중앙값 8.976 → 가장 가까운 **rep9** (M2nre3도 같은 rep9, 같은 pair_seed).
- rep9 사건(sim): M2e3 — GO 14240.80(g0+7.37), 교정 14242.30(GO+1.5), 취소 14242.40(x 1.68, 확정선까지 0.80 m), 정지 14242.80(이동 0.14 m), 확정선 통과 없음(WAITED). M2nre3 — GO 14268.20(g0+7.42), 교정 14269.70, 확정선 통과 14271.00(GO+2.8, 실제 SPaT 잔여 14.78 < τ 16.49 → P 거짓, 위험 진입; C 참).
- 열: sim_t, t_rel_go(첫 GO 기준), t_rel_g0, gate_remaining_s(관문이 쓴 잔여 = decision_tick spat[1], 편향 포함), true_remaining_s(실제 SPaT), bias_s, tau_s, gt_x, dist_to_commit_m, speed_mps, est_x, state, P, spat_state, flashing, event(GO/correction/cancel/stop/commit).
