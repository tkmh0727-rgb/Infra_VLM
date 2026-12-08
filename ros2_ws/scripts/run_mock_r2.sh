#!/usr/bin/env bash
# 실로봇 R2 (모사 SPaT로 관문 시연): mock_infra + crossing_manager(v5)만 띄운다. 로봇 스택(FAST-LIO2, Nav2, TF map->base_footprint,
# navigate_to_pose)은 docs/real_robot_handoff.md대로 먼저 띄워 둘 것. 전방 카메라 인식(ped_signal_detector)을 실제로 쓰면 CAM=0.
#
#   run_mock_r2.sh A|B|C|D [LOG_DIR]
#     A  M2,  오차 없음             r_start 25
#     B  M2  + e3 (편향 +4 s, GO+1.5 s 교정) r_start 19  -> 실제값만으로는 P 거짓(τ(x0)≈19.1), 편향으로 GO, 교정 때 P 거짓 -> 재검사가 취소
#     C  M2nr + e3                   r_start 19  -> 같은데 재검사 없음 -> 확정선 통과(위험 진입)
#     D  M2 + 늦은 위험 (출발 뒤 0.3 m 이동 + 1.0 s 뒤 상충 보고) r_start 25
# 환경변수: INTERSECTION_MAP(기본 configs/dero_intersection_map.yaml -> 실제 교차로 yaml로 교체), SPAT_SIGNAL(기본 Pedestrian_South),
#   CAM(1=모사 카메라 상태 발행, 0=실제 인식 사용), GOAL("x,y,yaw" 횡단 목표, 기본 11.7,-0.3,0.0), EXTRA_CM(관리자 추가 -p 인자)
set -eu
COND=${1:?A|B|C|D}
LOG=${2:-/tmp/mock_r2_$(date +%H%M%S)}
mkdir -p "$LOG"; export LOG_DIR="$LOG"
SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$SCRIPTS/../.." && pwd)"
MAP=${INTERSECTION_MAP:-$REPO/configs/dero_intersection_map.yaml}
SIG=${SPAT_SIGNAL:-Pedestrian_South}
CAM=${CAM:-1}
GOAL=${GOAL:-11.7,-0.3,0.0}
MOCK=(-p spat_signal:="$SIG" -p publish_cam_state:=$([ "$CAM" = 1 ] && echo true || echo false))
CM=(-p use_sim_time:=false -p intersection_map:="$MAP" -p spat_signal:="$SIG" -p decision_mode:=fusion -p hazard_source:=det
    -p hazard_topic:=/infra/det/hazard -p yield_source:=det -p yield_topic:=/infra/det/hazard -p clear_on_red:=true -p start_mode:=wait_at_start
    -p "goal:=[${GOAL}]")
case "$COND" in
  A) MOCK+=(-p r_start:=25.0) ;;
  B) MOCK+=(-p r_start:=19.0); CM+=(-p spat_remaining_bias_s:=4.0 -p spat_bias_until_go_plus_s:=1.5) ;;
  C) MOCK+=(-p r_start:=19.0); CM+=(-p spat_remaining_bias_s:=4.0 -p spat_bias_until_go_plus_s:=1.5 -p abort_recheck:=false) ;;
  D) MOCK+=(-p r_start:=25.0 -p late_hazard:=true -p move_trigger_m:=0.3 -p hazard_delay_s:=1.0 -p fake_vehicle_x:=20.0 -p fake_vehicle_y:=0.0) ;;
  *) echo "조건은 A|B|C|D"; exit 1 ;;
esac
echo "[mock_r2] 조건 $COND, 로그 $LOG, 지도 $MAP, 신호 $SIG, 모사 카메라 $CAM"
echo "[mock_r2] mock_infra ${MOCK[*]}"
echo "[mock_r2] crossing_manager ${CM[*]} ${EXTRA_CM:-}"
/usr/bin/python3 -u "$SCRIPTS/mock_infra.py" --ros-args "${MOCK[@]}" > "$LOG/mock_infra.log" 2>&1 &
MPID=$!
sleep 1
# shellcheck disable=SC2086
/usr/bin/python3 -u "$SCRIPTS/crossing_manager.py" --ros-args "${CM[@]}" ${EXTRA_CM:-} 2>&1 | tee "$LOG/t7_crossing.log"
kill $MPID 2>/dev/null || true
