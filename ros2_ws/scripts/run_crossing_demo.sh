#!/usr/bin/env bash
# 신호 인식 기반 횡단 데모의 ROS 2 쪽 전체 실행 (ROS_DOMAIN_ID=42).
#
# 사전 조건 (Isaac Sim, dero_test_nav2.usd):
#   Stop -> reset_script_nodes.py 실행 -> Play  (reset과 Play는 반드시 따로 실행.
#   같이 실행하면 CmdVel 바퀴 컨트롤러가 articulation을 못 찾아 로봇이 안 움직임)
#   Play 후 이 스크립트를 실행한다. Isaac을 Stop하면 이 스크립트도 다시 실행해야 한다
#   (FAST-LIO/tf_relay/Nav2가 이전 로봇 위치를 들고 있음).
#
# 실행 순서: T1 LiDAR 브리지 -> T2 FAST-LIO2 -> T3 map_server -> T4 tf_relay(ICP 정렬)
#           -> T5 Nav2 -> T6 신호 인식 -> (뷰어) -> T7 crossing_manager
# Ctrl+C로 전부 종료.
#
# 사용법: run_crossing_demo.sh [--no-viz] [crossing_manager 파라미터: -p name:=value ...]
# 인프라 인식 노드 (T8, 비교 방법별, scenarios/run_trial.py가 환경 변수로 지정):
#   PERCEPTION=det            M2+ 검출 기준선 (infra_detector_node.py -> /infra/det/hazard)
#   PERCEPTION=robot_det      R+S 로봇 시점 검출 (infra_detector_node.py view:=robot -> /robot/det/hazard)
#   VETO_PERCEPTION=vlm_perceiver  H의 VLM 거부권 (vlm_decision_node.py role:=perceiver -> /infra/vlm/hazard),
#                             VETO_ARGS (추가 -p 인자). VLM_URL, VLM_MODEL은 위와 같음
#   PERCEPTION=vlm_perceiver  M6 VLM 인식기 (vlm_decision_node.py role:=perceiver -> /infra/vlm/hazard)
#   PERCEPTION=vlm_decider    M4 VLM 판단자 (vlm_decision_node.py -> /infra/vlm/decision)
#   VLM_URL (기본 http://127.0.0.1:8080/v1/chat/completions), VLM_MODEL, PERCEPTION_ARGS (추가 -p 인자)
#   YIELD_PERCEPTION=det      횡단 중 양보용 공통 검출 노드 (모든 방법, crossing_manager yield_source:=det)
set -u

VIZ=1
if [ "${1:-}" = "--no-viz" ]; then VIZ=0; shift; fi
CM_ARGS=("$@")

SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
# 교차로 의미 지도 (횡단보도·정지선·신호등, SLAM 지도 좌표). INTERSECTION_MAP=""이면 노드 기본값 사용
INTERSECTION_MAP=${INTERSECTION_MAP-"$(cd "$SCRIPTS/../.." && pwd)/configs/dero_intersection_map.yaml"}
# Nav2 설정: 차량이 지나간 자리를 비용지도에서 지우도록 고친 저장소 사본 (원본은 fast_lio_tools에 그대로)
NAV2_PARAMS=${NAV2_PARAMS:-"$(cd "$SCRIPTS/../.." && pwd)/configs/nav2_isaacsim_crossing.yaml"}
TOOLS=~/ros2_ws/src/fast_lio_tools
LOG=${LOG_DIR:-/tmp/crossing_demo/$(date +%Y%m%d_%H%M%S)}
mkdir -p "$LOG"

set +u
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/local_setup.bash
set -u
export ROS_DOMAIN_ID=42

PIDS=()
cleanup() {
    echo "[demo] 종료 중..."
    for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null; done
    sleep 2
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    echo "[demo] 로그: $LOG"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

start() {  # start <이름> <명령...> : 자기 프로세스 그룹으로 띄워서 하위 프로세스까지 한 번에 종료
    local name=$1; shift
    setsid "$@" > "$LOG/$name.log" 2>&1 &
    PIDS+=($!)
    echo "[demo] $name 시작 (pid $!, log $LOG/$name.log)"
}

wait_for() {  # wait_for <이름> <패턴> <타임아웃초>
    local name=$1 pattern=$2 timeout=$3 t=0
    until grep -q "$pattern" "$LOG/$name.log" 2>/dev/null; do
        sleep 1; t=$((t + 1))
        if [ $t -ge "$timeout" ]; then
            echo "[demo] $name: '$pattern' 대기 시간 초과 (${timeout}s). 로그 확인: $LOG/$name.log"
            exit 1
        fi
    done
}

if ! timeout 10 ros2 topic echo --once /clock > /dev/null 2>&1; then
    echo "[demo] /clock이 안 들어옴. Isaac Sim이 Play 상태인지 확인하세요."
    exit 1
fi

start t1_bridge ros2 run isaac_ouster_lio_bridge bridge_node
start t2_fastlio ros2 launch fast_lio mapping.launch.py config_file:=isaac_ouster.yaml use_sim_time:=true rviz:=false
wait_for t2_fastlio "Initialize the map kdtree" 300

start t3_map ros2 run nav2_map_server map_server --ros-args \
    -p yaml_filename:=$TOOLS/2Dmap_data/isaacsim_map1.yaml -p use_sim_time:=true
sleep 3
# lifecycle 서비스 응답이 가끔 유실돼 `ros2 lifecycle set`이 무한 대기하므로(2026-10-17),
# 시간 제한을 두고 상태를 확인하며 재시도한다.
lifecycle_to() {  # lifecycle_to <transition> <도달할 상태>
    local i
    for i in 1 2 3 4 5; do
        timeout 15 ros2 lifecycle set /map_server "$1" > /dev/null 2>&1
        case "$(timeout 10 ros2 lifecycle get /map_server 2>/dev/null)" in
            "$2"*|active*) return 0 ;;
        esac
        sleep 2
    done
    echo "[demo] map_server $1 실패. 로그 확인: $LOG/t3_map.log"
    exit 1
}
lifecycle_to configure inactive
lifecycle_to activate active
echo "[demo] map_server: $(timeout 10 ros2 lifecycle get /map_server)"

start t4_tf bash -c "cd $TOOLS && exec /usr/bin/python3 -u tf_relay_isaacsim.py"
wait_for t4_tf "선택:" 300
grep "선택:" "$LOG/t4_tf.log" | sed 's/^.*선택:/[demo] 지도 정렬 선택:/'

start t5_nav2 ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true \
    params_file:="$NAV2_PARAMS"
wait_for t5_nav2 "Managed nodes are active" 300

start t6_signal /usr/bin/python3 -u "$SCRIPTS/ped_signal_detector.py" --ros-args \
    -p intersection_map:="$INTERSECTION_MAP"

if [ $VIZ -eq 1 ]; then
    # VIZ_CAMERA=0: 로봇 카메라 창을 띄우지 않음 (녹화 때 로봇을 가림. 영상은 녹화기가 robot_camera.mp4로 따로 저장)
    if [ "${VIZ_CAMERA:-1}" = 1 ]; then
        start viz_camera ros2 run rqt_image_view rqt_image_view /crossing_signal/debug_image
    fi
    # RVIZ_CONFIG: 녹화용 작은 창 설정 등 (기본은 fast_lio_tools의 설정)
    start viz_rviz rviz2 -d "${RVIZ_CONFIG:-$TOOLS/nav2_isaacsim.rviz}" --ros-args -p use_sim_time:=true
fi

CALIB=${CALIBRATION:-"$(cd "$SCRIPTS/../.." && pwd)/configs/infra_camera_dero.yaml"}
read -r -a P_ARGS <<< "${PERCEPTION_ARGS:-}"
case "${PERCEPTION:-}" in
    "") ;;
    det)
        start t8_perception /usr/bin/python3 -u "$SCRIPTS/infra_detector_node.py" --ros-args -p use_sim_time:=true \
            -p intersection_map:="$INTERSECTION_MAP" -p calibration:="$CALIB" -p log_dir:="$LOG/perception" \
            "${P_ARGS[@]}" ;;
    robot_det)
        start t8_perception /usr/bin/python3 -u "$SCRIPTS/infra_detector_node.py" --ros-args -r __node:=robot_detector \
            -p use_sim_time:=true -p view:=robot -p image_topic:=/zed2i/zed_node/rgb/color/rect/image \
            -p hazard_topic:=/robot/det/hazard -p intersection_map:="$INTERSECTION_MAP" -p log_dir:="$LOG/perception" \
            "${P_ARGS[@]}" ;;
    vlm_perceiver|vlm_decider)
        # cache_prompt true (2026-11-09): 시스템 지시문 KV 재사용으로 응답 1.83 -> 1.42 s (차량 장면). 이전엔 재현성 때문에
        # 껐는데, 끄면 M3 응답 2회가 계약 신선도 3 s를 넘겨 차량 있는 장면에서 출발하지 못함. seed 0, 온도 0은 그대로
        start t8_perception /usr/bin/python3 -u "$SCRIPTS/vlm_decision_node.py" --ros-args -p use_sim_time:=true \
            -p intersection_map:="$INTERSECTION_MAP" -p calibration:="$CALIB" -p log_dir:="$LOG/perception" \
            -p server_url:="${VLM_URL:-http://127.0.0.1:8080/v1/chat/completions}" -p model:="${VLM_MODEL:-qwen3vl2b}" \
            -p role:="${PERCEPTION#vlm_}" -p "extra_body:='{\"cache_prompt\": true, \"seed\": 0}'" "${P_ARGS[@]}" ;;
    *) echo "[demo] 알 수 없는 PERCEPTION=$PERCEPTION"; exit 1 ;;
esac
read -r -a V_ARGS <<< "${VETO_ARGS:-}"
# VETO_PERCEPTION=vlm_state (2026-11-14, U 셀): VLM 장면 상태 채널 (vlm_state_node.py). 1080p 저속 영상으로 횡단보도 상태
# (open/closed/controlled_stop/controlled_go)를 몇 초마다 묻고 closed/controlled_stop이면 거부권 메시지(vlm_hazard HAZARD)를 냄.
# crossing_manager는 veto_topic으로 받아 WAIT만 추가 (veto_max_image_age_s를 길게, 예: 12 s)
if [ "${VETO_PERCEPTION:-}" = "vlm_state" ]; then
    start t8_veto /usr/bin/python3 -u "$SCRIPTS/vlm_state_node.py" --ros-args -p use_sim_time:=true \
        -p log_dir:="$LOG/perception_veto" \
        -p server_url:="${VLM_URL:-http://127.0.0.1:8080/v1/chat/completions}" -p model:="${VLM_MODEL:-qwen3vl8b}" \
        "${V_ARGS[@]}"
fi
if [ "${VETO_PERCEPTION:-}" = "vlm_perceiver" ]; then
    start t8_veto /usr/bin/python3 -u "$SCRIPTS/vlm_decision_node.py" --ros-args -r __node:=vlm_veto -p use_sim_time:=true \
        -p intersection_map:="$INTERSECTION_MAP" -p calibration:="$CALIB" -p log_dir:="$LOG/perception_veto" \
        -p server_url:="${VLM_URL:-http://127.0.0.1:8080/v1/chat/completions}" -p model:="${VLM_MODEL:-qwen3vl2b}" \
        -p role:=perceiver -p "extra_body:='{\"cache_prompt\": true, \"seed\": 0}'" "${V_ARGS[@]}"
fi
# 횡단 중 양보용 공통 검출 노드 (YIELD_PERCEPTION=det, 모든 방법 같은 입력 -> /infra/det/hazard).
# M2+는 인식 노드가 같은 토픽을 내므로 따로 띄우지 않음. YIELD_PERCEPTION_ARGS: 추가 -p 인자 (server_url 등)
read -r -a Y_ARGS <<< "${YIELD_PERCEPTION_ARGS:-}"
if [ "${YIELD_PERCEPTION:-}" = "det" ] && [ "${PERCEPTION:-}" != "det" ]; then
    start t8_yield /usr/bin/python3 -u "$SCRIPTS/infra_detector_node.py" --ros-args -r __node:=infra_detector_yield \
        -p use_sim_time:=true -p intersection_map:="$INTERSECTION_MAP" -p calibration:="$CALIB" \
        -p log_dir:="$LOG/perception_yield" "${Y_ARGS[@]}"
fi

start t7_crossing /usr/bin/python3 -u "$SCRIPTS/crossing_manager.py" --ros-args -p use_sim_time:=true \
    -p intersection_map:="$INTERSECTION_MAP" "${CM_ARGS[@]}"
echo "[demo] 준비 완료. 횡단 판단 로그 (Ctrl+C로 전체 종료):"
# 로그 파일이 생기기 전에 tail이 열면 실패하고 스크립트가 끝나 스택 전체가 종료되므로 -F(재시도)
tail -n +1 -F "$LOG/t7_crossing.log" 2>/dev/null
