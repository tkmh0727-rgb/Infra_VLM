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
set -u

VIZ=1
if [ "${1:-}" = "--no-viz" ]; then VIZ=0; shift; fi
CM_ARGS=("$@")

SCRIPTS="$(cd "$(dirname "$0")" && pwd)"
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
ros2 lifecycle set /map_server configure > /dev/null && ros2 lifecycle set /map_server activate > /dev/null
echo "[demo] map_server: $(ros2 lifecycle get /map_server)"

start t4_tf bash -c "cd $TOOLS && exec /usr/bin/python3 -u tf_relay_isaacsim.py"
wait_for t4_tf "선택:" 300
grep "선택:" "$LOG/t4_tf.log" | sed 's/^.*선택:/[demo] 지도 정렬 선택:/'

start t5_nav2 ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true \
    params_file:=$TOOLS/nav2_cmd_vel_remap_isaacsim.yaml
wait_for t5_nav2 "Managed nodes are active" 300

start t6_signal /usr/bin/python3 -u "$SCRIPTS/ped_signal_detector.py"

if [ $VIZ -eq 1 ]; then
    start viz_camera ros2 run rqt_image_view rqt_image_view /crossing_signal/debug_image
    start viz_rviz rviz2 -d $TOOLS/nav2_isaacsim.rviz --ros-args -p use_sim_time:=true
fi

start t7_crossing /usr/bin/python3 -u "$SCRIPTS/crossing_manager.py" --ros-args -p use_sim_time:=true "${CM_ARGS[@]}"
echo "[demo] 준비 완료. 횡단 판단 로그 (Ctrl+C로 전체 종료):"
tail -n +1 -f "$LOG/t7_crossing.log"
