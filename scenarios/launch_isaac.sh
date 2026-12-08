#!/usr/bin/env bash
# Isaac Sim + MCP 확장 실행 (ROS 2 브리지가 동작하는 환경으로).
# 셸에 시스템 ROS(py3.10)가 source돼 있으면 Isaac 내부 rclpy를 못 불러와 ROS 토픽이 하나도 안 나오므로
# PYTHONPATH 등을 지우고 Isaac 번들 ROS 라이브러리를 쓴다. 로그 끝에 "rclpy loaded"가 보이면 정상.
#
# 사용법: launch_isaac.sh [로그 파일]   (scenarios/run_trial.py가 Isaac이 멈췄을 때 자동으로 다시 띄울 때도 사용)
set -eu
LOG=${1:-/tmp/isaac_launch.log}
ENV_ROOT=~/miniconda3/envs/env_isaaclab
BR=$ENV_ROOT/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib
cd ~/isaacsim-mcp-server
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH \
    ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=42 \
    LD_LIBRARY_PATH=$ENV_ROOT/lib:$BR \
    $ENV_ROOT/bin/isaacsim isaacsim.exp.full.kit --ext-folder "$PWD" --enable isaac.sim.mcp_extension \
    > "$LOG" 2>&1
