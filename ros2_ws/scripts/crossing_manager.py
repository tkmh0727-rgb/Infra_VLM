#!/usr/bin/env python3
"""
보행자 신호로 Nav2 횡단 목표를 보내고/취소하는 노드. 인프라 SPaT(/infra/spat)와 로봇 카메라
인식(/crossing_signal/state)을 융합해 GO/WAIT를 판단한다.

판단 모드 (decision_mode):
  fusion      (기본) 실행 계약의 신호 조건 P(아래)가 참이고, 카메라도 GREEN이 green_hold_s 이상 유지될 때 GO.
              둘이 다르면 WAIT. SPaT가 spat_timeout_s 이상 끊기면 GO 없음 (카메라 단독 대체 없음, 실행 계약).
  spat_only   SPaT 조건(P)만 본다.
  vision_only 카메라만 본다. 남은 시간을 모르므로 녹색 시작(RED->GREEN 전환)을 직접 봤고
              녹색 시작 후 max_green_age_s 이내일 때만 GO.
  vlm         VLM이 교차로 영상 + SPaT context + 로봇 context를 함께 보고 낸 GO/WAIT(/infra/vlm/decision,
              vlm_decision_node.py)를 따른다. 실행 전에 Safety Shield가 VLM과 독립적으로 재검사한다:
              VLM 판단이 최신인지(영상 시각 기준 vlm_max_age_s), SPaT 녹색인지, 남은 녹색이
              남은 횡단 거리 / nominal_speed_mps + safety_margin_s 이상인지 (shield_enabled).
              VLM 응답마다 VLM 원래 판단 / Shield 결과 / 최종 판단을 /crossing_manager/vlm_log와
              로그 "[VLM] ..." 줄로 따로 남긴다.
  vision_naive 비교용 기준(baseline). 카메라 GREEN이 green_hold_s 유지되면 남은 시간과 상관없이
              GO. S1(잔여시간 딜레마)에서 녹색 끝 무렵 진입해 횡단 중 빨간불을 맞는 기존 방식.

공통 실행 계약 (paper "공통 실행 계약", fusion·spat_only·vlm):
  P(t) = SPaT 녹색 AND 점멸 아님(block_flashing) AND 남은 녹색 R >= tau(x),
  tau(x) = max(0, clear_x - x) / nominal_speed_mps + safety_margin_s. x는 매번 현재 위치 (위치를 모르면 P 거짓).
  허가 2회: 서로 다른 프레임에 대한 허가가 연속 permit_confirm번(M4는 vlm_go_confirm번)이어야 출발. 프레임은
    위험 정보의 근거 영상 시각(image_stamp_s, 없으면 메시지 수신 번호), 위험 정보를 안 쓰는 N은 SPaT 메시지 수신 번호.
    같은 프레임은 두 번 세지 않는다. M6 위험 정보는 인식 노드가 이미 서로 다른 영상 CLEAR 2회를 묶어 내므로
    (confirmed_frames) 그 한 메시지로 충족. 진입 전 취소 후에는 처음부터 다시 센다.
  신선도: 위험 정보가 hazard_timeout_s(1 s) 넘게 끊기거나 근거 영상이 hazard_max_image_age_s(4 s, 11-09까지 3 s)보다 오래되면 위험.
    허가에 쓰인 각 영상의 나이는 허가가 난 시점 기준 (검출기는 틱마다 여기서, VLM 인식기는 응답 시점에 max_image_age_s로).
    M4 GO는 근거 영상이 vlm_max_age_s(4 s) 이내일 때만 유효.
  재검증: 출발부터 진입 확정선(commit_x)까지 P(SPaT 끊김·점멸·남은 시간), 로봇 위치, 인식 신선도를 매 주기 다시
    검사하고 하나라도 깨지면 취소 후 대기 (abort_reason).

시작 방식 (start_mode):
  goal_first    (기본) 시작하자마자 움직인다. GO가 아니면 정지선(stop_line)을 Nav2 목표로 줘서
                거기서 Nav2가 감속해 멈추게 하고, GO가 되는 순간 최종 목표(goal)로 바꿔 건넌다.
                (최종 목표로 달리다 적신호에서 취소하면 0.8 m/s에서 1 m 넘게 미끄러지므로
                정지선을 목표로 주는 방식을 쓴다.)
  wait_at_start 시작 위치에서 GO까지 움직이지 않는다.

상태:
  WAIT     : 시작 위치에서 대기 (wait_at_start, 또는 Nav2 준비 전).
  APPROACH : 정지선으로 이동 중. 이 사이에 GO가 되면 바로 최종 목표로 바꾼다.
  HOLD     : 정지선에서 GO 조건을 기다림.
  CROSSING : 최종 목표로 이동 중. 횡단보도 진입 전(map x < commit_x)에 카메라 RED,
             또는 실행 계약 재검증(P, 위치, 인식 신선도)이 깨지면 goal을 취소하고 HOLD로.
             진입 후에는 멈추지 않는다 (횡단보도 한가운데 정지가 가장 위험).
  CLEARING : 진입 후 빨간불(카메라 RED, 또는 SPaT가 GREEN 아님)이거나, SPaT상 남은 녹색이
             (clear_x - x) / 현재 속도 + clear_margin_s보다 짧은 상태 (clear_on_red). 멈추거나
             되돌아가지 않고 Nav2 목표를 그대로 유지해 계속 건넌다 (경로 추종·장애물 회피 유지).
             Nav2는 직선 구간에서 이미 최고 속도(0.8 m/s) 근처로 달리므로 따로 속도를 올리지 않는다.
             (2026-10-28 이전에는 Nav2를 끄고 0.8 m/s로 직접 직진했는데, 장애물 회피가 없어 차량과
             충돌하고 방향 보정이 약해 연석에 걸려서 바꿨다.) 카메라만 쓰는 모드는 카메라 RED에만 반응.
  YIELD    : 횡단 중 진행 방향 앞에 차량이 있어 멈춘 상태 (yield_source가 none이 아닐 때). 차량이
             지나가면 다시 CROSSING. 횡단보도 한가운데 정지는 신호 때문에는 하지 않고, 차량 때문에만 한다.
  DONE     : 횡단 완료. 로그에 "빨간불 아래 횡단보도 체류 시간"(SPaT 기준)을 남긴다.

차량 위험 정보 (hazard_source):
  none (기본) 차량 정보를 쓰지 않음 (Nav2 비용지도의 LiDAR 장애물만)
  gt          인프라 정답 위험 정보 /infra/gt/hazard (시뮬레이션 상한선 비교용)
  det         M2+ 검출 기준선 /infra/det/hazard (infra_detector_node.py: 검출 + 추적 + 점유 예측, 콘 통로 막힘)
  vlm         M6 VLM 인식기 /infra/vlm/hazard (vlm_decision_node.py role:=perceiver: HAZARD/CLEAR/UNKNOWN)
  hazard_topic을 출처에 맞게 함께 준다. 메시지에 image_stamp_s가 있으면 영상 나이가 hazard_max_image_age_s를
  넘을 때 끊긴 것으로 본다. 위험 정보가 끊기거나 오래되면 위험으로 본다 (끊김을 위험 없음으로 보지 않음).
  출발 전·진입 전: crosswalk_conflict(차량이 횡단보도 안이거나 eta_horizon 안에 진입)면 대기/취소.

횡단 중 양보 정보 (yield_source): 진입 결정과 분리해 모든 방법이 같은 입력을 쓴다 (2026-11-06, 실제 로봇에서도
  쓸 수 있는 인프라 검출·추적 결과. 예전에는 hazard_source의 차량 목록이라 G·M2+만 차량 기반 양보를 했음).
  det (기본)  yield_topic(/infra/det/hazard)의 차량 목록. 실행기가 인식 방식과 별도로 검출 노드를 띄운다
  hazard      예전 방식 (hazard_source의 차량 목록)
  none        차량 기반 양보 없음 (Nav2 LiDAR만)
  차량 중심이 로봇 앞 yield_distance_m 이내, 옆 yield_lateral_m 이내이거나 위험 차량의 conflict_x가 앞에 있으면 YIELD.

교차로 정보: intersection_map 파라미터로 의미 지도(configs/dero_intersection_map.yaml)를 주면
  횡단보도 범위, 정지선, 목표, 볼 신호를 거기서 읽고 진입 기준선/이탈 지점을 로봇 크기로 계산한다
  (commit_x = 횡단보도 시작 - 로봇 앞 길이 - commit_margin_m, clear_x = 끝 + 뒤 길이 + clear_margin_m).
  주지 않으면 아래 파라미터 기본값을 그대로 쓴다.

출력: /crossing_manager/status (std_msgs/String, 상태 + 판단 근거)
실행 (ROS_DOMAIN_ID=42):
    /usr/bin/python3 crossing_manager.py --ros-args -p use_sim_time:=true
"""

import json
import math
import os

import yaml

import rclpy
import rclpy.parameter
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class CrossingManager(Node):
    def __init__(self):
        super().__init__("crossing_manager")
        # 횡단보도 world x[-3.1, 3.1] -> map x[3.63, 9.83] (로봇 시작 world 5.996 = map 0.73).
        # 목표 11.7: 도착 허용오차 0.7 m 안에서 일찍 멈춰도 로봇 뒷부분(base 뒤 0.68 m)이
        # 횡단보도를 벗어나 건너편 보도 경사로 위에 선다.
        self.declare_parameter("goal", [11.7, -0.3, 0.0])  # map x, y, yaw
        # 정지선: 로봇 앞부분(base 앞 0.65 m)이 횡단보도(map x 3.63) 약 0.7 m 앞에 오는 위치.
        # Nav2 도착 허용오차 0.7 m 때문에 이보다 조금 앞에서 멈출 수 있다(안전한 쪽).
        self.declare_parameter("stop_line", [2.3, 0.0, 0.0])
        self.declare_parameter("start_mode", "goal_first")  # goal_first | wait_at_start
        # 이 x를 넘으면 신호가 바뀌어도 계속 건넌다. 2.9 = 로봇 앞부분(base 앞 0.65 m)이 횡단보도
        # (map x 3.63)에 닿는 위치. 이보다 뒤에서 취소하면 로봇 전체가 보도 위에 멈춘다
        # (예전 값 3.4는 앞부분이 횡단보도에 걸친 채 멈출 수 있었음).
        self.declare_parameter("commit_x", 2.9)
        self.declare_parameter("decision_mode", "fusion")  # fusion | spat_only | vision_only | vision_naive
        self.declare_parameter("spat_signal", "Pedestrian_South")
        self.declare_parameter("spat_timeout_s", 1.0)
        # Nav2 횡단 실측 약 20~25 s (출발~x 9.7). 목표를 11.7로 옮겨 거리가 늘어난 만큼 보탬.
        # 출발~횡단 완료 실측 (Nav2 최고 0.8 m/s, 가속 1.0, 2026-10-29: 14.1 s. 0.6 m/s 18.5 s, 이전 0.3 가속 28 s)
        self.declare_parameter("crossing_time_s", 14.1)
        self.declare_parameter("safety_margin_s", 5.0)
        self.declare_parameter("green_hold_s", 1.0)
        self.declare_parameter("max_green_age_s", 20.0)    # vision_only 전용
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        # 진입 후 신호 대응. clear_x = 로봇 뒷부분(base 뒤 0.68 m)이 횡단보도 끝(map x 9.83)을
        # 벗어나는 위치. 필요 시간은 현재 속도(위치 변화로 추정, 하한 min_speed_est)로 계산.
        self.declare_parameter("clear_on_red", True)
        self.declare_parameter("clear_x", 10.6)
        # CLEARING 예측에 쓰는 속도 하한. 정지 후 재출발 직후의 낮은 측정 속도로 '못 건넌다'고 잘못 예측하지 않게
        # 기준 속도(0.53)의 약 75% (2026-10-29, 이전 0.2)
        self.declare_parameter("min_speed_est", 0.5)   # 기준 속도 0.70의 약 75% (0.6 m/s 때 0.4)
        self.declare_parameter("clear_margin_s", 2.0)
        self.declare_parameter("crosswalk_x", [3.63, 9.83])     # map x 범위 (체류 시간 계산용)
        self.declare_parameter("robot_extent", [0.65, 0.68])    # base 기준 앞, 뒤 길이
        self.declare_parameter("vlm_topic", "/infra/vlm/decision")
        self.declare_parameter("vlm_max_age_s", 4.0)         # VLM 입력 영상이 이보다 오래됐으면 무시 (ROS 시계)
        self.declare_parameter("shield_enabled", True)
        # Shield의 필요 시간 계산 (VLM context와 같은 값). 9.8 m / 14.1 s (가감속 포함, 최고 0.8 m/s).
        # 2026-10-29 이력: 0.38 (가속 0.3) -> 0.53 (최고 0.6) -> 0.70
        self.declare_parameter("nominal_speed_mps", 0.70)
        self.declare_parameter("hazard_source", "none")      # none | gt | det | vlm
        self.declare_parameter("hazard_topic", "/infra/gt/hazard")
        self.declare_parameter("hazard_timeout_s", 1.0)
        self.declare_parameter("hazard_max_image_age_s", 4.0)   # 실행 계약 신선도 (영상 시각 기준, ROS 시계). 2026-11-09 3 -> 4 s:
        # M3 지시문 v5는 차량이 보이면 응답 약 1.8 s라 응답 2회가 3 s를 넘겨 출발 못 함. 검출기(5 Hz)는 두 값의 결과가 같음
        self.declare_parameter("yield_max_image_age_s", 4.0)
        # H (검출기 + VLM 거부권, 2026-11-07): veto_topic의 VLM 인식기 보고가 신선하고 HAZARD면 진입하지 않음 (WAIT만 추가).
        # 보고가 없거나 오래됐거나 CLEAR/UNKNOWN이면 주 위험 정보(hazard_source)만으로 판단 -> VLM은 GO를 만들지 못함
        self.declare_parameter("veto_topic", "")
        self.declare_parameter("veto_max_image_age_s", 4.0)    # 횡단 중 양보 정보 신선도 (진입 판단 기준과 따로)
        self.declare_parameter("veto_required", False)   # M5 v2: 신선한 거부권 보고가 있어야 GO 허용 (없으면 WAIT, 2026-11-15)
        self.declare_parameter("vlm_go_confirm", 2)   # VLM 최종 GO가 서로 다른 영상에서 이만큼 연속이어야 출발 (실행 계약)
        self.declare_parameter("abort_recheck", True)  # E2 제거 실험: False면 출발 후 확정선 전 재검사 없이 카메라 RED만 취소
        self.declare_parameter("permit_confirm", 2)   # fusion·spat_only: 서로 다른 프레임 허가 연속 횟수 (실행 계약)
        self.declare_parameter("block_flashing", True)   # 점멸 녹색이면 P 거짓 (실행 계약)
        self.declare_parameter("yield_source", "det")        # det | hazard | none (횡단 중 양보 입력, 모든 방법 공통)
        self.declare_parameter("yield_topic", "/infra/det/hazard")
        # M4도 다른 방법처럼 로봇 카메라 GREEN green_hold_s 확인 후 출발 (실행 계약 공통, 2026-11-06)
        self.declare_parameter("vlm_camera_check", True)
        self.declare_parameter("yield_distance_m", 4.5)     # 로봇 기준점 앞쪽 거리 (로봇 앞 0.65 + 차량 반폭 + 여유). 3.5 -> 4.5 (2026-10-29)
        # 충돌 지점(conflict_x)까지 이보다 가까우면 서지 않고 빠져나감 (로봇 앞 0.65 + 차량 반폭 0.95 + 여유 0.4)
        self.declare_parameter("yield_min_ahead_m", 2.0)
        self.declare_parameter("yield_lateral_m", 2.5)     # 차량이 옆 차로(약 3 m)를 지날 때는 양보하지 않음
        self.declare_parameter("intersection_map", "")
        self.declare_parameter("crosswalk_id", "CW_N")
        # 진입 기준선 = 횡단보도 시작 - 로봇 앞 길이 - 이 여유. 0.6 m/s에서 진입 전 취소 후 제동 거리(감속 1.0 m/s^2,
        # 지연 포함 약 0.3 m)만큼 앞당김 (2026-10-29: 0.08이면 멈춘 로봇 앞부분이 횡단보도 안으로 9 cm 들어감)
        self.declare_parameter("commit_margin_m", 0.5)   # 0.8 m/s 제동 거리(약 0.32 m) + 지연. 0.6 m/s에서는 0.35
        self.declare_parameter("clear_margin_m", 0.09)
        # ---- v5 (2026-11-28, 심사 반영) ----
        # M0p: vision_naive에도 서로 다른 영상(검출 image_stamp) 허가 permit_confirm회 확인을 적용 (SPaT 조건은 없음)
        self.declare_parameter("naive_permit_confirm", False)
        # SPaT 오차 주입 (판단 노드가 받는 방송만 바꿈. 시뮬레이터 신호·로봇 카메라·채점(recorder의 /infra/spat)은 실제 신호 그대로):
        #  spat_remaining_bias_s: 녹색일 때 방송 잔여시간에 더하는 값 (e1: +3 낙관 편향, e2: +4). 녹색이 실제로 끝난 뒤에도 믿음
        #    (실제 종료 + bias)까지는 GREEN으로 믿는다 ("실제 녹색이 방송보다 bias만큼 일찍 종료")
        #  spat_flashing_from_biased: 점멸 플래그를 편향된 잔여시간(<= spat_flash_s)으로 다시 계산 (e2). False면 실제 플래그(e1)
        #  spat_bias_until_go_plus_s: >= 0이면 편향을 첫 출발 허가(GO) + 이 초까지만 적용하고 그 뒤 방송이 실제값으로 교정됨 (e3:
        #    출발 뒤 하향 교정 — 확정선 전 재검사가 잡는지 보는 용도). < 0이면 항상 적용
        self.declare_parameter("spat_remaining_bias_s", 0.0)
        self.declare_parameter("spat_flashing_from_biased", False)
        self.declare_parameter("spat_flash_s", 6.0)
        self.declare_parameter("spat_bias_until_go_plus_s", -1.0)
        self.green_end_belief = None      # 편향 주입 시 믿는 녹색 종료 시각 (ROS)
        self.first_goal_sent_at = None
        self.last_veto_hazard = None
        self.load_intersection_map()

        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(String, "/crossing_signal/state", self.on_camera, 10)
        self.create_subscription(String, "/infra/spat", self.on_spat, 10)
        self.hazard = None            # (msg dict, 수신 시각)
        self.yield_info = None        # 횡단 중 양보용 검출 정보 (msg dict, 수신 시각)
        self.vlm = None               # 최신 VLM 판단 + Shield 평가 dict
        self.pub_vlm_log = self.create_publisher(String, "/crossing_manager/vlm_log", 10)
        self.vlm_go_streak = 0
        self.vlm_go_stamp = None      # 마지막으로 센 VLM GO의 근거 영상 시각 (같은 영상 GO는 두 번 세지 않음)
        self.permits = []             # fusion·spat_only: 연속 허가의 근거 프레임 식별자
        self.spat_seq = 0             # SPaT 메시지 수신 번호 (N의 허가 프레임)
        self.hazard_seq = 0           # 위험 정보 메시지 수신 번호 (영상 시각이 없는 정답 위험 정보의 허가 프레임)
        self.create_subscription(String, self.get_parameter("vlm_topic").value, self.on_vlm, 10)
        if self.get_parameter("hazard_source").value != "none":
            self.create_subscription(String, self.get_parameter("hazard_topic").value, self.on_hazard, 10)
        if self.get_parameter("yield_source").value == "det":
            self.create_subscription(String, self.get_parameter("yield_topic").value, self.on_yield_info, 10)
        self.veto = None              # H: VLM 거부권 보고 (msg dict, 수신 시각)
        if self.get_parameter("veto_topic").value:
            self.create_subscription(String, self.get_parameter("veto_topic").value, self.on_veto, 10)
        self.pub_status = self.create_publisher(String, "/crossing_manager/status", 10)
        # 판단 사건 기록 (2026-11-09): LOG_DIR/events.jsonl에 contract(시작 시 파라미터 전부), decision_tick(매 판단 틱의
        # 계약 요소별 상태), event(상태 전이). 평가 지표를 나중에 바꿔도 Isaac 재실행 없이 다시 계산하기 위한 원본.
        # trial_recorder도 같은 파일에 gt_tick을 쓴다 (줄 단위 append라 섞여도 됨)
        self.events = None
        log_dir = os.environ.get("LOG_DIR")
        if log_dir and os.path.isdir(log_dir):
            self.events = open(os.path.join(log_dir, "events.jsonl"), "a", buffering=1)
            self.log_event({"type": "contract", "node": "crossing_manager",
                            "params": {k: p.value for k, p in self.get_parameters_by_prefix("").items()}})
        self.tick_go = None
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.2, self.tick)
        self.create_timer(0.05, self.clearing_tick)

        self.state = "WAIT"
        self.cam = "UNKNOWN"
        self.cam_green_since = None   # 카메라가 GREEN이 된 시각
        self.cam_onset_seen = False   # 그 GREEN이 RED->GREEN 전환을 직접 본 것인지
        self.spat = None              # (state, remaining, 수신 시각, 점멸)
        self.goal_handle = None
        self.goal_kind = None         # "stop_line" | "goal"
        self.last_reason = None
        self.goal_sent_at = None
        self.cleared = False          # 빨리 건너기를 이미 했는지
        self.yield_since = None
        self.speed_est = 0.0
        self.last_x = None
        self.last_valid_x = None      # 위치가 끊겼을 때 진입 전인지 판단용
        self.clear_started_at = None
        self.red_exposure_s = 0.0     # 빨간불(SPaT 기준) 동안 로봇 몸체가 횡단보도 위에 있던 시간
        self.last_tick_t = None
        self.ready_logged = False     # READY 한 번만 기록 (실행기가 이 줄을 보고 공통 시계를 시작)
        self.get_logger().info(
            f"WAIT (decision={self.get_parameter('decision_mode').value}, "
            f"start={self.get_parameter('start_mode').value})")

    def load_intersection_map(self):
        """의미 지도가 있으면 횡단보도 관련 파라미터를 지도 값으로 덮어쓴다."""
        path = self.get_parameter("intersection_map").value
        if not path:
            self.get_logger().info("의미 지도 없음: 파라미터 기본값 사용")
            return
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            m = yaml.safe_load(f)
        cw = m["crosswalks"][self.get_parameter("crosswalk_id").value]
        x0, x1 = cw["x_range"]
        front, rear = self.get_parameter("robot_extent").value
        derived = {
            "crosswalk_x": [float(x0), float(x1)],
            "stop_line": [float(v) for v in cw["approach"]["stop_pose"]],
            "goal": [float(v) for v in cw["exit"]["goal_pose"]],
            "spat_signal": cw["signal"],
            "commit_x": x0 - front - self.get_parameter("commit_margin_m").value,
            "clear_x": x1 + rear + self.get_parameter("clear_margin_m").value,
        }
        self.set_parameters([rclpy.parameter.Parameter(k, value=v) for k, v in derived.items()])
        self.get_logger().info(
            f"의미 지도 {path} ({cw['signal']}): 횡단보도 x[{x0}, {x1}], "
            f"진입 기준선 {derived['commit_x']:.2f}, 이탈 {derived['clear_x']:.2f}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log_event(self, d):
        if self.events is None:
            return
        try:
            self.events.write(json.dumps({"t": round(self.now_s(), 3), **d}, ensure_ascii=False) + "\n")
        except (TypeError, ValueError) as e:   # 기록 실패가 판단을 막지 않게
            self.get_logger().warn(f"events.jsonl 기록 실패: {e}", throttle_duration_sec=10.0)

    def log_decision_tick(self, x, reason):
        """매 판단 틱의 계약 요소별 상태. 순수 조회만 쓴다 (confirmed_go는 허가 목록을 바꾸므로 다시 부르지 않음)."""
        if self.events is None:
            return
        p_ok, p_why = self.signal_permission(x) if self.get_parameter("decision_mode").value \
            not in ("vision_only", "vision_naive") else (None, None)
        h = self.hazard_now()
        raw = self.hazard[0] if self.hazard is not None else None
        img = raw.get("image_stamp_s") if raw else None
        veto = self.veto[0] if self.veto is not None else None
        rec = {"type": "decision_tick", "state": self.state, "x": None if x is None else round(x, 3),
               "cam": self.cam, "cam_green_held_s": self.cam_green_held(),
               "P": p_ok, "P_reason": p_why, "tau_s": None if x is None else round(self.required_time(x), 2),
               "spat": self.spat_now(),
               "hazard_source": self.get_parameter("hazard_source").value,
               "hazard_fresh": h is not None, "hazard_conflict": None if h is None else bool(h.get("crosswalk_conflict")),
               "hazard_image_age_s": None if img is None else round(self.now_s() - img, 3),
               "hazard_image_stamps": raw.get("image_stamps") if raw else None,
               "hazard_reason": self.crosswalk_hazard_reason(),
               "permits": len(self.permits), "confirmed_frames": None if h is None else h.get("confirmed_frames"),
               "veto_hazard": veto.get("vlm_hazard") if veto else None,
               "veto_image_age_s": None if not veto or veto.get("image_stamp_s") is None
               else round(self.now_s() - veto["image_stamp_s"], 3),
               "go": self.tick_go, "reason": reason}
        if self.get_parameter("decision_mode").value == "vlm" and self.vlm is not None:
            rec["vlm"] = {k: self.vlm.get(k) for k in ("final", "seq", "image_stamp_s", "received_s")}
            rec["vlm_go_streak"] = self.vlm_go_streak
        self.log_event(rec)

    def set_state(self, state, why):
        self.get_logger().info(f"{self.state} -> {state}: {why}")
        self.log_event({"type": "event", "from": self.state, "to": state, "why": why,
                        "x": None if self.last_valid_x is None else round(self.last_valid_x, 3)})
        self.state = state

    def robot_pose(self):
        """(x, y, yaw) map 기준, 없으면 None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter("map_frame").value, self.get_parameter("base_frame").value, Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def robot_x(self):
        pose = self.robot_pose()
        return pose[0] if pose is not None else None

    def on_crosswalk(self, x):
        x0, x1 = self.get_parameter("crosswalk_x").value
        front, rear = self.get_parameter("robot_extent").value
        return x is not None and x + front > x0 and x - rear < x1

    def on_camera(self, msg):
        if msg.data == "GREEN" and self.cam != "GREEN":
            self.cam_green_since = self.now_s()
            self.cam_onset_seen = self.cam == "RED"
        elif msg.data != "GREEN":
            self.cam_green_since = None
            self.cam_onset_seen = False
        self.cam = msg.data

    def spat_bias_active(self):
        bias = float(self.get_parameter("spat_remaining_bias_s").value)
        if bias == 0.0:
            return 0.0
        until = float(self.get_parameter("spat_bias_until_go_plus_s").value)
        if until >= 0.0 and self.first_goal_sent_at is not None and self.now_s() >= self.first_goal_sent_at + until:
            return 0.0   # e3: 출발 뒤 방송이 실제값으로 교정됨
        return bias

    def on_spat(self, msg):
        sig = json.loads(msg.data)["signals"].get(self.get_parameter("spat_signal").value)
        if sig is not None:
            state, remaining, flashing = sig["state"], float(sig["remaining"]), bool(sig.get("flashing", False))
            bias = self.spat_bias_active()
            if bias != 0.0:   # v5 SPaT 오차 주입 (방송만 바꿈)
                now = self.now_s()
                flash_s = float(self.get_parameter("spat_flash_s").value)
                if state == "GREEN":
                    remaining += bias
                    self.green_end_belief = now + remaining
                elif self.green_end_belief is not None and now < self.green_end_belief:
                    # 실제 녹색은 끝났지만 편향된 방송은 아직 녹색이라고 믿음
                    state, remaining = "GREEN", self.green_end_belief - now
                    flashing = remaining <= flash_s
                else:
                    self.green_end_belief = None
                if state == "GREEN" and self.get_parameter("spat_flashing_from_biased").value:
                    flashing = remaining <= flash_s
            else:
                self.green_end_belief = None
            self.spat = (state, remaining, self.now_s(), flashing)
            self.spat_seq += 1

    def required_time(self, x):
        """tau(x) = 남은 횡단 거리 / nominal_speed_mps + safety_margin_s (실행 계약, VLM context와 같은 값)."""
        return max(0.0, self.get_parameter("clear_x").value - x) / self.get_parameter("nominal_speed_mps").value \
            + self.get_parameter("safety_margin_s").value

    def signal_permission(self, x):
        """실행 계약 신호 조건 P(t) = 녹색 AND 점멸 아님 AND R >= tau(x). (P, 사유).
        SPaT가 끊겼거나 로봇 위치를 모르면 거짓."""
        spat = self.spat_now()
        if spat is None:
            return False, "SPaT 없음/끊김"
        state, remaining, flashing = spat
        if state != "GREEN":
            return False, f"SPaT {state} (녹색까지 {remaining:.0f}s)"
        if flashing and self.get_parameter("block_flashing").value:
            return False, f"SPaT GREEN 점멸 (남은 {remaining:.1f}s)"
        if x is None:
            return False, "로봇 위치 없음"
        need = self.required_time(x)
        if remaining < need:
            return False, f"SPaT GREEN 남은 {remaining:.1f}s < 필요 {need:.1f}s"
        return True, f"SPaT GREEN 남은 {remaining:.1f}s >= 필요 {need:.1f}s"

    def shield_check(self, x):
        """VLM과 독립적인 안전 재검사. (통과 여부, 사유 목록)"""
        ok, why = self.signal_permission(x)
        return ok, ([] if ok else [why])

    def on_vlm(self, msg):
        d = json.loads(msg.data)
        x = self.robot_x()
        img_stamp = d.get("timing", {}).get("image_stamp_s")
        age = self.now_s() - (img_stamp or 0.0)
        ok, reasons = self.shield_check(x)
        vlm_dec = d.get("decision")
        if not self.get_parameter("shield_enabled").value:
            final = "GO" if vlm_dec == "GO" else "WAIT"
            shield = "OFF"
        else:
            final = "GO" if (vlm_dec == "GO" and ok) else "WAIT"
            shield = "OK" if ok else "BLOCK"
        if age > self.get_parameter("vlm_max_age_s").value:
            final, shield = "WAIT", shield + "+STALE"
        # 입력 v2: 자기모순 GO(진로를 지날 차량·시야 막힘·시간 부족을 스스로 보고하고 GO) 차단
        consistency = d.get("consistency")
        if final == "GO" and consistency:
            final = "WAIT"
        # GO는 서로 다른 영상에 대해 연속 vlm_go_confirm번일 때만 확정 (실행 계약 허가 2회), WAIT는 즉시.
        # 같은 영상 시각의 GO(영상이 멈춘 경우 등)는 두 번 세지 않는다
        if final != "GO":
            self.vlm_go_streak, self.vlm_go_stamp = 0, None
        elif img_stamp is not None and img_stamp != self.vlm_go_stamp:
            self.vlm_go_streak, self.vlm_go_stamp = self.vlm_go_streak + 1, img_stamp
        confirmed = final == "GO" and self.vlm_go_streak >= self.get_parameter("vlm_go_confirm").value
        self.vlm = {"seq": d.get("seq"), "vlm_decision": vlm_dec, "final": "GO" if confirmed else "WAIT",
                    "final_unconfirmed": final, "go_streak": self.vlm_go_streak, "consistency": consistency,
                    "shield": shield, "image_stamp_s": img_stamp,
                    "shield_reasons": reasons, "image_age_s": round(age, 2), "received_s": self.now_s(),
                    "include_spat": d.get("include_spat"), "reasoning": d.get("reasoning"),
                    "risk_factors": d.get("risk_factors"), "latency_wall_s": d.get("timing", {}).get("latency_wall_s")}
        log = dict(self.vlm, robot_x=None if x is None else round(x, 2), state=self.state,
                   spat=self.spat_now())
        self.pub_vlm_log.publish(String(data=json.dumps(log, ensure_ascii=False)))
        if self.get_parameter("decision_mode").value == "vlm":
            self.get_logger().info(
                f"[VLM] seq={d.get('seq')} vlm={vlm_dec} consistency={consistency or 'ok'} shield={shield} "
                f"final={self.vlm['final']} (GO {self.vlm_go_streak}회 연속) "
                f"x={log['robot_x']} spat={log['spat']} age={age:.1f}s "
                f"reasons={reasons} | {str(d.get('reasoning'))[:120]}")

    def vlm_go(self):
        """decision_mode vlm: (GO 여부, 근거). 최신 VLM 판단의 최종(Shield 후) 결과."""
        v = self.vlm
        if v is None:
            return False, "VLM 판단 없음"
        # 신선도 (실행 계약): 근거 영상이 vlm_max_age_s보다 오래된 GO는 쓰지 않음 (예전: 수신 후 +5 s까지 재사용)
        age = self.now_s() - (v["image_stamp_s"] or 0.0)
        if age > self.get_parameter("vlm_max_age_s").value:
            return False, f"VLM 판단 근거 영상 {age:.1f}s 지남 (seq {v['seq']})"
        if v["final"] == "GO" and self.vlm_go_streak >= self.get_parameter("vlm_go_confirm").value:
            # P는 지금 위치·지금 SPaT로 다시 계산 (VLM 응답 시점 Shield 결과를 그대로 쓰지 않음)
            ok, why = self.signal_permission(self.robot_x())
            if self.get_parameter("shield_enabled").value and not ok:
                return False, f"VLM GO, 지금 {why} -> WAIT"
            if self.get_parameter("vlm_camera_check").value:
                held = self.cam_green_held()
                if held is None:
                    return False, f"VLM GO, 카메라 {self.cam} 불일치"
                if held < self.get_parameter("green_hold_s").value:
                    return False, f"VLM GO, 카메라 GREEN 확인 중 ({held:.1f}s)"
            return True, f"VLM GO (seq {v['seq']}, Shield {v['shield']}, {why})"
        if v["final"] == "GO":
            return False, f"VLM GO, 취소 후 허가 다시 세는 중 ({self.vlm_go_streak}회)"
        why = v["shield_reasons"] if v["vlm_decision"] == "GO" else v["reasoning"]
        return False, f"VLM {v['vlm_decision']} -> 최종 WAIT (Shield {v['shield']}): {str(why)[:80]}"

    def on_hazard(self, msg):
        self.hazard = (json.loads(msg.data), self.now_s())
        self.hazard_seq += 1

    def on_veto(self, msg):
        v = json.loads(msg.data)
        self.veto = (v, self.now_s())
        hz = v.get("vlm_hazard")
        if hz != self.last_veto_hazard:   # v5 C7: 의미 채널 차단/해제 사건 기록
            self.log_event({"type": "veto_event", "from": self.last_veto_hazard, "to": hz, "raw_hazard": v.get("raw_hazard"),
                            "state": v.get("state"), "image_stamp_s": v.get("image_stamp_s"), "publish_s": v.get("publish_s"),
                            "clear_streak": v.get("clear_streak"), "blocked": v.get("blocked"), "seq": v.get("seq"),
                            "manager_state": self.state})
            self.last_veto_hazard = hz

    def veto_reason(self):
        """H: 신선한 VLM HAZARD 보고면 사유, 아니면 None.
        veto_required (M5 v2, 2026-11-15): 거부권 보고가 아직 없거나 오래됐으면 허용하지 않음(닫힘 기본). U 본실험에서 첫 상태 보고가
        오기 전에 GO가 나가 진입선 앞에서 멈춘 경우(UU1_closed M5 rep5)를 막는다. 기본 False라 M4·U v1 결과와 같은 규칙 유지."""
        required = self.get_parameter("veto_required").value
        max_age = self.get_parameter("veto_max_image_age_s").value
        if self.veto is None:
            return "장면 상태 채널 보고 없음" if required else None
        v, _ = self.veto
        img = v.get("image_stamp_s")
        if img is None or self.now_s() - img > max_age:
            return f"장면 상태 채널 오래됨 ({'없음' if img is None else f'{self.now_s() - img:.1f}s'})" if required else None
        if v.get("vlm_hazard") != "HAZARD":
            return None
        return f"VLM 거부권: {str(v.get('reason'))[:80]}"

    def on_yield_info(self, msg):
        self.yield_info = (json.loads(msg.data), self.now_s())

    def yield_now(self):
        """횡단 중 양보에 쓰는 최신 차량 정보 dict, 끊겼거나 안 쓰면 None (끊기면 양보 판단 없이 Nav2 LiDAR만)."""
        src = self.get_parameter("yield_source").value
        if src == "hazard":
            return self.hazard_now()
        if src != "det" or self.yield_info is None:
            return None
        h, stamp = self.yield_info
        if self.now_s() - stamp > self.get_parameter("hazard_timeout_s").value:
            return None
        img = h.get("image_stamp_s")
        if img is not None and self.now_s() - img > self.get_parameter("yield_max_image_age_s").value:
            return None
        return h

    def hazard_now(self):
        """최신 위험 정보 dict, 끊겼거나 안 쓰면 None."""
        if self.get_parameter("hazard_source").value == "none" or self.hazard is None:
            return None
        h, stamp = self.hazard
        if self.now_s() - stamp > self.get_parameter("hazard_timeout_s").value:
            return None
        # 신선도는 최신 근거 영상 기준. 실행 계약 "서로 다른 영상 2회, 각 3 s 이내"의 '각'은 허가가 난 시점의 나이다:
        # 검출기(M1/M2)는 틱마다 여기서, VLM 인식기(M3)는 묶인 두 응답 각각을 응답 시점에 max_image_age_s로 본다
        # (image_ages_at_response). 2026-11-09에 묶인 영상 중 오래된 쪽을 지금 시각으로 재봤더니 응답 간격이 더해져
        # M3가 구조적으로 출발 못 했음 (25/25 대기) -> 되돌림
        img = h.get("image_stamp_s")
        if img is not None and self.now_s() - img > self.get_parameter("hazard_max_image_age_s").value:
            return None
        return h

    def crosswalk_hazard_reason(self):
        if self.get_parameter("hazard_source").value == "none":
            return None
        h = self.hazard_now()
        if h is None:
            if self.hazard is None:
                return "위험 정보 없음"
            img = self.hazard[0].get("image_stamp_s")
            age = f", 영상 나이 {self.now_s() - img:.1f}s" if img is not None else ""
            return f"위험 정보 끊김/오래됨{age}"
        if not h.get("crosswalk_conflict"):
            return self.veto_reason()
        if h.get("reason"):
            return h["reason"]
        if h.get("semantic_closed"):   # 정답 위험 정보: 폐쇄 표지 (U 계열, 2026-11-14)
            return "정답: 횡단보도 폐쇄 표지"
        if h.get("path_blocked"):   # 정답 위험 정보의 정지 장애물 막힘 (S 계열)
            return f"통로 막힘 (최대 틈 {h.get('max_gap_m')} m)"
        vs = h.get("vehicles") or []
        # 여러 대(S3/S4)면 위험 표시된 차량, 없으면 첫 차량 (S2 메시지는 conflict 필드 없음)
        v = next((c for c in vs if c.get("conflict")), vs[0] if vs else {})
        where = "횡단보도 안" if v.get("in_crosswalk") else f"{v.get('eta_crosswalk_s')}s 후 진입"
        return f"차량 {v.get('id', '?')} {where}"

    def vehicle_ahead(self, pose):
        """횡단 중 진행 방향 앞에 있는 차량 (id, 앞쪽 거리) 또는 None."""
        h = self.yield_now()
        if h is None or pose is None:
            return None
        x, y, _ = pose
        for v in h.get("vehicles", []):
            ahead, lateral = v["x"] - x, abs(v["y"] - y)
            if 0.0 <= ahead <= self.get_parameter("yield_distance_m").value \
                    and lateral <= self.get_parameter("yield_lateral_m").value:
                return v["id"], ahead
            # 위험 차량(횡단보도 진입 중이거나 곧 진입)의 경로가 로봇 진행선을 가로지르는 지점(conflict_x)이 아직
            # 앞에 있으면 옆·뒤에서 오더라도 그 앞에서 양보. 2026-10-29 S4 RTE_B: 로봇이 빨라져 진입 기준선을 먼저 넘은
            # 뒤, 로봇 뒤쪽(동쪽)에서 와서 꺾어 들어오는 우회전 차량과 충돌 (차량 중심 x만 봐서 놓침). 이미 그 차로에
            # 거의 들어섰으면(yield_min_ahead_m 미만) 서지 않고 빠져나간다 (차량 진로 한가운데 정지가 가장 위험).
            # 양보 정지 중인 차량은 conflict가 아님.
            cx = v.get("conflict_x")
            if v.get("conflict") and cx is not None and \
                    self.get_parameter("yield_min_ahead_m").value <= cx - x <= self.get_parameter("yield_distance_m").value:
                return v["id"], cx - x
        return None

    def spat_now(self):
        """(state, 지금 기준 남은 시간, 점멸) 또는 SPaT가 끊겼으면 None."""
        if self.spat is None:
            return None
        state, remaining, stamp, flashing = self.spat
        age = self.now_s() - stamp
        if age > self.get_parameter("spat_timeout_s").value:
            return None
        return state, remaining - age, flashing

    def cam_green_held(self):
        if self.cam != "GREEN" or self.cam_green_since is None:
            return None
        return self.now_s() - self.cam_green_since

    def go_decision(self):
        """(GO 여부, 근거)"""
        mode = self.get_parameter("decision_mode").value
        if mode == "vlm":
            return self.vlm_go()
        hz = self.crosswalk_hazard_reason()
        if hz is not None:
            return False, f"위험: {hz}"
        if mode == "vision_naive":
            held = self.cam_green_held()
            if held is None:
                return False, f"[naive] 카메라 {self.cam}"
            if held < self.get_parameter("green_hold_s").value:
                return False, f"[naive] 카메라 GREEN 확인 중 ({held:.1f}s)"
            spat = self.spat_now()
            note = f", 참고: SPaT 남은 {spat[1]:.1f}s" if spat is not None and spat[0] == "GREEN" else ""
            return True, f"[naive] 카메라 GREEN {held:.1f}s{note}"
        if mode != "vision_only":
            # 실행 계약 P: 필요 시간은 지금 위치에서 다시 계산 (Shield와 같은 계산). SPaT가 없거나 끊겼거나 위치를
            # 모르면 GO 없음 (예전에는 SPaT가 끊기면 카메라 단독 규칙으로 대체했고, 위치를 모르면 crossing_time_s 사용).
            # 2026-10-29: 고정 18.5 s로는 진입 전 대기 위치(1.2 m 앞)에서도 출발 위치만큼 시간을
            # 요구해, 보행자 녹색 25 s에서 출발 가능 구간이 1.5 s뿐이라 카메라 확인(1 s) 뒤 매 주기 놓침 (S3)
            ok, why = self.signal_permission(self.robot_x())
            if not ok:
                return False, why
            if mode == "spat_only":
                return True, why
            held = self.cam_green_held()
            if held is None:
                return False, f"{why}, 카메라 {self.cam} 불일치"
            if held < self.get_parameter("green_hold_s").value:
                return False, f"SPaT GREEN, 카메라 GREEN 확인 중 ({held:.1f}s)"
            return True, f"{why} + 카메라 GREEN {held:.1f}s"

        held = self.cam_green_held()
        if held is None:
            return False, f"카메라 {self.cam}"
        if not self.cam_onset_seen:
            return False, f"녹색 시작을 못 봐서 남은 시간 모름, 다음 주기 대기"
        if held > self.get_parameter("max_green_age_s").value:
            return False, f"녹색 시작 후 {held:.0f}s 경과, 다음 주기 대기"
        if held < self.get_parameter("green_hold_s").value:
            return False, f"카메라 GREEN 확인 중 ({held:.1f}s)"
        return True, f"녹색 시작 후 {held:.1f}s"

    def permit_frame(self):
        """허가의 근거 프레임 식별자 (같은 결과를 두 번 세지 않게). 위험 정보를 쓰면 그 근거 영상 시각(없으면 수신
        번호, 정답 위험 정보), 안 쓰면(N) SPaT 메시지 수신 번호."""
        h = self.hazard_now()
        if h is not None:
            img = h.get("image_stamp_s")
            return ("hazard", img if img is not None else self.hazard_seq)
        return ("spat", self.spat_seq)

    def confirmed_go(self):
        """(GO 여부, 근거). fusion·spat_only는 서로 다른 프레임 허가가 연속 permit_confirm번일 때만 GO (실행 계약).
        vlm은 on_vlm에서 영상별로 세고, 카메라 단독 비교 기준(vision_*)은 세지 않음."""
        go, reason = self.go_decision()
        mode = self.get_parameter("decision_mode").value
        if mode not in ("fusion", "spat_only") and not (mode == "vision_naive" and self.get_parameter("naive_permit_confirm").value):
            return go, reason
        if not go:
            self.permits = []
            return False, reason
        key = self.permit_frame()
        if not self.permits or self.permits[-1] != key:
            self.permits.append(key)
        need = self.get_parameter("permit_confirm").value
        h = self.hazard_now()
        # M6: 인식 노드가 서로 다른 영상 CLEAR 2회를 묶어 낸 위험 없음 (그 메시지 하나가 허가 2회)
        n = max(len(self.permits), int(h.get("confirmed_frames", 0)) if h is not None else 0)
        if n < need:
            return False, f"{reason} [허가 {n}/{need}회, 다음 프레임 대기]"
        return True, f"{reason} [허가 {n}회]"

    def abort_reason(self, x):
        """횡단보도 진입 전이면 취소 사유, 아니면 None. 실행 계약 재검증: P(SPaT 끊김·점멸·남은 시간 R >= tau(x)),
        로봇 위치, 인식 신선도."""
        commit_x = self.get_parameter("commit_x").value
        if x is None:
            # 위치가 끊김: 마지막 위치가 진입 전이면 취소 (진입 후면 계속 건넘)
            if self.last_valid_x is not None and self.last_valid_x < commit_x:
                return f"진입 전(x={self.last_valid_x:.2f}) 로봇 위치 없음"
            return None
        if x >= commit_x:
            return None
        mode = self.get_parameter("decision_mode").value
        if self.cam == "RED":
            return f"진입 전(x={x:.2f}) 카메라 RED"
        if not self.get_parameter("abort_recheck").value:
            return None
        hz = self.crosswalk_hazard_reason()
        if hz is not None:
            return f"진입 전(x={x:.2f}) {hz}"
        if mode == "vlm" and self.vlm is not None:
            if self.vlm["final"] == "WAIT" and self.vlm["received_s"] > self.goal_sent_at:
                return f"진입 전(x={x:.2f}) VLM 최종 WAIT (seq {self.vlm['seq']})"
            age = self.now_s() - (self.vlm["image_stamp_s"] or 0.0)
            if age > self.get_parameter("vlm_max_age_s").value:
                return f"진입 전(x={x:.2f}) VLM 판단 근거 영상 {age:.1f}s 지남"
        if mode not in ("vision_only", "vision_naive"):
            ok, why = self.signal_permission(x)
            if not ok:
                return f"진입 전(x={x:.2f}) {why}"
        return None

    def clear_reason(self, x):
        """진입 후 빨리 건너야 하면 사유, 아니면 None."""
        if not self.get_parameter("clear_on_red").value or self.cleared or x is None:
            return None
        if x < self.get_parameter("commit_x").value or x >= self.get_parameter("clear_x").value:
            return None
        if self.cam == "RED":
            return f"진입 후(x={x:.2f}) 카메라 RED"
        if self.get_parameter("decision_mode").value in ("vision_only", "vision_naive"):
            return None
        spat = self.spat_now()
        if spat is None:
            return None
        if spat[0] != "GREEN":
            return f"진입 후(x={x:.2f}) SPaT {spat[0]}"
        v = max(self.speed_est, self.get_parameter("min_speed_est").value)
        need = (self.get_parameter("clear_x").value - x) / v + self.get_parameter("clear_margin_s").value
        if spat[1] < need:
            return (f"진입 후(x={x:.2f}) SPaT 남은 {spat[1]:.1f}s < 현재 {v:.2f} m/s로 필요 {need:.1f}s (예측)")
        return None

    def clearing_tick(self):
        if self.state == "YIELD":
            self.pub_cmd.publish(Twist())  # 차량이 지나갈 때까지 정지 유지

    def tick(self):
        x = self.robot_x()
        now = self.now_s()
        # 현재 속도 추정 (map x 방향, 지수 평균)
        if x is not None and self.last_x is not None and self.last_tick_t is not None and now > self.last_tick_t:
            inst = (x - self.last_x) / (now - self.last_tick_t)
            self.speed_est = 0.7 * self.speed_est + 0.3 * max(0.0, inst)
        self.last_x = x
        if x is not None:
            self.last_valid_x = x
        if self.last_tick_t is not None and self.on_crosswalk(x):
            spat = self.spat_now()
            red = spat[0] != "GREEN" if spat is not None else self.cam == "RED"
            if red:
                self.red_exposure_s += now - self.last_tick_t
        self.last_tick_t = now
        if not self.ready_logged:
            missing = self.not_ready(x)
            if not missing:
                self.ready_logged = True
                self.get_logger().info("READY: Nav2, 위치, 판단 입력 수신")
            else:
                self.get_logger().info(f"준비 대기: {', '.join(missing)}", throttle_duration_sec=10.0)
        reason = ""
        self.tick_go = None
        if self.state in ("WAIT", "APPROACH", "HOLD"):
            go, reason = self.confirmed_go()
            self.tick_go = bool(go)
            if go:
                self.send_goal("goal", "CROSSING", f"GO ({reason})")
            elif self.state == "WAIT" and self.get_parameter("start_mode").value == "goal_first":
                self.send_goal("stop_line", "APPROACH", f"WAIT 조건 ({reason})")
        elif self.state == "YIELD":
            ahead = self.vehicle_ahead(self.robot_pose())
            if ahead is None:
                took = self.now_s() - self.yield_since
                self.send_goal("goal", "CROSSING", f"앞 차량 통과 ({took:.1f}s 양보) -> 횡단 재개")
            else:
                reason = f"양보 중: 차량 {ahead[0]} 앞 {ahead[1]:.1f} m"
        elif self.state in ("CROSSING", "CLEARING") and self.goal_handle is not None \
                and x is not None and x >= self.get_parameter("commit_x").value \
                and self.vehicle_ahead(self.robot_pose()) is not None:
            vid, dist = self.vehicle_ahead(self.robot_pose())
            self.get_logger().warn(f"횡단 중(x={x:.2f}) 앞 {dist:.1f} m에 차량 {vid} -> 정지 양보")
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
            self.pub_cmd.publish(Twist())
            self.yield_since = self.now_s()
            self.set_state("YIELD", f"앞 {dist:.1f} m 차량 {vid}")
        elif self.state == "CROSSING" and self.goal_handle is not None:
            why = self.abort_reason(x)
            if why is not None:
                self.get_logger().warn(f"{why} -> 횡단 취소")
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                # 취소 후에는 허가 2회를 처음부터 다시 센다 (실행 계약)
                self.permits, self.vlm_go_streak, self.vlm_go_stamp = [], 0, None
                self.set_state("HOLD", why)
            else:
                why = self.clear_reason(x)
                if why is not None:
                    # Nav2 목표는 유지 (멈추거나 되돌아가지 않고 계속 건넘)
                    self.get_logger().warn(f"{why} -> 정지 없이 계속 건넘 (Nav2 유지)")
                    self.cleared = True
                    self.clear_started_at = self.now_s()
                    self.set_state("CLEARING", why)

        if reason and reason != self.last_reason:
            self.get_logger().info(f"[{self.state}] {reason}", throttle_duration_sec=2.0)
            self.last_reason = reason
        x_s = f"{x:.2f}" if x is not None else "?"
        self.pub_status.publish(String(data=f"{self.state} cam={self.cam} x={x_s} {reason}".strip()))
        if self.ready_logged and self.state not in ("DONE",):
            self.log_decision_tick(x, reason)

    def not_ready(self, x):
        """판단에 필요한 입력 중 아직 없는 것 (공통 시계 시작 전 모든 방법이 같은 준비 상태가 되도록)."""
        missing = []
        if not self.nav.server_is_ready():
            missing.append("nav2")
        if x is None:
            missing.append("pose")
        mode = self.get_parameter("decision_mode").value
        # 받은 적만 있고 오래된 SPaT(시뮬 시계가 늦게 들어온 경우 등)는 준비로 보지 않음
        if mode not in ("vision_only", "vision_naive") and self.spat_now() is None:
            missing.append("spat")
        cam_used = mode != "spat_only" and (mode != "vlm" or self.get_parameter("vlm_camera_check").value)
        if cam_used and self.cam == "UNKNOWN":  # 로봇 카메라 신호 인식을 쓰는 방법
            missing.append("camera")
        if self.get_parameter("yield_source").value == "det" and self.yield_info is None:
            missing.append("yield")
        if self.get_parameter("hazard_source").value != "none" and self.hazard is None:
            missing.append("hazard")
        if mode == "vlm" and self.vlm is None:
            missing.append("vlm")
        return missing

    def send_goal(self, kind, next_state, reason):
        """kind="stop_line"|"goal". 진행 중인 목표가 있으면 Nav2가 새 목표로 교체(preempt)한다."""
        if not self.nav.server_is_ready():
            self.get_logger().warn("navigate_to_pose 서버 대기 중", throttle_duration_sec=5.0)
            return
        gx, gy, gyaw = self.get_parameter(kind).value
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.get_parameter("map_frame").value
        goal.pose.pose.position.x = float(gx)
        goal.pose.pose.position.y = float(gy)
        goal.pose.pose.orientation.z = math.sin(gyaw / 2)
        goal.pose.pose.orientation.w = math.cos(gyaw / 2)
        self.goal_sent_at = self.now_s()
        if kind == "goal" and self.first_goal_sent_at is None:
            self.first_goal_sent_at = self.goal_sent_at
        self.goal_kind = kind
        self.goal_handle = None
        name = "정지선" if kind == "stop_line" else "횡단 목표"
        self.set_state(next_state, f"{reason} -> {name} ({gx}, {gy}) 전송")
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f, k=kind: self.on_goal_response(f, k))

    def on_goal_response(self, future, kind):
        handle = future.result()
        if not handle.accepted:
            self.set_state("WAIT", "Nav2가 목표를 거절")
            return
        if kind != self.goal_kind or self.state not in ("APPROACH", "CROSSING"):
            return  # 그 사이 다른 목표로 바뀌었거나 취소됨 (Nav2가 이전 목표를 preempt)
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(f, h))

    def on_result(self, future, handle):
        if handle is not self.goal_handle:
            return  # 교체/취소된 이전 목표
        status = future.result().status
        self.goal_handle = None
        took = self.now_s() - self.goal_sent_at
        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.goal_kind == "stop_line":
                self.set_state("HOLD", f"정지선 도착 ({took:.1f}s), 신호 대기")
            else:
                self.set_state("DONE", f"횡단 완료 ({took:.1f}s), "
                                       f"빨간불 아래 횡단보도 체류 {self.red_exposure_s:.1f}s")
        else:
            self.set_state("HOLD", f"Nav2 결과 status={status} ({took:.1f}s), 신호 대기")


def main():
    rclpy.init()
    node = CrossingManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
