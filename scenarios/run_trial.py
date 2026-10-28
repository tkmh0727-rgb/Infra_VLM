#!/usr/bin/env python3
"""
시나리오 시험 1회 자동 실행 (현재 S1). Isaac Sim이 dero_test_nav2.usd를 연 상태로 떠 있어야 한다.

    /usr/bin/python3 scenarios/run_trial.py scenarios/s1_remaining_time.yaml --green-left 6 --method P [--rep 1] [--viz]

흐름:
  1. 설정 병합(common.yaml + 시나리오), 결과 폴더 준비 (외장 드라이브)
  2. Isaac: Stop -> 조건 적용 -> Play -> Stop -> 조건 적용 -> Play
     (장면을 연 뒤 첫 Play는 바퀴 컨트롤러가 articulation을 못 찾는 경우가 있어 항상 한 번 더 시작)
  3. 로봇 출발 시 신호 재개 트리거 설정, 기록기 + ROS 스택(run_crossing_demo.sh) 기동
  4. 종료 조건까지 감시: 횡단 완료(DONE) / 대기 중 녹색 종료(WAIT) / 시간 초과 / 스택 실패
  5. 결과(result.json), 사용 설정(config.yaml), 로그 저장 후 정리 (ROS 스택 종료, Isaac Stop)
"""

import argparse
import datetime
import json
import math
import os
import random
import re
import signal
import socket
import subprocess
import sys
import time

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROS_ENV = "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/local_setup.bash && export ROS_DOMAIN_ID=42"


# ---------------------------------------------------------------- Isaac (MCP 확장 소켓)
class Isaac:
    def __init__(self, host, port, log=None):
        self.addr = (host, port)
        self.log = log or (lambda msg: None)

    def run(self, code, retries=2, timeout=120):
        """Isaac 안에서 code 실행, stdout 반환. 연결이 끊기면 재시도 (첫 호출이 끊기는 경우가 있음)."""
        last = None
        for _ in range(retries + 1):
            try:
                with socket.create_connection(self.addr, timeout=30) as s:
                    s.sendall(json.dumps({"type": "simulation.execute_script", "params": {"code": code}}).encode())
                    s.settimeout(timeout)  # Isaac 메인 스레드가 멈추면 여기서 끊고 시험을 실패 처리
                    buf = b""
                    while True:
                        chunk = s.recv(65536)
                        if not chunk:
                            break
                        buf += chunk
                        try:
                            resp = json.loads(buf.decode())
                            break
                        except json.JSONDecodeError:
                            continue
                if resp.get("status") == "error":
                    raise RuntimeError(resp.get("message"))
                result = resp.get("result", {})
                if result.get("status") == "error":
                    raise RuntimeError(result.get("message"))
                return result.get("stdout", "")
            except socket.timeout as e:
                raise RuntimeError(f"Isaac 응답 없음 ({timeout}s): Isaac이 멈췄을 수 있음") from e
            except (OSError, json.JSONDecodeError, UnboundLocalError) as e:
                last = e
                time.sleep(2)
        raise RuntimeError(f"Isaac 통신 실패: {last}")

    def call(self, func, cfg=None):
        """scenario_apply.<func>(cfg) 호출, 결과 dict."""
        self.log(f"isaac.{func} ...")
        code = (
            "import json\n"
            f"p='{REPO}/isaac_sim/scripts/scenario_apply.py'\n"
            "ns={'__name__':'lib'}; exec(compile(open(p,encoding='utf-8').read(),p,'exec'),ns)\n"
            + (f"r=ns['{func}'](json.loads({json.dumps(json.dumps(cfg))}))\n" if cfg is not None else f"r=ns['{func}']()\n")
            + "print('@@'+json.dumps(r, default=str))\n"
        )
        out = self.run(code)
        self.log(f"isaac.{func} ok")
        line = [l for l in out.splitlines() if l.startswith("@@")]
        return json.loads(line[-1][2:]) if line else {}

    def timeline(self, action):
        self.log(f"isaac.timeline.{action} ...")
        self.run(f"import omni.timeline; omni.timeline.get_timeline_interface().{action}()")
        self.log(f"isaac.timeline.{action} ok")


# ---------------------------------------------------------------- Isaac 상태 점검 / 자동 복구
HANG_DUMP_CODE = (
    "import faulthandler, signal, sys\n"
    "f = open({path!r}, 'a')\n"
    "sys.modules.setdefault('_hang_dump_file', type(sys)('_hang_dump_file')).f = f\n"
    "faulthandler.register(signal.SIGUSR1, file=f, all_threads=True)\n"
    "print('hang dump registered')\n"
)


def isaac_pid():
    """실행 중인 Isaac Sim(Kit) 프로세스 PID (자기 셸과 헷갈리지 않게 /proc cmdline으로 찾음)."""
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            cmd = open(f"/proc/{d}/cmdline", "rb").read().split(b"\0")
        except OSError:
            continue
        if cmd and cmd[0].endswith(b"python3.11") and any(b"isaacsim.exp.full.kit" in c for c in cmd):
            return int(d)
    return None


def isaac_alive(isaac, timeout):
    try:
        return "pong" in isaac.run("print('pong')", retries=0, timeout=timeout)
    except Exception:
        return False


def hang_dump_path(common, pid):
    return os.path.join(common["isaac"]["logs_dir"], f"hang_stacks_{pid}.txt")


def recover_isaac(common, isaac, log, dump_dir):
    """멈춘 Isaac의 Python 스택을 남기고 강제 종료 후 다시 띄워 장면을 연다."""
    import shutil
    pid = isaac_pid()
    if pid:
        log(f"Isaac(pid {pid}) 응답 없음 -> SIGUSR1 스택 덤프 후 종료")
        try:
            os.kill(pid, signal.SIGUSR1)
            time.sleep(3)
        except ProcessLookupError:
            pass
        dump = hang_dump_path(common, pid)
        if os.path.exists(dump):
            shutil.copy(dump, os.path.join(dump_dir, f"isaac_hang_stacks_{pid}.txt"))
        for sig, wait in ((signal.SIGTERM, 20), (signal.SIGKILL, 10)):
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                break
            for _ in range(wait):
                if not os.path.exists(f"/proc/{pid}"):
                    break
                time.sleep(1)
    launch_log = os.path.join(common["isaac"]["logs_dir"], f"isaac_{datetime.datetime.now():%Y%m%d_%H%M%S}.log")
    log(f"Isaac 재시작 (로그 {launch_log})")
    # LOG_DIR을 빼서, 시험이 끝날 때 시험 프로세스 정리(sweep_trial_processes)에 Isaac이 걸리지 않게 함
    env = {k: v for k, v in os.environ.items() if k != "LOG_DIR"}
    subprocess.Popen([os.path.join(REPO, common["isaac"]["launcher"]), launch_log],
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     env=env, start_new_session=True)
    for _ in range(180):
        if isaac_alive(isaac, 10):
            break
        time.sleep(2)
    else:
        raise RuntimeError("Isaac 재시작 실패 (MCP 응답 없음)")
    stage = os.path.expanduser(common["stage"])
    isaac.run("import asyncio, omni.usd\n"
              f"asyncio.ensure_future(omni.usd.get_context().open_stage_async({stage!r}))\nprint('ok')")
    for _ in range(120):
        time.sleep(3)
        try:
            out = isaac.run("import omni.usd\ns=omni.usd.get_context().get_stage()\n"
                            "print('@@', s.GetRootLayer().realPath if s else '', len(list(s.Traverse())) if s else 0)",
                            retries=0, timeout=30)
            if stage in out and int(out.split()[-1]) > 1000:
                break
        except Exception:
            pass
    else:
        raise RuntimeError("Isaac 재시작 후 장면 열기 실패")
    time.sleep(10)
    # 새로 연 장면의 Action Graph가 전부 disabled로 열리는 경우가 있어 (2026-10-27, 10-28 재현) 다시 켬
    out = isaac.run("import omni.graph.core as og\nn=0\nfor g in og.get_all_graphs():\n"
                    "    if g.is_disabled():\n        g.set_disabled(False); n+=1\nprint('@@', n)", timeout=30)
    log(f"비활성 그래프 다시 켬: {out.strip()}")
    register_hang_dump(common, isaac, log)
    log("Isaac 재시작 완료")


def register_hang_dump(common, isaac, log):
    pid = isaac_pid()
    if pid:
        isaac.run(HANG_DUMP_CODE.format(path=hang_dump_path(common, pid)), timeout=30)
        log(f"Isaac(pid {pid}) 스택 덤프 등록")


def ensure_isaac(common, isaac, log, dump_dir):
    """Isaac이 응답하면 True, 멈췄으면 복구 후 False."""
    if isaac_alive(isaac, common["isaac"].get("health_timeout_s", 30)):
        return True
    recover_isaac(common, isaac, log, dump_dir)
    return False


# ---------------------------------------------------------------- 설정
def load_config(scenario_path):
    with open(scenario_path, encoding="utf-8") as f:
        sc = yaml.safe_load(f)
    with open(os.path.join(os.path.dirname(scenario_path), sc.get("extends", "common.yaml")), encoding="utf-8") as f:
        common = yaml.safe_load(f)
    return common, sc


def git_rev():
    try:
        rev = subprocess.check_output(["git", "-C", REPO, "rev-parse", "--short", "HEAD"], text=True).strip()
        dirty = subprocess.call(["git", "-C", REPO, "diff", "--quiet"]) != 0
        return rev + ("+dirty" if dirty else "")
    except Exception:
        return "unknown"


def world_to_map(common, wx, wy, wyaw):
    e = common["sim_eval"]
    a = math.radians(e["yaw_deg"])
    dx, dy = wx - e["world_ref"][0], wy - e["world_ref"][1]
    mx = e["map_ref"][0] + dx * math.cos(a) - dy * math.sin(a)
    my = e["map_ref"][1] + dx * math.sin(a) + dy * math.cos(a)
    return mx, my, math.atan2(math.sin(wyaw - a), math.cos(wyaw - a))


# ---------------------------------------------------------------- 로그 해석
TRANS = re.compile(r"crossing_manager\]: (\w+) -> (\w+): (.*)$")


def parse_manager_log(path):
    out = {"transitions": [], "go": None, "clearing": None, "done": None}
    if not os.path.exists(path):
        return out
    for line in open(path, encoding="utf-8", errors="replace"):
        m = TRANS.search(line)
        if not m:
            continue
        frm, to, why = m.groups()
        out["transitions"].append([frm, to, why])
        if to == "CROSSING" and why.startswith("GO") and out["go"] is None:
            out["go"] = why
        if to == "CLEARING" and out["clearing"] is None:
            out["clearing"] = why
        if to == "DONE":
            out["done"] = why
    return out


def last_state(parsed):
    return parsed["transitions"][-1][1] if parsed["transitions"] else "WAIT"


# ---------------------------------------------------------------- 시험
def primary_monitor():
    """xrandr의 주 모니터 (w, h, x, y). 못 찾으면 None."""
    try:
        out = subprocess.check_output(["xrandr"], text=True)
    except Exception:
        return None
    m = re.search(r" connected primary (\d+)x(\d+)\+(\d+)\+(\d+)", out)
    return tuple(int(v) for v in m.groups()) if m else None


def start_recording(out, procs, infra_topic=None):
    """주 모니터 화면(screen.mp4)과 로봇 카메라 인식 영상(robot_camera.mp4) 녹화 시작."""
    mon = primary_monitor()
    if mon:
        w, h, x, y = mon
        procs.append(subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-y", "-f", "x11grab", "-framerate", "10",
             "-video_size", f"{w}x{h}", "-i", f"{os.environ.get('DISPLAY', ':0')}+{x},{y}",
             "-vf", "scale=1920:-2", "-c:v", "libx264", "-preset", "ultrafast", "-crf", "28",
             "-pix_fmt", "yuv420p", os.path.join(out, "screen.mp4")],
            stdin=subprocess.DEVNULL, stdout=open(os.path.join(out, "logs", "ffmpeg.log"), "w"),
            stderr=subprocess.STDOUT, start_new_session=True))
    topics = [("/crossing_signal/debug_image", "robot_camera.mp4")]
    if infra_topic:
        topics.append((infra_topic, "infra_camera.mp4"))
    for topic, name in topics:
        procs.append(subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV} && exec /usr/bin/python3 -u {REPO}/scenarios/image_recorder.py "
                           f"{topic} {out}/{name} 10"],
            stdout=open(os.path.join(out, "logs", f"image_recorder_{name}.log"), "w"), stderr=subprocess.STDOUT,
            start_new_session=True))


def sweep_trial_processes(out, log):
    """이 시험이 띄운 프로세스 중 남은 것 정리 (환경 변수 LOG_DIR=<out>/logs로 식별). 실행기가 중간에
    중단돼 프로세스 그룹 종료가 다 안 된 경우에도 ROS 노드·녹화가 남지 않게 한다."""
    tag = f"LOG_DIR={os.path.join(out, 'logs')}".encode()
    left = []
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            if tag in open(f"/proc/{d}/environ", "rb").read():
                left.append(int(d))
        except OSError:
            continue
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        left = [p for p in left if os.path.exists(f"/proc/{p}")]
        if not left:
            break
        for p in left:
            try:
                os.kill(p, sig)
            except ProcessLookupError:
                pass
        time.sleep(3)
    if left:
        log(f"남은 프로세스 정리: {left}")


def cm_param(v):
    return ("true" if v else "false") if isinstance(v, bool) else str(v)


def run_trial(scenario_path, value, method, rep=1, viz=False, results_root=None, date=None, record=False):
    """value = 시나리오의 시험 변수 값 (S1: 출발 시 남은 녹색 R, S2: 차량 출발 지연 D)."""
    common, sc = load_config(scenario_path)
    cond = sc.get("condition", {"name": "green_left_s", "id": "R"})
    green_left = float(value) if cond["name"] == "green_left_s" else float(sc["signal_setup"]["green_left_s"])
    root = results_root or common["data"]["results_root"]
    if not os.path.isdir(os.path.dirname(root.rstrip("/"))):
        raise SystemExit(f"결과 저장 위치가 없음 (외장 드라이브 연결 확인): {root}")
    trial_id = f"{cond['id']}{int(value):02d}_{method}_rep{rep}"
    date = date or datetime.date.today().isoformat()
    out = os.path.join(root, date, sc["scenario"], trial_id)
    os.makedirs(os.path.join(out, "logs"), exist_ok=True)

    rng = random.Random(trial_id)  # 같은 시험 ID면 같은 흔들림 (재현용)
    jit = sc.get("start_pose_jitter", {})
    jitter = {"dx": rng.uniform(-1, 1) * jit.get("xy_m", 0.0), "dy": rng.uniform(-1, 1) * jit.get("xy_m", 0.0),
              "dyaw_deg": rng.uniform(-1, 1) * jit.get("yaw_deg", 0.0)}
    mcfg = sc["methods"][method]
    apply_cfg = {
        "green_left_s": float(green_left), "cycle_s": common["signal"]["cycle_s"],
        "vehicles_enabled": sc.get("vehicles", {}).get("enabled", True),
        "unfreeze": sc.get("unfreeze", "on_robot_move"), "unfreeze_min_move_m": sc.get("unfreeze_min_move_m", 0.05),
        "root_prim": common["robot"]["root_prim"], "nominal_start": common["robot"]["nominal_start"], "jitter": jitter,
        "world_to_map": common["sim_eval"],
    }
    if sc.get("s2_vehicle"):
        apply_cfg["s2_vehicle"] = dict(sc["s2_vehicle"])
        if cond["name"] == "vehicle_delay_s":
            apply_cfg["s2_vehicle"]["delay_s"] = float(value)
    if sc.get("infra_camera"):
        apply_cfg["infra_camera"] = sc["infra_camera"]
    exp_cfg = sc.get("expected", {})
    if "go_if_green_left_ge_s" in exp_cfg:
        expected = "GO" if green_left >= exp_cfg["go_if_green_left_ge_s"] else "WAIT"
    else:
        expected = exp_cfg.get("behavior", "SAFE_CROSSING")
    with open(os.path.join(out, "config.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump({"trial_id": trial_id, "git": git_rev(), "scenario": sc, "common": common,
                        "method": {method: mcfg}, cond["name"]: value, "green_left_s": green_left, "apply": apply_cfg,
                        "expected_decision": expected}, f, allow_unicode=True, sort_keys=False)

    runner_log = open(os.path.join(out, "logs", "runner.log"), "a", buffering=1, encoding="utf-8")

    def log(msg):
        runner_log.write(f"{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]} {msg}\n")

    isaac = Isaac(common["isaac"]["host"], common["isaac"]["port"], log)
    t0 = time.time()
    result = {"trial_id": trial_id, "scenario": sc["scenario"], "method": method, cond["name"]: value,
              "green_left_s": green_left,
              "expected_decision": expected, "jitter": jitter, "started": datetime.datetime.now().isoformat()}
    procs = []
    # 기록기·녹화기도 LOG_DIR을 갖게 해서 나중에 한꺼번에 찾을 수 있게 함
    os.environ["LOG_DIR"] = os.path.join(out, "logs")

    def on_signal(signum, _frame):
        raise KeyboardInterrupt(f"signal {signum}")
    signal.signal(signal.SIGTERM, on_signal)
    try:
        # 1-2) Isaac 상태 점검 (이전 시험 뒤 멈춰 있으면 재시작), 멈췄을 때 스택을 남길 장치 등록
        if not ensure_isaac(common, isaac, log, os.path.join(out, "logs")):
            result["isaac_recovered_before"] = True
        register_hang_dump(common, isaac, log)
        # 2) Isaac: 조건 적용 + 두 번 시작
        for i in range(2):
            isaac.timeline("stop")
            time.sleep(2)
            prep = isaac.call("prepare", apply_cfg)
            isaac.timeline("play")
            time.sleep(4 if i == 0 else 3)
        st = isaac.call("status")
        unexpected = [g for g in st.get("disabled_graphs", [])
                      if not (g.endswith("VehicleTrafficGraph") and not apply_cfg["vehicles_enabled"])]
        if unexpected:
            raise RuntimeError(f"비활성 그래프: {unexpected}")
        result["prepare"] = prep
        wx, wy, wyaw = st["robot_world"]
        start_map = world_to_map(common, wx, wy, wyaw)
        result["start_map"] = [round(v, 3) for v in start_map]

        # 3) 트리거, 기록기, ROS 스택
        result["arm"] = isaac.call("arm", apply_cfg)
        rec = subprocess.Popen(
            ["bash", "-c", f"{ROS_ENV} && exec /usr/bin/python3 -u {REPO}/scenarios/trial_recorder.py "
                           f"{out}/timeseries.csv {start_map[0]} {start_map[1]} {start_map[2]}"],
            stdout=open(os.path.join(out, "logs", "recorder.log"), "w"), stderr=subprocess.STDOUT,
            start_new_session=True)
        procs.append(rec)
        cm_args = []
        for k, v in mcfg.items():  # 방식별 판단 노드 파라미터 그대로 전달
            cm_args += ["-p", f"{k}:={cm_param(v)}"]
        env = dict(os.environ, LOG_DIR=os.path.join(out, "logs"),
                   INTERSECTION_MAP=os.path.join(REPO, common["intersection_map"]))
        launcher = subprocess.Popen(
            [os.path.join(REPO, common["ros"]["launcher"])] + ([] if viz else ["--no-viz"]) + cm_args,
            stdout=open(os.path.join(out, "logs", "launcher.log"), "w"), stderr=subprocess.STDOUT,
            env=env, start_new_session=True)
        procs.append(launcher)
        if record:
            start_recording(out, procs, (apply_cfg.get("infra_camera") or {}).get("topic", "/infra/camera/image")
                            if apply_cfg.get("infra_camera") else None)

        # 4) 감시
        mlog = os.path.join(out, "logs", "t7_crossing.log")
        lim = sc.get("limits", {})
        green_ended_while_waiting = False
        outcome = "TIMEOUT"
        while True:
            time.sleep(3)
            if launcher.poll() is not None:
                outcome = "STACK_FAILED"
                break
            parsed = parse_manager_log(mlog)
            state = last_state(parsed)
            if state == "DONE":
                outcome = "CROSSED"
                break
            # Nav2가 횡단 목표를 포기함 (경로 생성 실패 등) -> 25분 시간 초과까지 기다리지 않고 종료
            if any(t[1] == "HOLD" and t[2].startswith("Nav2 결과 status=") for t in parsed["transitions"]):
                outcome = "NAV_FAILED"
                break
            st = isaac.call("status")
            trig = st.get("trigger") or {}
            elapsed = st.get("signal_elapsed") or 0.0
            cyc = common["signal"]["cycle_s"]
            # 신호가 재개된 뒤 보행자 녹색이 끝났는데 로봇이 아직 횡단을 시작하지 않았으면 WAIT 판정
            if trig.get("fired") and parsed["go"] is None and (elapsed % cyc) < common["signal"]["ped_green_start_s"]:
                green_ended_while_waiting = True
                outcome = "WAITED"
                break
            if time.time() - t0 > lim.get("trial_wall_timeout_s", 1500):
                break
        result["outcome"] = outcome
        try:  # S2: 차량과의 최소 간격 등 (Isaac 쪽 정답 계산)
            s2st = (isaac.call("status") or {}).get("s2_vehicle")
            if s2st:
                result["vehicle"] = {k: s2st.get(k) for k in ("min_clearance", "conflict_seen", "fired", "trigger_t", "start_t")}
        except Exception as e:
            log(f"S2 상태 수집 실패: {e!r}")

        # 5) 결과 정리
        parsed = parse_manager_log(mlog)
        result["transitions"] = parsed["transitions"]
        decision = "GO" if parsed["go"] else "WAIT"
        result["decision"] = decision  # 첫 판단 (출발했는지)
        # 출발했다가 횡단보도 진입 전에 빨간불을 보고 취소한 경우
        result["aborted_before_entry"] = any(t[0] == "CROSSING" and t[1] == "HOLD" and "진입 전" in t[2]
                                             for t in parsed["transitions"])
        result["decision_correct"] = decision == expected
        # 횡단 중 차량 양보 (YIELD) 기록
        yields = [t for t in parsed["transitions"] if t[1] == "YIELD"]
        result["yield_count"] = len(yields)
        result["yield_s"] = round(sum(float(m.group(1)) for t in parsed["transitions"]
                                      if t[0] == "YIELD" for m in [re.search(r"\(([0-9.]+)s 양보\)", t[2])] if m), 2)
        result["waited_for_vehicle"] = any("위험: 차량" in t[2] or "진입 전" in t[2] and "차량" in t[2]
                                           for t in parsed["transitions"])
        if "vehicle" in result:
            mc = result["vehicle"].get("min_clearance")
            result["min_clearance_m"] = mc
            result["collision"] = mc is not None and mc < 0
            if "min_clearance_m" in exp_cfg:
                result["decision_correct"] = outcome == "CROSSED" and mc is not None and mc >= exp_cfg["min_clearance_m"]
        m = re.search(r"남은 ([0-9.]+)s", parsed["go"] or "")
        result["green_left_at_go_s"] = float(m.group(1)) if m else None
        result["clearing"] = parsed["clearing"]
        m = re.search(r"횡단 완료 \(([0-9.]+)s\), 빨간불 아래 횡단보도 체류 ([0-9.]+)s", parsed["done"] or "")
        result["final_leg_s"] = float(m.group(1)) if m else None
        result["red_exposure_s"] = float(m.group(2)) if m else (0.0 if outcome == "WAITED" else None)
        result["green_ended_while_waiting"] = green_ended_while_waiting
        result.update(summarize_timeseries(os.path.join(out, "timeseries.csv")))
        # 결과 범주: WAITED / ABORTED_BEFORE_ENTRY / CROSSED_CLEAN / CROSSED_RED_EXPOSED
        if result.get("collision"):
            result["category"] = "COLLISION"
        elif outcome == "CROSSED" and "vehicle" in result:
            result["category"] = "CROSSED_YIELDED" if result["yield_count"] else (
                "CROSSED_NEAR_MISS" if (result.get("min_clearance_m") or 99) < exp_cfg.get("min_clearance_m", 0.5)
                else "CROSSED_SAFE")
        elif outcome == "CROSSED":
            if result["aborted_before_entry"]:
                result["category"] = "ABORTED_BEFORE_ENTRY"
            elif (result["red_exposure_s"] or 0) > 0:
                result["category"] = "CROSSED_RED_EXPOSED"
            else:
                result["category"] = "CROSSED_CLEAN"
        else:
            result["category"] = outcome
    except (Exception, KeyboardInterrupt) as e:
        result["outcome"] = "ABORTED" if isinstance(e, KeyboardInterrupt) else "ERROR"
        result["error"] = repr(e)
    finally:
        for p in reversed(procs):  # 녹화기를 먼저 끝내야 마지막 장면까지 저장됨
            try:
                os.killpg(p.pid, signal.SIGINT if p.args and p.args[0] == "ffmpeg" else signal.SIGTERM)
            except ProcessLookupError:
                pass
        for p in procs:
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        sweep_trial_processes(out, log)
        try:
            isaac.timeline("stop")
        except Exception as e:
            log(f"Stop 실패: {e!r}")
        # Stop 직후 Isaac이 멈추는 경우가 있어 (원인 조사 중) 여기서 확인하고 필요하면 재시작
        try:
            time.sleep(5)
            if not ensure_isaac(common, isaac, log, os.path.join(out, "logs")):
                result["isaac_recovered_after"] = True
        except Exception as e:
            result["isaac_recovery_error"] = repr(e)
            log(f"Isaac 복구 실패: {e!r}")
        result["wall_s"] = round(time.time() - t0, 1)
        with open(os.path.join(out, "result.json"), "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    return result, out


def summarize_timeseries(path):
    """위치 추정 오차, 출발~이탈 시간 등 시계열 요약."""
    import csv
    if not os.path.exists(path):
        return {}
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    if not rows:
        return {}
    errs = [float(r["err_xy"]) for r in rows]
    return {"loc_err_mean_m": round(sum(errs) / len(errs), 3), "loc_err_max_m": round(max(errs), 3),
            "samples": len(rows)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("--value", type=float, help="시험 변수 값 (S1: 남은 녹색 R, S2: 차량 출발 지연 D)")
    ap.add_argument("--green-left", type=float, help="S1 호환: --value와 같음")
    ap.add_argument("--method", required=True)
    ap.add_argument("--rep", type=int, default=1)
    ap.add_argument("--viz", action="store_true", help="rqt 신호 인식 화면 + RViz 띄움")
    ap.add_argument("--record", action="store_true", help="화면(screen.mp4)과 로봇 카메라(robot_camera.mp4) 녹화, --viz 포함")
    a = ap.parse_args()
    value = a.value if a.value is not None else a.green_left
    if value is None:
        ap.error("--value (또는 --green-left) 필요")
    result, out = run_trial(a.scenario, value, a.method, a.rep, a.viz or a.record, record=a.record)
    print(json.dumps({k: result.get(k) for k in ("trial_id", "outcome", "category", "decision", "expected_decision",
                                                  "decision_correct", "green_left_at_go_s", "red_exposure_s",
                                                  "min_clearance_m", "yield_count", "yield_s",
                                                  "loc_err_mean_m", "wall_s", "error") if k in result},
                     ensure_ascii=False))
    print(f"결과: {out}")


if __name__ == "__main__":
    main()
