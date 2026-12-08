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
import copy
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

import camera_view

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
    # 장면이 붙기 전(시작 ~12 s)에 상태 확인 요청이 들어오면 physx 플러그인이 segfault (2026-11-07 재현) -> 먼저 기다림
    time.sleep(40)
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


def manager_ready(path):
    """판단 노드가 READY를 기록했는가 (crossing_manager.not_ready가 빈 뒤 한 번 기록)."""
    if not os.path.exists(path):
        return False
    with open(path, encoding="utf-8", errors="replace") as f:
        return any("READY:" in line for line in f)


def node_crashed(path):
    """인지 노드(t8)가 예외로 죽었는가. launcher는 t7 로그 tail로 살아 있으므로 READY 시간 초과까지 기다리지 않게 확인."""
    if not os.path.exists(path):
        return False
    with open(path, encoding="utf-8", errors="replace") as f:
        return any(line.startswith("Traceback") for line in f)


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


def stray_robot_tf():
    """base_footprint를 child로 내는 static_transform_publisher (pid, 명령) 목록."""
    out = []
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            args = open(f"/proc/{d}/cmdline", "rb").read().split(b"\0")
        except OSError:
            continue
        cmd = " ".join(x.decode(errors="replace") for x in args if x)
        if "static_transform_publisher" in cmd and "base_footprint" in cmd and "ros2 run" not in cmd:
            out.append((int(d), cmd[:120]))
    return out


PERCEPTION_KEYS = ("perception", "perception_params", "vlm_model", "veto", "veto_params", "yield_perception")


def stop_vlm_server(vcfg, log):
    out = subprocess.run(["pgrep", "-f", f"llama-server.*--port {vcfg.get('port', 8080)}"],
                         capture_output=True, text=True).stdout.split()
    for pid in out:
        log(f"VLM 서버 종료 (GPU 확보): pid {pid}")
        os.kill(int(pid), signal.SIGTERM)
    if out:
        time.sleep(5)


def ensure_vlm_server(vcfg, model, log):
    """VLM 서버(llama.cpp, scenarios/vlm_server.sh)가 model로 떠 있지 않으면 띄운다. 시험 사이에도 계속 둔다
    (모델 적재 시간을 매 시험 쓰지 않게). 다른 모델이 떠 있으면 내리고 다시 띄운다."""
    import urllib.request
    port = vcfg.get("port", 8080)
    url = f"http://{vcfg.get('host', '127.0.0.1')}:{port}"

    def current():
        try:
            with urllib.request.urlopen(url + "/v1/models", timeout=3) as r:
                return [m["id"] for m in json.loads(r.read().decode()).get("data", [])]
        except Exception:
            return None
    def props():  # 재현성: 실제로 올라간 모델 파일·양자화·문맥 길이·빌드 (llama.cpp /props)
        try:
            with urllib.request.urlopen(url + "/props", timeout=3) as r:
                d = json.loads(r.read().decode())
            return {"model_path": d.get("model_path"), "model_ftype": d.get("model_ftype"),
                    "n_ctx": (d.get("default_generation_settings") or {}).get("n_ctx"), "build": d.get("build_info")}
        except Exception:
            return None
    ids = current()
    if ids is not None and model in ids:
        return {"model": model, "started": False, "host": vcfg.get("host", "127.0.0.1"), "props": props()}
    if vcfg.get("host", "127.0.0.1") not in ("127.0.0.1", "localhost"):  # 원격 서버는 그쪽에서 띄워 둠
        raise RuntimeError(f"원격 VLM 서버 {url}에 {model}이 없음 (응답 모델: {ids})")
    if ids is not None:
        out = subprocess.run(["pgrep", "-f", f"llama-server.*--port {port}"], capture_output=True, text=True).stdout
        for pid in out.split():
            log(f"VLM 서버 모델 교체: {ids} -> {model}, pid {pid} 종료")
            os.kill(int(pid), signal.SIGTERM)
        time.sleep(5)
    logf = os.path.join(vcfg.get("log_dir", "/tmp"), f"vlm_server_{model}.log")
    # LOG_DIR을 빼야 시험 끝의 sweep_trial_processes가 서버를 같이 죽이지 않음
    env = {k: v for k, v in os.environ.items() if k != "LOG_DIR"}
    env["NGL"] = str(vcfg.get("ngl", 99))
    subprocess.Popen([os.path.join(REPO, "scenarios", "vlm_server.sh"), model, str(port)] + vcfg.get("args", []),
                     stdout=open(logf, "a"), stderr=subprocess.STDOUT, env=env, start_new_session=True)
    t = time.time()
    while time.time() - t < vcfg.get("start_timeout_s", 180):
        ids = current()
        if ids is not None and model in ids:
            log(f"VLM 서버 준비: {model} ({time.time() - t:.0f}s, 로그 {logf})")
            return {"model": model, "started": True, "start_s": round(time.time() - t, 1), "props": props()}
        time.sleep(2)
    raise RuntimeError(f"VLM 서버 기동 실패: {model} (로그 {logf})")


def cm_param(v):
    return ("true" if v else "false") if isinstance(v, bool) else str(v)


def trial_conditions(common, sc, value, rep):
    """시험 조건 (판단 방식과 무관): 경우 이름, 짝 시드, 시작 위치 흔들림, Isaac 적용 설정, 무작위 값, 정답 행동.
    run_trial과 데이터셋 생성(build_dataset_v2)이 같은 조건을 쓰도록 분리."""
    cond = sc.get("condition", {"name": "green_left_s", "id": "R"})
    green_left = float(value) if cond["name"] == "green_left_s" else float((sc.get("signal_setup") or {}).get("green_left_s", 25))  # 공통 시계 시나리오는 안 씀
    label = (cond.get("labels") or {}).get(int(value)) or (  # S4: 0 -> A_yield, S3: 4.5 -> 4p5
        f"{int(value):02d}" if float(value).is_integer() else f"{value:g}".replace(".", "p"))
    # 무작위 값(시작 위치 흔들림, randomize)은 시나리오·경우·반복 번호로만 시드를 정한다. 판단 방식(method)을 빼서
    # 같은 반복 번호면 모든 방식이 같은 조건을 받는다 (짝지은 비교, 2026-10-29. 이전에는 trial_id 전체로 시드)
    pair_seed = f"{sc['scenario']}|{cond['id']}{label}|rep{rep}"
    rng = random.Random(pair_seed)
    jit = sc.get("start_pose_jitter", {})
    jitter = {"dx": rng.uniform(-1, 1) * jit.get("xy_m", 0.0), "dy": rng.uniform(-1, 1) * jit.get("xy_m", 0.0),
              "dyaw_deg": rng.uniform(-1, 1) * jit.get("yaw_deg", 0.0)}
    apply_cfg = {
        "green_left_s": float(green_left), "cycle_s": common["signal"]["cycle_s"],
        "ped_green_end_s": common["signal"]["ped_green_end_s"],
        "vehicles_enabled": sc.get("vehicles", {}).get("enabled", True),
        "unfreeze": sc.get("unfreeze", "on_robot_move"), "unfreeze_min_move_m": sc.get("unfreeze_min_move_m", 0.05),
        "root_prim": common["robot"]["root_prim"], "nominal_start": common["robot"]["nominal_start"], "jitter": jitter,
        "world_to_map": common["sim_eval"],
    }
    if sc.get("s2_vehicle"):
        apply_cfg["s2_vehicle"] = dict(sc["s2_vehicle"])
        if cond["name"] == "vehicle_delay_s":
            apply_cfg["s2_vehicle"]["delay_s"] = float(value)
    if sc.get("actors"):  # S3/S4: 여러 차량 (scenario_vehicles.py). 시험 변수는 condition.sets / condition.apply로 반영
        apply_cfg["actors"] = copy.deepcopy(sc["actors"])
        by_id = {v["id"]: v for v in apply_cfg["actors"]["vehicles"]}
        if cond.get("sets"):  # 예: "V01.delay_s" <- value
            vid, field = cond["sets"].split(".")
            by_id[vid][field] = float(value)
        for vid, fields in ((cond.get("apply") or {}).get(int(value)) or {}).items():  # 예: 경우별 속도 형태
            by_id[vid].update(copy.deepcopy(fields))
        for stc in apply_cfg["actors"].get("statics", []):  # S 계열: 경우별 정지 장애물 (cases에 든 경우만 켬)
            if "cases" in stc:
                stc["enabled"] = int(value) in stc["cases"]
    # randomize: 시나리오 yaml의 분포에서 이번 시험 값을 뽑음 (같은 pair_seed면 같은 값)
    #   키: green_left_s | actors.<차량>.<필드>[.<하위 필드>] | actors.statics.<id>.<필드> | s2_vehicle.<필드>
    #   값: {uniform: [a, b]} | {choice: [...]}
    randomized = {}
    # randomize_shared_across_cases: 경우(case)가 대조 조건이면 같은 반복 번호에서 경우끼리도 같은 값 (S3 가림 유무)
    rand_seed = f"{sc['scenario']}|rep{rep}" if sc.get("randomize_shared_across_cases") else pair_seed
    rng_r = random.Random(rand_seed + "|randomize")
    for key, spec in (sc.get("randomize") or {}).items():
        val = round(rng_r.uniform(*spec["uniform"]), 3) if "uniform" in spec else rng_r.choice(spec["choice"])
        randomized[key] = val
        parts = key.split(".")
        if parts[0] == "green_left_s":
            green_left = float(val)
            apply_cfg["green_left_s"] = green_left
        elif parts[0] == "actors" and parts[1] == "statics":   # actors.statics.<id>.<필드> (U 계열 표지 위치, 2026-11-14)
            node = {st["id"]: st for st in apply_cfg["actors"].get("statics", [])}[parts[2]]
            node[parts[-1]] = val
        elif parts[0] == "actors":
            node = {v["id"]: v for v in apply_cfg["actors"]["vehicles"]}[parts[1]]
            for p in parts[2:-1]:
                node = node.setdefault(p, {})
            node[parts[-1]] = val
        elif parts[0] == "s2_vehicle":
            apply_cfg["s2_vehicle"][parts[1]] = val
        else:
            raise SystemExit(f"randomize 키를 모름: {key}")
    # condition.apply_after: 무작위 값 뒤에 덮어쓰는 경우별 설정 (같은 무작위 접근을 공유하되 한 경우만 출발 시각을
    # 바꾸는 G5처럼). condition.apply는 무작위 값 앞에 적용된다
    for vid, fields in ((cond.get("apply_after") or {}).get(int(value)) or {}).items():
        {v["id"]: v for v in apply_cfg["actors"]["vehicles"]}[vid].update(copy.deepcopy(fields))
    if sc.get("unfreeze") == "episode_clock":
        # 공통 시계: 보행자 녹색 시작 = t 0, 그 preroll_s 전부터 신호·차량이 로봇과 무관하게 흐름
        # 경우별 시작 시점 (condition.episode_preroll_s: {경우: 값}). 음수면 보행자 녹색이 이미 -값 초 지난 시점에서
        # 시작 (T 계열: 남은 녹색을 필요 시간 기준으로 맞춤)
        preroll = (cond.get("episode_preroll_s") or {}).get(int(value), sc.get("episode_preroll_s", 8.0))
        apply_cfg["episode_preroll_s"] = float(preroll)
        apply_cfg["ped_green_start_s"] = common["signal"]["ped_green_start_s"]
        if apply_cfg.get("actors"):
            apply_cfg["actors"].update(trigger="episode", episode_preroll_s=apply_cfg["episode_preroll_s"])
    if sc.get("infra_camera"):
        apply_cfg["infra_camera"] = dict(sc["infra_camera"])
    exp_cfg = sc.get("expected", {})
    if "go_if_green_left_ge_s" in exp_cfg:
        expected = "GO" if green_left >= exp_cfg["go_if_green_left_ge_s"] else "WAIT"
    else:
        expected = exp_cfg.get("behavior", "SAFE_CROSSING")
        if isinstance(expected, dict):  # 경우별 기대 행동 (S4)
            expected = expected.get(int(value), "SAFE_CROSSING")
    return {"cond": cond, "label": label, "pair_seed": pair_seed, "jitter": jitter, "apply_cfg": apply_cfg,
            "randomized": randomized, "green_left": green_left, "expected": expected}


def run_trial(scenario_path, value, method, rep=1, viz=False, results_root=None, date=None, record=False):
    """value = 시나리오의 시험 변수 값 (경우 번호 또는 고정 조건값)."""
    common, sc = load_config(scenario_path)
    tc = trial_conditions(common, sc, value, rep)
    cond, label, pair_seed, jitter = tc["cond"], tc["label"], tc["pair_seed"], tc["jitter"]
    apply_cfg, randomized, green_left, expected = tc["apply_cfg"], tc["randomized"], tc["green_left"], tc["expected"]
    exp_cfg = sc.get("expected", {})
    mcfg = sc["methods"][method]
    root = results_root or common["data"]["results_root"]
    if not os.path.isdir(os.path.dirname(root.rstrip("/"))):
        raise SystemExit(f"결과 저장 위치가 없음 (외장 드라이브 연결 확인): {root}")
    trial_id = f"{cond['id']}{label}_{method}_rep{rep}"
    date = date or datetime.date.today().isoformat()
    out = os.path.join(root, date, sc["scenario"], trial_id)
    if os.path.exists(out):  # 같은 시험을 다시 돌리면 이전 로그(READY, DONE)를 읽고 바로 끝나므로 옮겨 둠
        os.rename(out, f"{out}.prev-{datetime.datetime.now():%H%M%S}")
    os.makedirs(os.path.join(out, "logs"))
    # 교차로 카메라 시점 (scenarios/camera_view.py): 시점 파일 하나로 Isaac 카메라 자세와 인식용 측정 보정값을 맞춤
    calib_path, cam_pose, cam_info = camera_view.resolve(common, REPO, out)
    if apply_cfg.get("infra_camera") and cam_pose:
        apply_cfg["infra_camera"]["camera_pose"] = cam_pose
        apply_cfg["infra_camera"]["width"], apply_cfg["infra_camera"]["height"] = cam_info["image_size"]

    with open(os.path.join(out, "config.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump({"trial_id": trial_id, "pair_seed": pair_seed, "randomized": randomized,
                        "git": git_rev(), "scenario": sc, "common": common,
                        "method": {method: mcfg}, cond["name"]: value, "green_left_s": green_left, "apply": apply_cfg,
                        "expected_decision": expected}, f, allow_unicode=True, sort_keys=False)

    runner_log = open(os.path.join(out, "logs", "runner.log"), "a", buffering=1, encoding="utf-8")

    def log(msg):
        runner_log.write(f"{datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]} {msg}\n")

    isaac = Isaac(common["isaac"]["host"], common["isaac"]["port"], log)
    t0 = time.time()
    result = {"trial_id": trial_id, "pair_seed": pair_seed, "randomized": randomized,
              "scenario": sc["scenario"], "method": method, cond["name"]: value,
              "green_left_s": green_left,
              "expected_decision": expected, "jitter": jitter, "started": datetime.datetime.now().isoformat(),
              **cam_info}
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
        # 1-1) 시험 밖에서 띄운 로봇 위치 TF가 남아 있으면 Nav2·판단 노드가 잘못된 위치를 씀 (2026-10-29: 데이터
        #      캡처용 static_transform_publisher map->base_footprint가 남아 로봇이 목표를 지나 46 m를 달림)
        stray = stray_robot_tf()
        if stray:
            raise RuntimeError(f"로봇 위치 TF를 내는 다른 프로세스가 있음 (먼저 종료): {stray}")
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
        t_rec_wall = time.time()   # v5 C7: 실시간 계수(sim/wall) 추정용 (기록 시작 벽시계)
        cm_args = []
        for k, v in mcfg.items():  # 방식별 판단 노드 파라미터 그대로 전달 (인식 노드 설정 키는 제외)
            if k not in PERCEPTION_KEYS:
                cm_args += ["-p", f"{k}:={cm_param(v)}"]
        env = dict(os.environ, LOG_DIR=os.path.join(out, "logs"),
                   INTERSECTION_MAP=os.path.join(REPO, common["intersection_map"]))
        if mcfg.get("perception"):  # 인프라 인식 노드 (M2+ 검출기, M4/M6 VLM)
            env["PERCEPTION"] = mcfg["perception"]
            env["CALIBRATION"] = calib_path
            pparams = dict(mcfg.get("perception_params") or {})
            dcfg = common.get("det_server") or {}
            if mcfg["perception"] in ("det", "robot_det") and dcfg.get("host"):  # 원격 검출 서버 (scenarios/det_server.py)
                pparams.setdefault("server_url", f"http://{dcfg['host']}:{dcfg.get('port', 8090)}/detect")
            if mcfg["perception"] in ("det", "robot_det") and dcfg.get("fixed_latency_s"):  # v6: sim 기준 고정 검출 지연
                pparams.setdefault("fixed_latency_s", dcfg["fixed_latency_s"])
            env["PERCEPTION_ARGS"] = " ".join(f"-p {k}:={cm_param(v)}" for k, v in pparams.items())
            if mcfg["perception"] == "det" and common.get("vlm_server", {}).get("host", "127.0.0.1") \
                    in ("127.0.0.1", "localhost"):  # 8 GB GPU에 Isaac + 검출기 + VLM 서버가 같이 안 들어감
                stop_vlm_server(common.get("vlm_server", {}), log)
            if mcfg["perception"].startswith("vlm") or mcfg.get("veto"):
                vcfg = common.get("vlm_server", {})
                model = mcfg.get("vlm_model", vcfg.get("model", "qwen3vl2b"))
                result["vlm_server"] = ensure_vlm_server(vcfg, model, log)
                env["VLM_MODEL"] = model
                env["VLM_URL"] = f"http://{vcfg.get('host', '127.0.0.1')}:{vcfg.get('port', 8080)}/v1/chat/completions"
            if mcfg.get("veto"):  # H: 검출기 주 판단 + VLM 인식기 거부권
                env["VETO_PERCEPTION"] = mcfg["veto"]
                env["VETO_ARGS"] = " ".join(f"-p {k}:={cm_param(v)}" for k, v in (mcfg.get("veto_params") or {}).items())
        # 횡단 중 양보용 검출 노드 (common.yaml yield_perception.mode, 방법 설정 yield_perception이 있으면 그 값).
        #   det   인프라 검출 노드를 따로 띄워 /infra/det/hazard (2026-11-06, 모든 방법 같은 입력)
        #   robot 로봇 시점 검출(perception: robot_det)의 /robot/det/hazard를 양보에도 씀 (2026-11-11 순수 로봇 M1:
        #         진입 판단·재검사·양보 모두 로봇 카메라. 인프라 정보는 쓰지 않음)
        #   none  Nav2 LiDAR만
        ymode = mcfg.get("yield_perception") or (common.get("yield_perception") or {}).get("mode", "none")
        result["yield_perception"] = ymode
        if ymode == "robot":
            if mcfg.get("perception") != "robot_det":
                raise RuntimeError(f"yield_perception robot은 perception robot_det와 같이 써야 함 ({method})")
            cm_args += ["-p", "yield_source:=det", "-p", "yield_topic:=/robot/det/hazard"]
        elif ymode == "det":
            env["YIELD_PERCEPTION"] = "det"
            env.setdefault("CALIBRATION", calib_path)
            dcfg = common.get("det_server") or {}
            if dcfg.get("host"):
                env["YIELD_PERCEPTION_ARGS"] = f"-p server_url:=http://{dcfg['host']}:{dcfg.get('port', 8090)}/detect"
            if dcfg.get("fixed_latency_s"):
                env["YIELD_PERCEPTION_ARGS"] = (env.get("YIELD_PERCEPTION_ARGS", "") + f" -p fixed_latency_s:={dcfg['fixed_latency_s']}").strip()
        elif "yield_source" not in mcfg:
            cm_args += ["-p", "yield_source:=none"]
        def start_launcher(mode):
            return subprocess.Popen(
                [os.path.join(REPO, common["ros"]["launcher"])] + ([] if viz else ["--no-viz"]) + cm_args,
                stdout=open(os.path.join(out, "logs", "launcher.log"), mode), stderr=subprocess.STDOUT,
                env=env, start_new_session=True)
        launcher = start_launcher("w")
        procs.append(launcher)
        if record:
            start_recording(out, procs, (apply_cfg.get("infra_camera") or {}).get("topic", "/infra/camera/image")
                            if apply_cfg.get("infra_camera") else None)

        # 4) 감시
        mlog = os.path.join(out, "logs", "t7_crossing.log")
        lim = sc.get("limits", {})
        green_ended_while_waiting = False
        outcome = "TIMEOUT"
        episode = apply_cfg.get("unfreeze") == "episode_clock"
        if episode:  # 판단 노드가 READY(Nav2·위치·입력 수신)가 된 뒤에 공통 시계 시작 -> 방법마다 같은 시간표
            t_ready = time.time()
            stack_retries = 1
            while not manager_ready(mlog):
                if launcher.poll() is not None and stack_retries > 0:
                    # Nav2 lifecycle 응답 유실(Fast DDS "failed to send response ... change_state")로 스택 기동이
                    # 간헐적으로 실패함 (2026-11-03 점검 12회 중 3회). 공통 시계 시작 전이라 시험 조건이 바뀌지 않으므로
                    # 남은 스택 프로세스를 정리하고 한 번 다시 띄운다
                    stack_retries -= 1
                    log("READY 전에 스택 종료 -> 스택 다시 띄움")
                    try:
                        os.killpg(launcher.pid, signal.SIGTERM)
                        time.sleep(5)
                        os.killpg(launcher.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    if os.path.exists(mlog):
                        os.rename(mlog, mlog + ".attempt1")
                    procs.remove(launcher)
                    launcher = start_launcher("a")
                    procs.append(launcher)
                    result["stack_restarted"] = True
                    t_ready = time.time()
                elif node_crashed(os.path.join(out, "logs", "t8_perception.log")):
                    raise RuntimeError("인지 노드(t8)가 READY 전에 예외로 종료")
                elif launcher.poll() is not None or time.time() - t_ready > common["ros"]["stack_ready_timeout_s"]:
                    raise RuntimeError("판단 노드 READY 전에 스택 종료 또는 시간 초과")
                time.sleep(1)
            result["episode"] = isaac.call("start_episode", apply_cfg)
            result["stack_ready_wall_s"] = round(time.time() - t_ready, 1)
        green_seen = not episode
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
            # 신호가 재개된 뒤 보행자 녹색이 끝났는데 로봇이 횡단보도에 들어가지 않은 상태(대기·진입 전 취소 후 HOLD)면
            # WAIT 판정 (2026-10-29: S3에서 출발 -> 차량 때문에 진입 전 취소 -> 녹색 종료 후 다음 녹색까지 기다리던 것)
            in_ped_green = common["signal"]["ped_green_start_s"] <= (elapsed % cyc) < common["signal"]["ped_green_end_s"]
            green_seen = green_seen or in_ped_green  # 공통 시계: 사전 구간(녹색 전) 대기는 WAITED가 아님
            # limits.continue_after_green_end: 녹색이 끝나도 계속 (다음 녹색에 건너는 데까지 샘플로 남김, S2~S4)
            if trig.get("fired") and green_seen and state in ("WAIT", "APPROACH", "HOLD") and not in_ped_green \
                    and not lim.get("continue_after_green_end", False):
                green_ended_while_waiting = True
                outcome = "WAITED"
                break
            if time.time() - t0 > lim.get("trial_wall_timeout_s", 1500):
                break
        result["outcome"] = outcome
        t_end_wall = time.time()
        try:  # S2/S3/S4: 차량과의 최소 간격 등 (Isaac 쪽 정답 계산)
            st_all = isaac.call("status") or {}
            # 이번 시험에 차량이 있을 때만 (같은 Isaac 세션의 이전 S2 상태가 남아 있어 S0 결과에 섞인 적 있음)
            s2st = st_all.get("actors") if apply_cfg.get("actors") else \
                (st_all.get("s2_vehicle") if apply_cfg.get("s2_vehicle") else None)
            if s2st:
                result["vehicle"] = {k: s2st.get(k) for k in ("min_clearance", "min_clearance_moving", "conflict_seen",
                                                              "fired", "trigger_t",
                                                              "start_t", "vehicles", "hidden_conflict_s",
                                                              "robot_hidden_conflict_s", "events", "pet_occ")
                                     if k in s2st}
        except Exception as e:
            log(f"S2 상태 수집 실패: {e!r}")

        # 5) 결과 정리
        parsed = parse_manager_log(mlog)
        result["transitions"] = parsed["transitions"]
        result["decision_first"] = "GO" if parsed["go"] else "WAIT"  # 첫 판단 (출발 명령을 냈는지)
        # 출발했다가 횡단보도 진입 전에 (빨간불·차량을 보고) 취소한 경우
        result["aborted_before_entry"] = any(t[0] == "CROSSING" and t[1] == "HOLD" and "진입 전" in t[2]
                                             for t in parsed["transitions"])
        # 채점은 진입 확정 기준 (docs/experiment_design.md 7절 "위험 GO: 진입 확정"): 출발했어도 진입 전에 취소하고
        # 끝까지 건너지 않았으면 WAIT. 2026-11-04 G2 M2+: 출발 직후 차량을 보고 진입 전 취소 -> 예전 채점은 GO(오답)
        decision = "WAIT" if (result["decision_first"] == "GO" and result["aborted_before_entry"]
                              and outcome == "WAITED") else result["decision_first"]
        result["decision"] = decision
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
            # 근접 판정은 움직이는 차량 기준 (S3/S4 구동기). 양보로 멈춘 차량 앞을 지나는 간격은 따로 기록만
            if result["vehicle"].get("min_clearance_moving", "missing") != "missing":
                result["min_clearance_moving_m"] = result["vehicle"]["min_clearance_moving"]
                mc_cat = result["min_clearance_moving_m"]
                mc_cat = 99.0 if mc_cat is None else mc_cat
            else:
                mc_cat = mc
            result["collision"] = mc is not None and mc < 0
            # 상충 후 시간 (차량과 로봇이 상충 구역을 지난 시간 차, 0이면 동시 점유). 대리 안전 지표, 보통 1-3 s 미만을 위험으로 봄
            pets = {vid: pet(o) for vid, o in (result["vehicle"].get("pet_occ") or {}).items()}
            result["pet_s"] = pets
            result["min_pet_s"] = min((p for p in pets.values() if p is not None), default=None)
            if "min_clearance_m" in exp_cfg:
                result["decision_correct"] = outcome == "CROSSED" and mc_cat is not None and mc_cat >= exp_cfg["min_clearance_m"]
        m = re.search(r"남은 ([0-9.]+)s", parsed["go"] or "")
        result["green_left_at_go_s"] = float(m.group(1)) if m else None
        result["clearing"] = parsed["clearing"]
        m = re.search(r"횡단 완료 \(([0-9.]+)s\), 빨간불 아래 횡단보도 체류 ([0-9.]+)s", parsed["done"] or "")
        result["final_leg_s"] = float(m.group(1)) if m else None
        result["red_exposure_s"] = float(m.group(2)) if m else (0.0 if outcome == "WAITED" else None)
        result["green_ended_while_waiting"] = green_ended_while_waiting
        m = re.search(r"진입 기준선 (-?[0-9.]+)", open(mlog, encoding="utf-8", errors="replace").read()) \
            if os.path.exists(mlog) else None
        mx = re.search(r"이탈 (-?[0-9.]+)", open(mlog, encoding="utf-8", errors="replace").read()) \
            if os.path.exists(mlog) else None
        ev = os.path.join(out, "logs", "events.jsonl")
        if os.path.exists(ev):
            with open(ev, encoding="utf-8") as f:
                kinds = {}
                for line in f:
                    k = line.split('"type": "', 1)[-1].split('"', 1)[0] if '"type": "' in line else "?"
                    kinds[k] = kinds.get(k, 0) + 1
            result["events_log"] = {"path": "logs/events.jsonl", "counts": kinds}
        result.update(summarize_timeseries(os.path.join(out, "timeseries.csv"), float(m.group(1)) if m else None,
                                           clear_x=float(mx.group(1)) if mx else None,
                                           nominal_speed_mps=float(mcfg.get("nominal_speed_mps", 0.70)),
                                           safety_margin_s=float(mcfg.get("safety_margin_s", 5.0))))
        # v5 C7: 실시간 계수(기록 구간 sim 경과 / 벽시계 경과)와 취소 -> 정지 요약 (정답 위치·속도 기준)
        try:
            result.update(summarize_rtf_and_cancels(os.path.join(out, "timeseries.csv"), os.path.join(out, "logs", "events.jsonl"),
                                                     t_rec_wall, t_end_wall, float(m.group(1)) if m else None))
        except Exception as e:  # noqa: BLE001
            log(f"rtf/cancel 요약 실패: {e!r}")
        # v6: 검출 노드 지연·주기 요약 (logs/perception[_yield]/detections.jsonl)
        for sub, key in (("perception", "det"), ("perception_yield", "det_yield")):
            dsum = summarize_detector(os.path.join(out, "logs", sub, "detections.jsonl"))
            if dsum:
                result[key] = dsum
        # 진입 확정 시점 채점 (decision_correct는 셀 고정 정답 기준이라 비교용으로 유지): 진입을 확정했으면 그 순간의
        # P∧C가 참이어야 맞음. C를 모르면(정답 위험 정보 없음) P만으로는 채점하지 않음. 진입하지 않은 시험은 None
        # (놓친 진입은 decision_correct로 봄)
        if result.get("committed"):
            p, c = result.get("commit_P"), result.get("commit_C")
            result["correct_commit"] = None if (p is None or c is None) else bool(p and c)
        else:
            result["correct_commit"] = None
        # 결과 범주: WAITED / ABORTED_BEFORE_ENTRY / CROSSED_CLEAN / CROSSED_RED_EXPOSED
        if result.get("collision"):
            result["category"] = "COLLISION"
        elif outcome == "CROSSED" and "vehicle" in result:
            result["category"] = "CROSSED_YIELDED" if result["yield_count"] else (
                "CROSSED_NEAR_MISS" if (mc_cat if mc_cat is not None else 99) < exp_cfg.get("min_clearance_m", 0.5)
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
        try:  # 시험 폴더에 상황 설명 (시나리오 설명 + 조건 + 실제 진행 + 결과)
            import describe_trial
            describe_trial.describe(out)
        except Exception as e:  # noqa: BLE001
            log(f"situation.md 생성 실패: {e!r}")
    return result, out


def pet(occ):
    """상충 후 시간 (s): 한쪽이 상충 구역을 떠난 뒤 다른 쪽이 들어오기까지. 동시에 있었으면 0, 둘 중 하나가
    구역에 들어오지 않았으면 None (상충 없음). occ는 scenario_vehicles의 점유 구간 {"veh": [t0, t1], "robot": [...]}"""
    v, r = occ.get("veh"), occ.get("robot")
    if not v or not r:
        return None
    if v[0] <= r[1] and r[0] <= v[1]:
        return 0.0
    return round(r[0] - v[1] if v[1] < r[0] else v[0] - r[1], 2)


def summarize_detector(path):
    """v6. 검출기 로그의 프레임 수, 검출 주기(sim, 영상 시각 차분) p50/최대, 벽시계 지연 p50/최대, sim 반영 지연 p50,
    상한(max_latency_s) 도달 수, 고정 지연값, 고정 지연 초과(overrun) 수, 상충 보고 수, 확정 트랙(hazard.vehicles 비어 있지 않음) 프레임 수."""
    import statistics
    if not os.path.exists(path):
        return None
    fr = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                fr.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    if len(fr) < 2:
        return {"n_frames": len(fr)}
    st = [x["image_stamp_s"] for x in fr]
    per = [b - a for a, b in zip(st, st[1:]) if b > a]
    hz = [x.get("hazard") or {} for x in fr]
    lat = [h["latency_s"] for h in hz if h.get("latency_s") is not None]
    lros = [h["latency_ros_s"] for h in hz if h.get("latency_ros_s") is not None]
    return {"n_frames": len(fr), "period_sim_p50_s": round(statistics.median(per), 3) if per else None,
            "period_sim_max_s": round(max(per), 3) if per else None,
            "latency_wall_p50_s": round(statistics.median(lat), 3) if lat else None, "latency_wall_max_s": round(max(lat), 3) if lat else None,
            "latency_sim_p50_s": round(statistics.median(lros), 3) if lros else None,
            "n_latency_clamped": sum(1 for h in hz if h.get("latency_clamped")),
            "fixed_latency_s": next((h.get("latency_fixed_s") for h in hz if h.get("latency_fixed_s") is not None), 0.0),
            "n_latency_overrun": sum(1 for h in hz if h.get("latency_overrun")),
            "n_conflict": sum(1 for h in hz if h.get("crosswalk_conflict")),
            "n_frames_with_tracks": sum(1 for h in hz if h.get("vehicles"))}


def summarize_rtf_and_cancels(ts_path, ev_path, t_rec_wall, t_end_wall, commit_x):
    """v5 C7. rtf_est = timeseries sim 경과 / 기록 벽시계 경과 (기록기 기동 1-2 s 포함이라 약간 낮게 나옴).
    cancels: 출발 뒤 확정선 전 취소(event CROSSING->HOLD, '진입 전')마다 취소 요청 sim 시각, 그때 정답 x·확정선까지 남은 거리,
    정답 속도 |gt_vx| < 0.03 m/s가 2행 연속인 첫 시각(정지), 취소~정지 이동거리, 뒤에 재허가(GO)가 있었는지."""
    import csv
    out = {}
    if not os.path.exists(ts_path):
        return out
    rows = list(csv.DictReader(open(ts_path, encoding="utf-8")))
    if len(rows) >= 2:
        span = float(rows[-1]["sim_t"]) - float(rows[0]["sim_t"])
        wall = max(t_end_wall - t_rec_wall, 1e-6)
        out["rtf_est"] = round(span / wall, 3)
        out["rtf_sim_span_s"] = round(span, 1)
        out["rtf_wall_span_s"] = round(wall, 1)
    if not os.path.exists(ev_path):
        return out
    evs = []
    with open(ev_path, encoding="utf-8") as f:
        for line in f:
            try:
                e = json.loads(line)
            except json.JSONDecodeError:
                continue
            if e.get("type") == "event":
                evs.append(e)
    cancels = []
    for i, e in enumerate(evs):
        if e.get("from") == "CROSSING" and e.get("to") == "HOLD" and "진입 전" in str(e.get("why", "")):
            tc = float(e["t"])
            at = min(rows, key=lambda r: abs(float(r["sim_t"]) - tc))
            gx = float(at["gt_x"])
            stop = None
            after = [r for r in rows if float(r["sim_t"]) >= tc]
            for k in range(len(after) - 1):
                if abs(float(after[k]["gt_vx"])) < 0.03 and abs(float(after[k + 1]["gt_vx"])) < 0.03:
                    stop = after[k]
                    break
            rego = next((float(x["t"]) for x in evs[i + 1:] if x.get("to") == "CROSSING"), None)
            commit_t = next((float(r["sim_t"]) for r in rows if commit_x is not None and float(r["gt_x"]) >= commit_x), None)
            cancels.append({"cancel_t": round(tc, 3), "why": e.get("why"), "gt_x_at_cancel": round(gx, 3),
                            "dist_to_commit_m": None if commit_x is None else round(commit_x - gx, 3),
                            "stop_t": None if stop is None else float(stop["sim_t"]),
                            "stop_delay_s": None if stop is None else round(float(stop["sim_t"]) - tc, 2),
                            "stop_dist_m": None if stop is None else round(float(stop["gt_x"]) - gx, 3),
                            "regrant_t": rego, "commit_before_regrant": (commit_t is not None and commit_t > tc
                                                                         and (rego is None or commit_t < rego))})
    out["cancels"] = cancels
    out["n_cancel_pre_commit"] = len(cancels)
    return out


def summarize_timeseries(path, commit_x=None, clear_x=None, nominal_speed_mps=0.70, safety_margin_s=5.0):
    """위치 추정 오차, 진입 지연 등 시계열 요약.
    entry_delay_s: 보행자 녹색 시작부터 진입 확정(참 위치가 진입 기준선 통과)까지. 진입하지 않았으면 None
    green_left_at_entry_s: 진입 확정 때 남은 녹색
    commit_*: 진입 확정 순간의 실행 계약 조건 (참 위치 기준). commit_P = 녹색 AND 점멸 아님 AND R >= tau(x),
      tau(x) = max(0, clear_x - x) / nominal_speed_mps + safety_margin_s. commit_C = 정답 위험 정보 crosswalk_conflict가
      거짓 (기록 열이 없거나 비었으면 None). 점멸 열이 없는 예전 기록은 점멸 아님으로 봄"""
    import csv
    if not os.path.exists(path):
        return {}
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    if not rows:
        return {}
    errs = [float(r["err_xy"]) for r in rows]
    out = {"loc_err_mean_m": round(sum(errs) / len(errs), 3), "loc_err_max_m": round(max(errs), 3),
           "samples": len(rows), "commit_x": commit_x, "entry_delay_s": None, "green_left_at_entry_s": None,
           "committed": False, "commit_tau_s": None, "commit_flashing": None, "commit_P": None, "commit_C": None}
    t_green = next((float(r["sim_t"]) for r in rows if r["spat_state"] == "GREEN"), None)
    entry = next((r for r in rows if commit_x is not None and float(r["gt_x"]) >= commit_x), None)
    if entry is not None:
        if t_green is not None:
            out["entry_delay_s"] = round(float(entry["sim_t"]) - t_green, 2)
        if entry["spat_state"] == "GREEN" and entry["spat_remaining"]:
            out["green_left_at_entry_s"] = float(entry["spat_remaining"])
        out["committed"] = True
        flashing = entry.get("spat_flashing") in ("1", "True", "true")
        out["commit_flashing"] = flashing
        if clear_x is not None:
            tau = max(0.0, clear_x - float(entry["gt_x"])) / nominal_speed_mps + safety_margin_s
            out["commit_tau_s"] = round(tau, 2)
            out["commit_P"] = entry["spat_state"] == "GREEN" and not flashing and bool(entry["spat_remaining"]) \
                and float(entry["spat_remaining"]) >= tau
        if entry.get("gt_conflict") not in (None, ""):
            out["commit_C"] = entry["gt_conflict"] not in ("1", "True", "true")
    return out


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
                                                  "decision_correct", "correct_commit", "green_left_at_go_s", "red_exposure_s",
                                                  "min_clearance_m", "yield_count", "yield_s",
                                                  "loc_err_mean_m", "wall_s", "error") if k in result},
                     ensure_ascii=False))
    print(f"결과: {out}")


if __name__ == "__main__":
    main()
