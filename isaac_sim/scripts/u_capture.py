"""
U 셀(의미 상태) 오프라인 탐침용 장면 캡처 (2026-11-14). Isaac 안에서 exec로 실행 (MCP execute_script):
    exec(open('/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts/u_capture.py').read())
    setup_camera_v3(); place({"statics": [...]}); capture("/path/out.png", (1920, 1080)); capture_robot(...)
교차로 카메라는 v3 시점(configs/infra_camera_dero_v3.yaml)으로 맞추고, Replicator render product로 원하는 해상도로 찍는다.
"""
import os
import time

import omni.kit.app
import omni.usd
import yaml
from pxr import Gf, UsdGeom

REPO = "/home/tupa/infra_vlm_isaacsim"
SCRIPTS = f"{REPO}/isaac_sim/scripts"
INFRA_CAM = "/World/Infrastructure/Cameras/IntersectionCamera"


def _sv():
    ns = {"__name__": "lib"}
    p = f"{SCRIPTS}/scenario_vehicles.py"
    exec(compile(open(p, encoding="utf-8").read(), p, "exec"), ns)
    return ns


def setup_camera_v3(view=f"{REPO}/configs/infra_camera_dero_v3.yaml"):
    v = yaml.safe_load(open(view, encoding="utf-8"))
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(INFRA_CAM)
    t = prim.GetAttribute("xformOp:translate")
    t.Set(type(t.Get())(*v["translate"]))
    o = prim.GetAttribute("xformOp:orient")
    w, x, y, z = v["orient_wxyz"]
    o.Set(type(o.Get())(w, x, y, z))
    cam = UsdGeom.Camera(prim)
    cam.GetFocalLengthAttr().Set(float(v["focal_length_mm"]))
    ha = float(v["horizontal_aperture_mm"])
    W, H = v["image_size"]
    cam.GetHorizontalApertureAttr().Set(ha)
    cam.GetVerticalApertureAttr().Set(ha * H / W)
    return v["translate"]


def place(cfg):
    sv = _sv()
    sv["place_statics"](cfg)
    return [c.GetName() for c in omni.usd.get_context().get_stage().GetPrimAtPath(sv["STATICS_ROOT"]).GetChildren()]


def capture(out_path, size=(1920, 1080), camera=INFRA_CAM, warmup=40):
    """활성 뷰포트를 camera로 돌리고 해상도를 size로 바꿔 capture_viewport_to_file로 한 장 저장
    (Kit 안에서는 Replicator rgb annotator가 채워지지 않아 뷰포트 캡처를 씀; capture_intersection_camera.py와 같은 경로)."""
    import omni.kit.viewport.utility as vp_util
    app = omni.kit.app.get_app()
    vp = vp_util.get_active_viewport()
    prev_cam, prev_res = str(vp.get_active_camera()), tuple(vp.get_texture_resolution())
    vp.set_active_camera(camera)
    vp.set_texture_resolution(tuple(int(v) for v in size))
    for _ in range(warmup):
        app.update()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    if os.path.exists(out_path):
        os.remove(out_path)
    vp_util.capture_viewport_to_file(vp, file_path=out_path)
    for _ in range(warmup):
        app.update()
        if os.path.exists(out_path) and os.path.getsize(out_path) > 0:
            break
    ok = os.path.exists(out_path)
    # 뷰포트를 원래 해상도·카메라로 되돌림: 1080p 뷰포트를 켜 둔 채 시험(1080p HD 그래프 + 로봇 카메라)을 돌리면 GPU 메모리(8 GB)가
    # 모자라 Isaac이 죽음 (2026-11-14 16:39 vkAllocateMemory 실패)
    vp.set_texture_resolution(prev_res)
    vp.set_active_camera(prev_cam)
    return out_path, ok, prev_cam, prev_res


# ---------------------------------------------------------------------------------------------------------------------
# 탐침 장면 묶음 (2026-11-14): 셀 x 조건 x 반복, 시드 난수로 위치·방향을 조금씩 바꿔 교차로 카메라(1080p, 360p)와 로봇 카메라로 저장
PEOPLE = ("/home/tupa/SpotATS_ws/ATS_IsaacSim/Main/ATS_Enviroment/"
          "omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/Isaac/People/Characters/")
SIGNS = f"{REPO}/assests/signs"
ROBOT_CAM = ("/World/Delivery_Robot/base_footprint/camera_mount/zed2i_camera_link/zed2i_camera_center/"
             "zed2i_left_camera_frame/left_camera")
BOXES_BLOCK = [(0.0, 5.3, 10), (0.1, 5.95, -15), (-0.1, 6.6, 25), (0.05, 7.25, 5)]        # s_static.yaml S3
BOXES_SIDE = [(-1.0, 5.15, 10), (-0.35, 5.15, -15), (0.3, 5.15, 25), (0.95, 5.15, 5)]    # s_static.yaml S4
LABELS = {("U1", "closed"): "closed", ("U1", "caution"): "open",
          ("U1b", "out"): "closed", ("U1b", "ok"): "open",          # 보행 신호등 고장(횡단 금지·우회로) / 점검 완료(정상 이용)
          ("U2", "stop"): "controlled_stop", ("U2", "slow"): "controlled_go", ("U2", "go"): "controlled_go",
          ("U3", "block"): "closed", ("U3", "side"): "open"}


def joint_world(prim, joint_name):
    """사람 자산의 관절(마지막 이름) 월드 위치. 자세(PoseAnim)를 반영."""
    from pxr import UsdSkel, Usd
    skels = [p for p in Usd.PrimRange(prim) if p.IsA(UsdSkel.Skeleton)]
    if not skels:
        return None
    cache = UsdSkel.Cache()
    q = cache.GetSkelQuery(UsdSkel.Skeleton(skels[0]))
    joints = list(q.GetJointOrder())
    idx = [i for i, j in enumerate(joints) if j.split("/")[-1] == joint_name]
    if not idx:
        return None
    xforms = q.ComputeJointWorldTransforms(UsdGeom.XformCache(Usd.TimeCode.Default()))   # 월드 좌표 (뼈대 루트 변환 포함)
    return list(xforms[idx[0]].ExtractTranslation())


def scene_statics(cell, cond, rng):
    """셀·조건별 정지 물체 목록 (world 좌표). rng로 위치·방향 흔듦."""
    j = lambda a, b: rng.uniform(a, b)
    if cell == "U1":
        # 주의: 실행 중인 Isaac이 읽은 그림 파일을 덮어쓰면 텍스처 재로딩 중 Isaac이 죽는다 (2026-11-14). 그림을 바꾸면 이름에 버전을 붙인다
        tex = f"{SIGNS}/{'closed_v3' if cond == 'closed' else 'caution_v2'}.png"
        return [{"id": "U1_board", "shape": "board", "x": 3.9 + j(-0.3, 0.3), "y": 7.75 + j(-0.15, 0.15),
                 "yaw_deg": j(-25, 25), "width": 0.8, "height": 0.6, "texture": tex}]   # 북쪽 모서리 (경로에서 0.5 m 이상)
    if cell == "U1b":
        tex = f"{SIGNS}/{'signal_out_v2' if cond == 'out' else 'signal_ok_v1'}.png"
        return [{"id": "U1b_board", "shape": "board", "x": 3.9 + j(-0.3, 0.3), "y": 7.75 + j(-0.15, 0.15),
                 "yaw_deg": j(-25, 25), "width": 0.8, "height": 0.6, "texture": tex}]
    if cell == "U2":
        tex = f"{SIGNS}/{cond}_paddle.png"      # stop / go (slow는 v1 탐침에서 정지로 읽혀 교체, 2026-11-14)
        return [{"id": "U2_person", "shape": "person", "x": 3.6 + j(-0.3, 0.3), "y": 7.3 + j(-0.3, 0.2),
                 "yaw_deg": j(-20, 20), "asset": f"{PEOPLE}female_adult_police_02/female_adult_police_02.usd",
                 "pose": "stand"},
                {"id": "U2_paddle", "shape": "paddle", "x": 0.0, "y": 0.0, "yaw_deg": 0.0,
                 "front_texture": tex, "back_texture": tex, "base_z": 0.0, "top_z": 1.9, "_at_hand": "R_Hand"}]
    if cell == "U3":
        src = BOXES_BLOCK if cond == "block" else BOXES_SIDE
        return [{"id": f"U3_box{i}", "shape": "box", "x": x + j(-0.15, 0.15), "y": y + j(-0.1, 0.1),
                 "size": [0.5, 0.5, 0.4], "yaw_deg": yaw + j(-15, 15)} for i, (x, y, yaw) in enumerate(src)]
    raise ValueError(cell)


def probe_signs(out_dir, sign_ids, reps=10, seed=20261115, size=(1920, 1080), signs_dir=f"{REPO}/assests/signs_v2"):
    """M5 v2 표지 집합 탐침 (2026-11-15): signs_v2/<id>.png를 북동쪽 모서리 입간판에 붙여 교차로 카메라 1080p로 찍는다.
    정답은 signs_v2/index.tsv의 answer(BLOCK/PASS). 같은 반복 번호는 모든 표지에서 같은 위치·방향."""
    import csv
    import json
    import random
    sv = _sv()
    stage = omni.usd.get_context().get_stage()
    answers = {r["id"]: r["answer"] for r in csv.DictReader(open(os.path.join(signs_dir, "index.tsv"), encoding="utf-8"), delimiter="\t")}
    os.makedirs(os.path.join(out_dir, "images"), exist_ok=True)
    index = open(os.path.join(out_dir, "index.jsonl"), "a", encoding="utf-8")
    setup_camera_v3()
    n = 0
    for sid in sign_ids:
        for rep in range(1, reps + 1):
            rng = random.Random(f"{seed}|{rep}")
            j = lambda a, b: rng.uniform(a, b)
            statics = [{"id": "V2_board", "shape": "board", "x": 3.9 + j(-0.3, 0.3), "y": 7.75 + j(-0.15, 0.15),
                        "yaw_deg": j(-25, 25), "width": 0.8, "height": 0.6, "texture": f"{signs_dir}/{sid}.png"}]
            root = stage.GetPrimAtPath(sv["STATICS_ROOT"])
            if root.IsValid():
                for c in list(root.GetChildren()):
                    stage.RemovePrim(c.GetPath())
            sv["place_statics"]({"statics": statics})
            for _ in range(5):
                omni.kit.app.get_app().update()
            rel = f"images/{sid}_rep{rep}_infra{size[1]}.png"
            capture(os.path.join(out_dir, rel), size, camera=INFRA_CAM)
            index.write(json.dumps({"cell": sid, "cond": answers[sid], "rep": rep, "label": answers[sid],
                                    "res": f"infra{size[1]}", "path": rel,
                                    "statics": [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in s.items()}
                                                for s in statics]}, ensure_ascii=False) + "\n")
            index.flush()
            n += 1
    index.close()
    return n


def probe_scenes(out_dir, cells=("U1", "U2", "U3"), reps=10, seed=20261114, sizes=((1920, 1080), (640, 360)),
                 robot_cam=True, robot_size=(1280, 720)):
    import json
    import random
    sv = _sv()
    stage = omni.usd.get_context().get_stage()
    os.makedirs(os.path.join(out_dir, "images"), exist_ok=True)
    index = open(os.path.join(out_dir, "index.jsonl"), "a", encoding="utf-8")
    setup_camera_v3()
    conds = {"U1": ("closed", "caution"), "U1b": ("out", "ok"), "U2": ("stop", "go"), "U3": ("block", "side")}
    n = 0
    for cell in cells:
        for cond in conds[cell]:
            for rep in range(1, reps + 1):
                rng = random.Random(f"{seed}|{cell}|{rep}")        # 조건 쌍은 같은 난수 (같은 위치, 뜻만 다름)
                statics = scene_statics(cell, cond, rng)
                # 이전 장면의 물체를 모두 지움 (같은 id라도 그림이 바뀌므로 다시 만든다)
                root = stage.GetPrimAtPath(sv["STATICS_ROOT"])
                if root.IsValid():
                    for c in list(root.GetChildren()):
                        stage.RemovePrim(c.GetPath())
                sv["place_statics"]({"statics": [s for s in statics if "_at_hand" not in s]})
                for s in statics:
                    if "_at_hand" in s:
                        person = stage.GetPrimAtPath(f"{sv['STATICS_ROOT']}/U2_person")
                        hand = joint_world(person, s["_at_hand"])
                        if hand:
                            s["x"], s["y"], s["base_z"] = hand[0], hand[1], max(0.0, hand[2] - 0.05)
                            s["top_z"] = hand[2] + 1.0
                        else:
                            s["x"], s["y"] = statics[0]["x"] + 0.2, statics[0]["y"] - 0.4
                        s["yaw_deg"] = statics[0]["yaw_deg"]
                        sv["place_statics"]({"statics": [t for t in statics if "_at_hand" not in t] + [
                            {k: v for k, v in s.items() if k != "_at_hand"}]})
                for _ in range(5):
                    omni.kit.app.get_app().update()
                label = LABELS[(cell, cond)]
                shots = [(f"infra{h}", INFRA_CAM, (w, h)) for (w, h) in sizes]
                if robot_cam:
                    shots.append(("robot", ROBOT_CAM, robot_size))
                for tag, cam, size in shots:
                    rel = f"images/{cell}_{cond}_rep{rep}_{tag}.png"
                    capture(os.path.join(out_dir, rel), size, camera=cam)
                    index.write(json.dumps({"cell": cell, "cond": cond, "rep": rep, "label": label, "res": tag,
                                            "path": rel, "statics": [{k: (round(v, 3) if isinstance(v, float) else v)
                                                                      for k, v in s.items() if k != "_at_hand"}
                                                                     for s in statics]}, ensure_ascii=False) + "\n")
                    index.flush()
                    n += 1
    index.close()
    return n
