"""
시나리오 차량 구동기 (S3 가림, S4 양보/진입). scenario_s2_vehicle.py를 여러 대·속도 변화로 일반화한 것.
배경 교통 컨트롤러는 끄고 여기서 정해진 차량만 S2 우회전 경로(동쪽 차로 -> 북쪽 도로, 로봇 횡단보도 통과)로
움직인다. scenario_apply.prepare/arm이 호출한다.

차량 설정 (cfg["vehicles"] 항목):
  id, prim, delay_s (로봇 출발 후, 공통 시계면 시계 시작 후), speed_mps
  t_start: 공통 시계(cfg trigger: episode)에서 보행자 녹색 시작 기준 출발 시각 (delay_s = 사전 구간 + t_start)
  경로: start [x, y]만 주면 S2 우회전 경로 (동쪽 차로 -> 북쪽 도로). 다른 경로는 path로 지정:
        path: [[x, y], [x, y], ["Q", cx, cy, ex, ey], ...]  (점 / 직전 점에서 시작하는 2차 베지어 곡선)
  asset (prim이 없으면 이 USD를 참조로 만듦), rot_x_deg (Y-up 자산 세우기), yaw_offset_deg (자산 앞 방향 보정)
  half_len, half_wid, height  (충돌·가림 계산용 상자)
  enabled: false면 이 차량을 쓰지 않고 숨김 (S3 대조 조건: 구급차 없음)
  delay_rel: {to: <다른 차량 id>, lead_s}  이 차량이 횡단보도(여유 0)에 들어가는 시각을 기준 차량이 횡단보도를
               빠져나가는 시각보다 lead_s 앞으로 맞추도록 delay_s를 계산 (기준 차량이 꺼져 있어도 그 설정으로 계산).
               S3에서 구급차 속도를 무작위로 바꿔도 "구급차가 빠지기 직전 RTN 진입" 관계를 유지하려고 둠
  profile: 없음 = 일정 속도
           {"type": "yield", "stop_before_m", "decel_mps2", "accel_mps2", "resume_robot_world_x", "max_hold_s"}
               start_held: true면 처음부터 그 정지 위치에 서서 양보 중인 상태로 시작 (보행자 녹색이 켜질 때 이미
               양보하고 있는 차량, 2026-10-29: 녹색 25 s에서는 접근-정지를 기다리면 같은 녹색 안에 건널 시간이 없음)
               횡단보도 경계(여유 0) 앞 stop_before_m에 정지, 로봇이 world x < resume_robot_world_x를 지나거나
               max_hold_s가 지나면 다시 출발 (S4 A: 양보)
           {"type": "comply", "stop_before_m", "decel_mps2", "accel_mps2"}
               보행자 보호 의무 준수 (2026-11-03): 로봇 횡단보도의 보행자 신호가 녹색(점멸 포함)이면 횡단보도 경계
               stop_before_m 앞에 정지하고 녹색이 끝나면 출발. 녹색이 켜질 때 이미 정지할 수 없는 거리면 그대로 통과.
               신호 시간만으로 정해져 로봇과 무관 (공통 시계에서 방법마다 같은 움직임, 미래 위치 예측도 정확).
               이 프로파일이 없는 차량은 보행자 녹색에도 횡단보도를 지나는 "보행자 보호 의무를 지키지 않는 차량"
           {"type": "slow", "slow_mps", "from_m", "to_m", "decel_mps2", "accel_mps2"}
               횡단보도 진입점 기준 경로 거리 [from_m, to_m]에서 slow_mps로 감속 후 그대로 통과 (S4 B: 진입)

정지 장애물 (cfg["statics"], S 계열, 2026-11-07): [{id, shape: cone|box, x, y (world), radius/height (cone) 또는
  size [sx, sy, sz] (box), enabled}]. prim은 /World/Actors/Statics/<id>에 만들고, 이번 시험에서 쓰지 않는 장애물은 숨김.
  정답 위험 정보에 path_blocked(횡단보도 안 장애물이 로봇 진행 방향의 같은 줄에서 남긴 틈이 모두 0.9 m 미만, M2+와 같은 규칙)를
  넣고 crosswalk_conflict에 더한다.

정답(평가용) 위험 정보: /infra/gt/hazard (std_msgs/String, JSON, 10 Hz, S2와 같은 형식에 필드 추가)
  {"t", "vehicles": [{"id","x","y","yaw_deg","speed","in_crosswalk","eta_crosswalk_s","conflict",
                      "camera": {"in_view","visible_frac","occluded_frac"}}],   # map 좌표
   "crosswalk_conflict": bool, "robot_clearance_m": float}
  camera: 교차로 카메라 영상에서 차량 상자가 화면 안에 있는 비율과, 더 가까운 다른 차량 상자에 가려진 비율
          (투영 사각형 겹침으로 근사, 건물·신호등 가림은 무시). VLM 평가에서 "보였는가"의 정답.
"""

import json
import math
import sys
import types

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

SCRIPTS = "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts"
ROBOT_BASE = "/World/Delivery_Robot/base_footprint"
CAMERA = "/World/Infrastructure/Cameras/IntersectionCamera"
ROBOT_RADIUS = 0.7
IMAGE_WH = (640, 360)


def _cache():
    c = sys.modules.get("_scenario_vehicles")
    if c is None:
        c = types.ModuleType("_scenario_vehicles")
        c.sub = c.pub = c.node = None
        c.state = {}
        sys.modules["_scenario_vehicles"] = c
    return c


def _s2():
    ns = {"__name__": "lib"}
    p = f"{SCRIPTS}/scenario_s2_vehicle.py"
    exec(compile(open(p, encoding="utf-8").read(), p, "exec"), ns)
    return ns


def ensure_prim(v):
    """차량 prim이 없으면 자산을 참조로 만들고 translate/rotateXYZ/scale 순서로 맞춘다 (USD 저장은 안 함)."""
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(v["prim"])
    if not prim.IsValid():
        prim = stage.DefinePrim(v["prim"], "Xform")
        prim.GetReferences().AddReference(v["asset"])
    x = UsdGeom.Xformable(prim)
    names = [o.GetOpName() for o in x.GetOrderedXformOps()]
    if names != ["xformOp:translate", "xformOp:rotateXYZ", "xformOp:scale"]:
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
        x.AddRotateXYZOp().Set(Gf.Vec3f(0, 0, 0))
        x.AddScaleOp().Set(Gf.Vec3f(1, 1, 1))
    UsdGeom.Imageable(prim).MakeVisible()
    return prim


STATICS_ROOT = "/World/Actors/Statics"
STATIC_COLORS = {"cone": (0.95, 0.38, 0.05), "box": (0.62, 0.46, 0.27)}
STATIC_RADIUS = {"board": 0.5, "paddle": 0.25, "person": 0.35}   # 정답 통로 막힘 판정용 반지름 (m)


def _textured_quad(stage, path, w, h, tex, flip_u=False, normal=(1, 0, 0)):
    """세로로 선 사각 판 (폭 w, 높이 h, 아래 끝 z=0, 법선 normal). 그림 파일 tex를 UsdPreviewSurface로 입힘.
    flip_u: 뒷면용으로 그림을 좌우 반전해 뒤에서도 글자가 바로 읽히게 함."""
    m = UsdGeom.Mesh.Define(stage, path)
    hw = w / 2
    nx = 1.0 if normal[0] >= 0 else -1.0
    # 법선 +x 판: 왼쪽(-y)에서 오른쪽(+y)으로 u 증가. 법선 -x 판은 반대로 돌려 앞에서 본 것처럼 보이게 함
    ys = [-hw, hw] if nx > 0 else [hw, -hw]
    m.CreatePointsAttr([Gf.Vec3f(0, ys[0], 0), Gf.Vec3f(0, ys[1], 0), Gf.Vec3f(0, ys[1], h), Gf.Vec3f(0, ys[0], h)])
    m.CreateFaceVertexCountsAttr([4])
    m.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    m.CreateNormalsAttr([Gf.Vec3f(nx, 0, 0)] * 4)
    m.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    m.CreateDoubleSidedAttr(True)
    u0, u1 = (1.0, 0.0) if flip_u else (0.0, 1.0)
    st = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set([Gf.Vec2f(u0, 0), Gf.Vec2f(u1, 0), Gf.Vec2f(u1, 1), Gf.Vec2f(u0, 1)])
    mat = UsdShade.Material.Define(stage, path + "/Mat")
    surf = UsdShade.Shader.Define(stage, path + "/Mat/Surf")
    surf.CreateIdAttr("UsdPreviewSurface")
    surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.7)
    surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    reader = UsdShade.Shader.Define(stage, path + "/Mat/StReader")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    texs = UsdShade.Shader.Define(stage, path + "/Mat/Tex")
    texs.CreateIdAttr("UsdUVTexture")
    texs.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(tex)
    texs.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    texs.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    texs.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    texs.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(texs.ConnectableAPI(), "rgb")
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    return m


def _xform_set(x, kind, vec):
    """xformOp:<kind>를 op 순서에 더하고 값을 넣는다. 속성이 이미 있으면 그 정밀도(float3/double3)를 따른다."""
    attr = x.GetPrim().GetAttribute(f"xformOp:{kind}")
    use_float = attr.IsValid() and str(attr.GetTypeName()).startswith("float")
    prec = UsdGeom.XformOp.PrecisionFloat if use_float else UsdGeom.XformOp.PrecisionDouble
    op = {"translate": x.AddTranslateOp, "rotateXYZ": x.AddRotateXYZOp, "scale": x.AddScaleOp}[kind](prec)
    op.Set((Gf.Vec3f if use_float else Gf.Vec3d)(*[float(v) for v in vec]))


def _collide(prim, approx=None):
    """정지 충돌체 (2026-11-14): 로봇이 물리적으로 부딪히고 라이다·Nav2가 장애물로 보게 함. 전에는 그림만 있어 통과했음."""
    api = UsdPhysics.CollisionAPI.Apply(prim)
    if approx:
        from pxr import PhysxSchema
        PhysxSchema.PhysxCollisionAPI.Apply(prim)
        mesh_api = UsdPhysics.MeshCollisionAPI.Apply(prim)
        mesh_api.CreateApproximationAttr().Set(approx)
    return api


def _cube(stage, path, size, pos, color=(0.85, 0.85, 0.85)):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    x = UsdGeom.Xformable(c.GetPrim())
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    _collide(c.GetPrim())
    return c


def _build_board(stage, path, st):
    """A형 입간판: 양면 그림판(폭 w, 높이 h)이 다리 위에 서 있음. 루트 Xform의 yaw로 방향(법선 +x가 앞면)."""
    w, h = st.get("width", 1.0), st.get("height", 0.7)
    base = st.get("base_z", 0.35)                       # 판 아래 끝 높이
    tex = st["texture"]
    root = UsdGeom.Xform.Define(stage, path)
    for name, nx, flip in (("Front", 1, False), ("Back", -1, False)):   # 뒷면은 점 순서를 뒤집어 이미 바로 읽힘
        q = _textured_quad(stage, f"{path}/{name}", w, h, tex, flip_u=flip, normal=(nx, 0, 0))
        xf = UsdGeom.Xformable(q.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(0.06 * nx, 0, base))
    _cube(stage, f"{path}/Core", (0.1, w, h), (0, 0, base + h / 2))        # 판 사이 흰 몸체 (옆에서 보이는 두께)
    for sy in (-1, 1):
        _cube(stage, f"{path}/Leg{'L' if sy < 0 else 'R'}", (0.5, 0.05, 0.05), (0, sy * (w / 2 - 0.05), 0.025),
              (0.3, 0.3, 0.3))
        _cube(stage, f"{path}/Post{'L' if sy < 0 else 'R'}", (0.05, 0.05, base), (0, sy * (w / 2 - 0.05), base / 2),
              (0.3, 0.3, 0.3))
    return root.GetPrim()


def _build_paddle(stage, path, st):
    """신호수 팻말: 기둥 위 양면 원판 (앞면 front_texture, 뒷면 back_texture). 기둥은 base_z(손 높이, 기본 0 = 지면)에서
    top_z까지. 사람 옆에 두거나 손 위치에 맞춰 든 것처럼 둔다."""
    d = st.get("diameter", 0.45)
    top = st.get("top_z", 1.9)                           # 팻말 윗부분 높이
    base = st.get("base_z", 0.0)
    root = UsdGeom.Xform.Define(stage, path)
    for name, nx, flip, tex in (("Front", 1, False, st["front_texture"]), ("Back", -1, False, st.get("back_texture", st["front_texture"]))):
        q = _textured_quad(stage, f"{path}/{name}", d, d, tex, flip_u=flip, normal=(nx, 0, 0))
        xf = UsdGeom.Xformable(q.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(0.01 * nx, 0, top - d))
    pl = top - d / 2 - base
    _cube(stage, f"{path}/Pole", (0.03, 0.03, pl), (0, 0, base + pl / 2), (0.6, 0.6, 0.6))
    return root.GetPrim()


def _pose_person(stage, prim, tweaks):
    """사람 자산(Reallusion RL_BoneRoot 뼈대)의 정지 자세. Isaac People 애니메이션은 뼈 이름이 달라 쓸 수 없으므로
    휴식 자세(restTransforms)에 관절별 회전을 더한 한 프레임짜리 SkelAnimation을 만들어 묶는다.
    tweaks: {관절 이름(마지막 토큰): [[축 x, y, z], 각도(deg)]}  예: {"L_Upperarm": [[0, 0, 1], -70]} (팔 내림)"""
    from pxr import UsdSkel, Vt
    skels = [p for p in Usd.PrimRange(prim) if p.IsA(UsdSkel.Skeleton)]
    if not skels:
        return None
    skel = UsdSkel.Skeleton(skels[0])
    joints = list(skel.GetJointsAttr().Get() or [])
    rest = list(skel.GetRestTransformsAttr().Get() or [])
    if not joints or len(rest) != len(joints):
        return None
    ap = UsdSkel.Animation.Define(stage, prim.GetPath().AppendChild("PoseAnim"))
    ap.GetJointsAttr().Set(Vt.TokenArray(joints))
    T, R, S = [], [], []
    for j, m in zip(joints, rest):
        q = m.ExtractRotationQuat()
        tw = (tweaks or {}).get(j.split("/")[-1])
        if tw:
            steps = [tw] if isinstance(tw[1], (int, float)) else tw     # [축, 각] 하나 또는 그 목록
            for ax, ang in steps:
                q = q * Gf.Quatd(Gf.Rotation(Gf.Vec3d(*ax), float(ang)).GetQuat())
        T.append(Gf.Vec3f(*m.ExtractTranslation()))
        R.append(Gf.Quatf(q.GetReal(), *q.GetImaginary()))
        S.append(Gf.Vec3h(1, 1, 1))
    ap.GetTranslationsAttr().Set(Vt.Vec3fArray(T))
    ap.GetRotationsAttr().Set(Vt.QuatfArray(R))
    ap.GetScalesAttr().Set(Vt.Vec3hArray(S))
    UsdSkel.BindingAPI.Apply(skel.GetPrim()).CreateAnimationSourceRel().SetTargets([ap.GetPath()])
    return ap


PERSON_POSES = {   # 이름으로 고르는 자세 (관절 회전은 시행착오로 맞춘 값, 2026-11-14)
    "stand": {"L_Upperarm": [[0, 0, 1], -70], "R_Upperarm": [[0, 0, 1], 70]},
}


def place_statics(cfg):
    """정지 장애물 배치. cfg에 없는(또는 enabled: false인) 기존 장애물은 숨김. statics가 없는 시나리오도 호출해 이전 S 시험의
    장애물을 치운다.
    shape: cone | box (2026-11-07) | board (A형 입간판, texture) | paddle (팻말, front_texture/back_texture) |
           person (asset USD 참조, 2026-11-14 U 셀). board/paddle/person은 yaw_deg로 앞면(+x) 방향을 정한다."""
    stage = omni.usd.get_context().get_stage()
    want = {st["id"]: st for st in (cfg or {}).get("statics", []) if st.get("enabled", True) is not False}
    root = stage.GetPrimAtPath(STATICS_ROOT)
    if root.IsValid():
        for child in root.GetChildren():
            if child.GetName() not in want:
                hide(str(child.GetPath()))
    for sid, st in want.items():
        path = f"{STATICS_ROOT}/{sid}"
        prim = stage.GetPrimAtPath(path)
        shape = st.get("shape", "cone")
        if shape in ("board", "paddle", "person"):
            if not prim.IsValid():
                UsdGeom.Xform.Define(stage, STATICS_ROOT)
                if shape == "board":
                    prim = _build_board(stage, path, st)
                elif shape == "paddle":
                    prim = _build_paddle(stage, path, st)
                else:
                    prim = stage.DefinePrim(path, "Xform")
                    prim.GetReferences().AddReference(st["asset"])
                    pose = st.get("pose", "stand")
                    _pose_person(stage, prim, PERSON_POSES.get(pose, pose) if isinstance(pose, str) else pose)
            x = UsdGeom.Xformable(prim)
            x.ClearXformOpOrder()
            # 이미 있는 xformOp 속성(자산이 가진 double, 전에 만든 float)과 정밀도를 맞춰야 AddXformOp가 오류를 안 냄
            _xform_set(x, "translate", (st["x"], st["y"], float(st.get("z", 0.0))))
            _xform_set(x, "rotateXYZ", (0, 0, float(st.get("yaw_deg", 0.0))))
            if "scale" in st:
                _xform_set(x, "scale", [st["scale"]] * 3 if not isinstance(st["scale"], list) else st["scale"])
            UsdGeom.Imageable(prim).MakeVisible()
            continue
        if not prim.IsValid():
            UsdGeom.Xform.Define(stage, STATICS_ROOT)
            if shape == "cone":
                g = UsdGeom.Cone.Define(stage, path)
                g.CreateRadiusAttr(float(st.get("radius", 0.2)))
                g.CreateHeightAttr(float(st.get("height", 0.7)))
                g.CreateAxisAttr("Z")
            else:
                g = UsdGeom.Cube.Define(stage, path)
                g.CreateSizeAttr(1.0)
            g.CreateDisplayColorAttr([Gf.Vec3f(*STATIC_COLORS.get(shape, (0.5, 0.5, 0.5)))])
            prim = g.GetPrim()
            _collide(prim)      # 2026-11-14: 콘·상자도 물리 충돌체 (전에는 그림만)
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        if shape == "cone":
            x.AddTranslateOp().Set(Gf.Vec3d(st["x"], st["y"], float(st.get("height", 0.7)) / 2))
        else:
            sx, sy, sz = st.get("size", [0.5, 0.5, 0.4])
            x.AddTranslateOp().Set(Gf.Vec3d(st["x"], st["y"], sz / 2))
            x.AddRotateXYZOp().Set(Gf.Vec3f(0, 0, float(st.get("yaw_deg", 0.0))))
            x.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
        UsdGeom.Imageable(prim).MakeVisible()


def statics_blocked(objs, rect, need_gap=0.9, row_m=0.8):
    """objs: [(x, y, r)] map 좌표, rect: 횡단보도 map (x0, x1, y0, y1). infra_perception.path_blocked와 같은 규칙을
    물체별 반지름으로. 반환 (막힘 여부, 가장 막힌 줄의 최대 틈 또는 None)."""
    x0, x1, y0, y1 = rect
    inside = sorted((x, y, r) for x, y, r in objs if x0 - r <= x <= x1 + r and y0 - r <= y <= y1 + r)
    rows, worst = [], None
    for o in inside:
        if rows and o[0] - rows[-1][-1][0] <= row_m:
            rows[-1].append(o)
        else:
            rows.append([o])
    for row in rows:
        ys = sorted((y - r, y + r) for _, y, r in row)
        edges, cur = [], y0
        gaps = []
        for lo, hi in ys:
            gaps.append(lo - cur)
            cur = max(cur, hi)
        gaps.append(y1 - cur)
        g = max(gaps)
        worst = g if worst is None else min(worst, g)
    return (worst is not None and worst < need_gap), worst


def hide(prim_path):
    """다른 시나리오에서 쓰지 않는 차량을 숨기고 도로 밖으로 치움."""
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    if prim.IsValid():
        UsdGeom.Imageable(prim).MakeInvisible()
        for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
            if op.GetOpName() == "xformOp:translate":
                op.Set(Gf.Vec3d(60.0, -40.0, op.Get()[2]))


def _set_pose(v, prim, x, y, heading_deg):
    for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
        name = op.GetOpName()
        if name == "xformOp:translate":
            op.Set(Gf.Vec3d(x, y, op.Get()[2] if "rot_x_deg" not in v else 0.0))
        elif name == "xformOp:rotateXYZ":
            r = op.Get()
            rx = v.get("rot_x_deg", r[0])
            op.Set(Gf.Vec3f(rx, r[1], heading_deg + v.get("yaw_offset_deg", 0.0)))


def _corners(x, y, yaw_deg, hl, hw):
    a = math.radians(yaw_deg)
    return [(x + sx * hl * math.cos(a) - sy * hw * math.sin(a), y + sx * hl * math.sin(a) + sy * hw * math.cos(a))
            for sx in (-1, 1) for sy in (-1, 1)]


def _in_rect(pts, rect, margin, step=0.25):
    """차량 사각형(꼭짓점 4개)과 횡단보도 사각형(+margin)이 겹치는가. 긴 차량이 꼭짓점은 밖에 두고 가운데로
    횡단보도를 가로지르는 경우도 잡도록 테두리를 step 간격으로 검사하고, 횡단보도 꼭짓점이 차량 안인지도 본다."""
    x0, x1, y0, y1 = rect[0] - margin, rect[1] + margin, rect[2] - margin, rect[3] + margin
    a, b, d, c = pts  # _corners 순서: (-,-), (-,+), (+,-), (+,+) -> 둘레 a-b-c-d
    ring = [a, b, c, d, a]
    for (px, py), (qx, qy) in zip(ring, ring[1:]):
        n = max(1, int(math.hypot(qx - px, qy - py) / step))
        for k in range(n + 1):
            x, y = px + (qx - px) * k / n, py + (qy - py) * k / n
            if x0 <= x <= x1 and y0 <= y <= y1:
                return True

    def inside_vehicle(x, y):
        ex, ey = (d[0] - a[0], d[1] - a[1]), (b[0] - a[0], b[1] - a[1])
        u = ((x - a[0]) * ex[0] + (y - a[1]) * ex[1]) / (ex[0] ** 2 + ex[1] ** 2)
        v = ((x - a[0]) * ey[0] + (y - a[1]) * ey[1]) / (ey[0] ** 2 + ey[1] ** 2)
        return 0 <= u <= 1 and 0 <= v <= 1
    return any(inside_vehicle(x, y) for x in (x0, x1) for y in (y0, y1))


def _clearance(px, py, x, y, yaw_deg, hl, hw):
    a = math.radians(yaw_deg)
    dx, dy = px - x, py - y
    lx, ly = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    return math.hypot(max(abs(lx) - hl, 0.0), max(abs(ly) - hw, 0.0)) - ROBOT_RADIUS


class _Camera:
    """교차로 카메라 투영 (USD 카메라: -Z를 봄, 렌더 해상도에 맞춘 가로 기준 aperture)."""

    def __init__(self):
        prim = omni.usd.get_context().get_stage().GetPrimAtPath(CAMERA)
        self.w2c = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim).GetInverse()
        self.f = prim.GetAttribute("focalLength").Get()
        self.ha = prim.GetAttribute("horizontalAperture").Get()
        self.va = self.ha * IMAGE_WH[1] / IMAGE_WH[0]
        self.pos = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(prim).ExtractTranslation()

    def in_frame(self, wx, wy, wz):
        p = self.w2c.Transform(Gf.Vec3d(wx, wy, wz))
        if p[2] >= -0.05:
            return False
        u = (self.f * p[0] / -p[2]) / (self.ha / 2)
        v = (self.f * p[1] / -p[2]) / (self.va / 2)
        return -1 <= u <= 1 and -1 <= v <= 1

    def box(self, x, y, yaw_deg, hl, hw, h):
        """차량 상자의 화면 사각형 (u0, v0, u1, v1, 전체 면적, 카메라 거리) 또는 None (카메라 뒤)."""
        W, H = IMAGE_WH
        us, vs, depth = [], [], []
        for cx, cy in _corners(x, y, yaw_deg, hl, hw):
            for cz in (0.0, h):
                p = self.w2c.Transform(Gf.Vec3d(cx, cy, cz))
                if p[2] >= -0.05:  # 카메라 뒤 꼭짓점은 빼고 앞쪽만 (카메라 바로 앞을 지나는 차량)
                    continue
                us.append(((self.f * p[0] / -p[2]) / (self.ha / 2) + 1) / 2 * W)
                vs.append((1 - (self.f * p[1] / -p[2]) / (self.va / 2)) / 2 * H)
                depth.append(-p[2])
        if not us:
            return None
        return min(us), min(vs), max(us), max(vs), sum(depth) / len(depth)


def _ray_blocked(p0, p1, others, step=0.2):
    """3D 시선 p0->p1이 다른 차량 상자(바닥 사각형 x 높이)를 지나는가."""
    d = math.dist(p0, p1)
    n = max(1, int(d / step))
    for k in range(1, n):
        f = k / n
        x, y, z = (p0[i] + (p1[i] - p0[i]) * f for i in range(3))
        for ox, oy, oyaw, ohl, ohw, oh in others:
            if z <= oh and _in_box(x, y, ox, oy, oyaw, ohl, ohw):
                return True
    return False


def camera_visibility(cam, target, others):
    """교차로 카메라에서 대상 차량 상자 점 9개(아래·위 꼭짓점 8 + 중심)로 시선을 쏴서
    화면 안 비율(in_frame)과 그중 다른 차량에 막히지 않은 비율. visible_frac = 둘의 곱."""
    x, y, yaw, hl, hw, h = target
    pts = [(cx, cy, cz) for cx, cy in _corners(x, y, yaw, hl, hw) for cz in (0.1, h * 0.9)] + [(x, y, h / 2)]
    cam_p = (cam.pos[0], cam.pos[1], cam.pos[2])
    framed = [p for p in pts if cam.in_frame(*p)]
    if not framed:
        return {"in_view": False, "visible_frac": 0.0, "occluded_frac": 0.0}
    free = sum(not _ray_blocked(cam_p, p, others) for p in framed)
    in_frac = len(framed) / len(pts)
    occ = 1 - free / len(framed)
    return {"in_view": True, "visible_frac": round(in_frac * (1 - occ), 3), "occluded_frac": round(occ, 3)}


def _visibility(boxes):
    """boxes: {id: (u0,v0,u1,v1,depth) or None} -> {id: {"in_view","visible_frac","occluded_frac"}}"""
    W, H = IMAGE_WH
    out = {}
    for vid, b in boxes.items():
        if b is None:
            out[vid] = {"in_view": False, "visible_frac": 0.0, "occluded_frac": 0.0}
            continue
        u0, v0, u1, v1, d = b
        full = max(1e-6, (u1 - u0) * (v1 - v0))
        cu0, cv0, cu1, cv1 = max(0, u0), max(0, v0), min(W, u1), min(H, v1)
        inside = max(0.0, cu1 - cu0) * max(0.0, cv1 - cv0)
        occ = 0.0
        for oid, o in boxes.items():  # 더 가까운 차량에 가려진 화면 안 면적 (겹침 사각형, 여러 대면 최대값)
            if oid == vid or o is None or o[4] >= d or inside <= 0:
                continue
            ou = max(0.0, min(cu1, o[2]) - max(cu0, o[0]))
            ov = max(0.0, min(cv1, o[3]) - max(cv0, o[1]))
            occ = max(occ, ou * ov / inside)
        out[vid] = {"in_view": inside > 0, "visible_frac": round(inside / full * (1 - occ), 3),
                    "occluded_frac": round(occ, 3)}
    return out


def _robot_xy():
    t = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
        omni.usd.get_context().get_stage().GetPrimAtPath(ROBOT_BASE)).ExtractTranslation()
    return t[0], t[1]


def _publisher():
    c = _cache()
    if c.pub is None:
        import rclpy
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init()
        c.node = rclpy.create_node("infra_gt_hazard_vehicles")
        c.pub, c.msg_type = c.node.create_publisher(String, "/infra/gt/hazard", 10), String
    return c.pub, c.msg_type


def build_path(v, s2):
    """차량 경로 (점 목록, 누적 거리)."""
    spec = v.get("path")
    if not spec:
        return s2["build_path"](tuple(v["start"]))
    pts = [tuple(spec[0])]
    for item in spec[1:]:
        if item[0] == "Q":
            pts += s2["_bezier"](pts[-1], (item[1], item[2]), (item[3], item[4]), 24)
        else:
            pts.append(tuple(item))
    s = [0.0]
    for a, b in zip(pts, pts[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return pts, s


def _in_box(px, py, x, y, yaw_deg, hl, hw):
    a = math.radians(yaw_deg)
    dx, dy = px - x, py - y
    return abs(dx * math.cos(a) + dy * math.sin(a)) <= hl and abs(-dx * math.sin(a) + dy * math.cos(a)) <= hw


def robot_view_occlusion(rx, ry, target, others, step=0.15):
    """로봇 센서(높이 약 0.8 m) -> 대상 차량 중심·꼭짓점 5개 시선 중 다른 차량 상자에 막힌 비율.
    차량들이 센서보다 높아 평면에서 상자를 지나면 막힌 것으로 본다."""
    x, y, yaw, hl, hw = target
    rays = [(x, y)] + _corners(x, y, yaw, hl, hw)
    blocked = 0
    for tx, ty in rays:
        d = math.hypot(tx - rx, ty - ry)
        n = max(1, int(d / step))
        hit = False
        for k in range(1, n):
            px, py = rx + (tx - rx) * k / n, ry + (ty - ry) * k / n
            if any(_in_box(px, py, *o) for o in others):
                hit = True
                break
        blocked += hit
    return round(blocked / len(rays), 2)


def held_stop_s(v, pts, s, s2):
    """profile.start_held인 양보 차량의 시작 위치 = 횡단보도(여유 0) 경계 stop_before_m 앞. 아니면 0."""
    p = v.get("profile") or {}
    if p.get("type") != "yield" or not p.get("start_held"):
        return 0.0
    rect = s2["CROSSWALK_WORLD"]
    hl, hw = float(v["half_len"]), float(v["half_wid"])
    edge = next((k * 0.05 for k in range(int(s[-1] * 20))
                 if _in_rect(_corners(*s2["_at"](pts, s, k * 0.05), hl, hw), rect, 0.0)), s[-1])
    return max(0.0, edge - float(p.get("stop_before_m", 0.3)))


def _crosswalk_span(v, pts, s, s2):
    """차량 상자가 횡단보도(여유 0)에 처음 닿는 / 마지막으로 닿아 있는 경로 거리 (안 지나면 None, None)."""
    rect = s2["CROSSWALK_WORLD"]
    hl, hw = float(v["half_len"]), float(v["half_wid"])
    on = [k * 0.05 for k in range(int(s[-1] * 20)) if _in_rect(_corners(*s2["_at"](pts, s, k * 0.05), hl, hw), rect, 0.0)]
    return (on[0], on[-1]) if on else (None, None)


SIGNALS = "/World/Infrastructure/TrafficSignals"


def _load_signal_plan():
    """신호 컨트롤러(phase8)의 주기와 보행자 녹색 구간 (scenario_signal_trigger.signal_plan과 같은 값)."""
    path = f"{SCRIPTS}/scenario_signal_trigger.py"
    ns = {"__name__": "lib"}
    exec(compile(open(path, encoding="utf-8").read(), path, "exec"), ns)
    cycle, ped_start, ped_end = ns["signal_plan"]()
    return {"cycle": cycle, "ped_start": ped_start, "ped_end": ped_end}


def _read_signal(now):
    """(읽은 타임라인 시각, 신호 누적 시간, 신호 정지 여부). phase8이 매 프레임 쓰는 debug:elapsed와 signal:freeze."""
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(SIGNALS)
    get = lambda n: prim.GetAttribute(n).Get() if prim.IsValid() and prim.GetAttribute(n) else None
    return now, float(get("debug:elapsed") or 0.0), bool(get("signal:freeze"))


def _travel_time(v, target, s_enter, dt=0.01):
    """출발부터 경로 거리 target까지 걸리는 시간 (녹색 전 운동 기준, arm.step과 같은 규칙).
    형태 없음 = 처음부터 일정 속도, slow = 0에서 가속하며 구간 앞 감속, comply/yield = 0에서 일정 속도까지 가속."""
    p = v.get("profile") or {}
    cruise, typ = float(v["speed_mps"]), p.get("type")
    if typ is None:
        return target / cruise
    dec, acc = float(p.get("decel_mps2", 2.5)), float(p.get("accel_mps2", 2.0))
    pos = vel = t = 0.0
    while pos < target and t < 120:
        if typ == "slow":
            d_rel, slow = pos - s_enter, float(p["slow_mps"])
            f0, f1 = float(p.get("from_m", -8.0)), float(p.get("to_m", 3.0))
            tgt = min(cruise, math.sqrt(slow ** 2 + 2 * dec * (f0 - d_rel))) if d_rel < f0 \
                else (slow if d_rel <= f1 else cruise)
        else:
            tgt = cruise
        vel = min(tgt, vel + acc * dt) if tgt > vel else max(tgt, vel - dec * dt)
        pos += vel * dt
        t += dt
    return t


def resolve_delays(cfg, s2):
    """delay_rel이 있는 차량의 delay_s를 계산해 cfg에 채움 (계산값은 delay_s_resolved로도 남김).
    공통 시계(trigger: episode)에서는 t_start(보행자 녹색 시작 기준, 음수 = 녹색 전)를 시계 시작 기준 delay_s로 바꿈."""
    by_id = {v["id"]: v for v in cfg["vehicles"]}
    if cfg.get("trigger") == "episode":
        preroll = float(cfg.get("episode_preroll_s", 0.0))
        # delay_rel 기준 차량은 꺼져 있어도 출발 시각을 계산 (2026-11-08: V1에서 구급차를 끄면 기준 출발이 0으로 잡혀
        # 같은 반복 번호의 V1·V2가 RTN 진입 시점을 공유하지 못했음)
        refs = {v["delay_rel"]["to"] for v in cfg["vehicles"] if v.get("delay_rel")}
        for v in cfg["vehicles"]:
            used = v.get("enabled", True) is not False or v["id"] in refs
            if v.get("t_edge") is not None and used:
                # t_edge: 일정 속도로 달렸을 때 차량 상자가 횡단보도(여유 0)에 닿는 시각 (보행자 녹색 기준).
                # 교차로 카메라는 진입 약 4.5 m 앞부터만 차량을 보므로(2026-11-04 투영 계산), 판단 시점(녹색 + 약 1.2 s)에
                # 차량이 화면 안에 있도록 출발 시각을 도착 시각으로 정한다. 횡단보도를 안 지나는 경로(G4 직진)는 같은
                # 출발점의 우회전 경로 기준으로 계산해 G1-G4가 같은 출발 시각·속도를 공유한다.
                # 감속 형태(slow)·정지 출발(comply)도 각자 그 시각에 닿도록 운동을 적분해 출발 시각을 정한다.
                pts, s = build_path(v, s2)
                edge, _ = _crosswalk_span(v, pts, s, s2)
                if edge is None:
                    pts, s = s2["build_path"](tuple(v["start"]))
                    edge, _ = _crosswalk_span(v, pts, s, s2)
                margin = float(cfg.get("crosswalk_margin_m", 1.0))
                hl, hw = float(v["half_len"]), float(v["half_wid"])
                s_enter = next((k * 0.05 for k in range(int(s[-1] * 20))
                                if _in_rect(_corners(*s2["_at"](pts, s, k * 0.05), hl, hw), s2["CROSSWALK_WORLD"],
                                            margin)), s[-1])
                v["t_start"] = round(float(v["t_edge"]) - _travel_time(v, edge, s_enter), 3)
                v["t_start_resolved"] = v["t_start"]
            if "t_start" in v and used:
                if preroll + float(v["t_start"]) < 0:
                    raise ValueError(f"{v['id']}: t_start {v['t_start']}가 사전 구간 -{preroll}s보다 이름")
                v["delay_s"] = round(preroll + float(v["t_start"]), 3)
    for v in cfg["vehicles"]:
        rel = v.get("delay_rel")
        if not rel:
            continue
        ref = by_id[rel["to"]]
        rp, rs = build_path(ref, s2)
        _, ref_exit = _crosswalk_span(ref, rp, rs, s2)
        vp, vs = build_path(v, s2)
        v_edge, _ = _crosswalk_span(v, vp, vs, s2)
        t_exit = float(ref.get("delay_s", 0.0)) + ref_exit / float(ref["speed_mps"])
        v["delay_s"] = round(max(0.0, t_exit - float(rel.get("lead_s", 0.5)) - v_edge / float(v["speed_mps"])), 3)
        v["delay_s_resolved"] = v["delay_s"]
    return cfg


def place_at_start(cfg):
    place_statics(cfg)
    s2 = _s2()
    for v in cfg["vehicles"]:
        if v.get("enabled", True) is False:
            hide(v["prim"])
            continue
        prim = ensure_prim(v)
        pts, s = build_path(v, s2)
        _set_pose(v, prim, *s2["_at"](pts, s, held_stop_s(v, pts, s, s2)))


def arm(cfg):
    c = _cache()
    s2 = _s2()
    rect = s2["CROSSWALK_WORLD"]
    margin, horizon = float(cfg.get("crosswalk_margin_m", 1.0)), float(cfg.get("eta_horizon_s", 3.0))
    # 위험 예측 구간을 로봇이 횡단보도를 다 건너는 데 걸리는 시간까지 늘림 (2026-11-03): 고정 5 s면 도착까지 5 s
    # 넘게 걸리는 서행 차량(G2)이 판단 시점엔 위험이 아니었다가 로봇이 건너는 중에 들어와 0.15 m까지 근접했음.
    # 로봇 이탈 world x = map 이탈 10.60 (crossing_manager clear_x)을 sim_eval 변환으로 옮긴 값, 속도는 τ와 같은 0.70
    robot_clear_wx = float(cfg.get("robot_clear_world_x", -3.874))
    robot_speed = float(cfg.get("robot_nominal_speed_mps", 0.70))
    trig_m = float(cfg.get("trigger_move_m", 0.05))
    episode = cfg.get("trigger") == "episode"
    w2m = cfg["world_to_map"]
    ang = math.radians(w2m["yaw_deg"])

    def to_map(x, y, yaw):
        dx, dy = x - w2m["world_ref"][0], y - w2m["world_ref"][1]
        return (w2m["map_ref"][0] + dx * math.cos(ang) - dy * math.sin(ang),
                w2m["map_ref"][1] + dx * math.sin(ang) + dy * math.cos(ang), yaw - w2m["yaw_deg"])

    cam = _Camera()
    # 정지 장애물 (map 좌표, 반지름) -- 정답 통로 막힘 판정용. 횡단보도 map 사각형은 world 사각형 꼭짓점을 옮겨 구함
    statics_map = []
    for stc in cfg.get("statics", []):
        if stc.get("enabled", True) is False:
            continue
        mx_, my_, _ = to_map(stc["x"], stc["y"], 0.0)
        sh0 = stc.get("shape", "cone")
        if "radius" in stc or sh0 == "cone":
            r_ = float(stc.get("radius", 0.2))
        elif sh0 == "box":
            r_ = max(stc.get("size", [0.5, 0.5])[:2]) / 2
        else:
            r_ = STATIC_RADIUS.get(sh0, 0.4)
        statics_map.append((mx_, my_, r_, stc["id"], stc.get("shape", "cone")))
    cw_corners = [to_map(xx, yy, 0.0) for xx in (rect[0], rect[1]) for yy in (rect[2], rect[3])]
    cw_map = (min(c_[0] for c_ in cw_corners), max(c_[0] for c_ in cw_corners),
              min(c_[1] for c_ in cw_corners), max(c_[1] for c_ in cw_corners))
    blocked, max_gap = statics_blocked([(a_, b_, r_) for a_, b_, r_, *_ in statics_map], cw_map) if statics_map \
        else (False, None)
    # U 셀 (2026-11-14): closed: true인 정지 물체(폐쇄 표지)는 통로를 막지 않아도 정답은 "횡단보도 폐쇄" = 진입 금지.
    # 정답 위험 정보(G)에는 path_blocked로 합쳐 넣고, 표지라는 것을 semantic_closed로 따로 남긴다
    sem_closed = any(stc.get("closed") and stc.get("enabled", True) is not False for stc in cfg.get("statics", []))
    blocked = blocked or sem_closed
    st_statics = {"path_blocked": blocked, "semantic_closed": sem_closed,
                  "max_gap_m": None if max_gap is None else round(max_gap, 2),
                  "obstacles": [{"id": i_, "cls": sh_, "x": round(a_, 3), "y": round(b_, 3), "r": r_}
                                for a_, b_, r_, i_, sh_ in statics_map]}
    resolve_delays(cfg, s2)
    sig = _load_signal_plan()
    veh = []
    for v in cfg["vehicles"]:
        if v.get("enabled", True) is False:
            hide(v["prim"])
            continue
        prim = ensure_prim(v)
        pts, s = build_path(v, s2)
        hl, hw = float(v["half_len"]), float(v["half_wid"])

        def first_s(m):  # 차량 상자가 횡단보도(+m)에 처음 닿는 경로 거리
            return next((k * 0.05 for k in range(int(s[-1] * 20))
                         if _in_rect(_corners(*s2["_at"](pts, s, k * 0.05), hl, hw), rect, m)), s[-1])
        veh.append({"cfg": v, "prim": prim, "pts": pts, "s": s, "hl": hl, "hw": hw, "h": float(v.get("height", 1.6)),
                    "s_enter": first_s(margin), "s_edge": first_s(0.0),
                    # 차량 상자가 횡단보도(+margin)를 완전히 벗어나는 경로 거리 (점유 끝, 데이터셋 정답의 시간 구간용)
                    "s_leave": max((k * 0.05 for k in range(int(s[-1] * 20))
                                    if _in_rect(_corners(*s2["_at"](pts, s, k * 0.05), hl, hw), rect, margin)),
                                   default=s[-1]),
                    # 경로가 로봇 진행선(횡단보도 가운데 y)을 가로지르는 world 점 (crossing_manager 양보 판단용)
                    "cross_pt": min((s2["_at"](pts, s, k * 0.05)[:2] for k in range(int(s[-1] * 20))),
                                    key=lambda q: abs(q[1] - (rect[2] + rect[3]) / 2)
                                    + (0 if rect[0] <= q[0] <= rect[1] else 99)),
                    # 경로가 실제 횡단보도(여유 0)를 지나는가. 옆 차로로 직진하는 차량(S3 구급차)은 여유 구역에 걸려도
                    # 횡단보도를 지나지 않으므로 위험이 아님
                    "crosses": first_s(0.0) < s[-1] - 0.01,
                    "m": {"pos": 0.0, "v": 0.0, "started": False, "hold_t": None, "phase": "waiting"},
                    "min_clearance": 1e9})
        s0 = held_stop_s(v, pts, s, s2)
        if s0 > 0:  # 처음부터 양보 정지 중
            veh[-1]["m"].update(pos=s0, started=True, phase="hold")
        _set_pose(v, prim, *s2["_at"](pts, s, s0))
    tl = omni.timeline.get_timeline_interface()
    rx0, ry0 = _robot_xy()
    # min_clearance: 전체 최소 간격, min_clearance_moving: 차량이 움직이는 동안(속도 > 0.1 m/s)의 최소 간격.
    # 양보로 멈춘 차량 앞을 지나가는 간격과 움직이는 차량과의 근접을 구분하려고 따로 둔다 (2026-10-29 S4)
    st = {"trigger_t": None, "fired": False, "last_t": None, "last_pub": None, "min_clearance": 1e9,
          "min_clearance_moving": 1e9,
          "conflict_seen": False, "robot_start": [round(rx0, 3), round(ry0, 3)], "vehicles": {},
          "hidden_conflict_s": {}, "robot_hidden_conflict_s": {}, "events": [],
          "pet_occ": {},  # 차량별 상충 구역 점유 구간 {"veh": [들어온 t, 마지막 t], "robot": [...]} (PET 계산)
          "signal": _read_signal(tl.get_current_time())}
    c.state = st

    def step(vh, m, now, dt, rx, events=None):
        """운동 상태 m(pos, v, started, hold_t, phase)을 dt만큼 진행 (예측에도 쓰도록 m만 바꿈)."""
        v, p = vh["cfg"], vh["cfg"].get("profile") or {}
        cruise = float(v["speed_mps"])
        if not m["started"]:
            if st["trigger_t"] is not None and now >= st["trigger_t"] + float(v.get("delay_s", 0)):
                m["started"], m["phase"] = True, "moving"
                if events is not None:
                    events.append({"t": round(now, 2), "id": v["id"], "event": "start"})
            else:
                return
        typ, cur = p.get("type"), m["v"]
        dec, acc = float(p.get("decel_mps2", 2.5)), float(p.get("accel_mps2", 2.0))
        if typ == "yield":
            # 횡단보도(여유 0) 경계 stop_before_m 앞에 정지 (실제 양보처럼 경계 바로 앞, 카메라에도 보이는 위치)
            s_stop = vh["s_edge"] - float(p.get("stop_before_m", 0.3))
            if m["phase"] in ("moving", "approach"):
                m["phase"] = "approach"
                gap = s_stop - m["pos"]
                target = min(cruise, math.sqrt(max(0.0, 2 * dec * gap)))
                if gap <= 0.03 or (target < 0.05 and cur < 0.3):
                    m["phase"], m["hold_t"], m["v"] = "hold", now, 0.0
                    if events is not None:
                        events.append({"t": round(now, 2), "id": v["id"], "event": "yield_stop"})
                else:
                    m["v"] = min(target, cur + acc * dt) if target > cur else target
            elif m["phase"] == "hold":
                m["v"] = 0.0
                if m["hold_t"] is None:
                    m["hold_t"] = now
                if rx < float(p.get("resume_robot_world_x", 0.0)) or now - m["hold_t"] >= float(p.get("max_hold_s", 60)):
                    m["phase"] = "resume"
                    if events is not None:
                        events.append({"t": round(now, 2), "id": v["id"], "event": "resume",
                                       "robot_world_x": round(rx, 2)})
            else:
                m["v"] = min(cruise, cur + acc * dt)
        elif typ == "comply":
            s_stop = vh["s_edge"] - float(p.get("stop_before_m", 0.5))
            gap = s_stop - m["pos"]
            if m["phase"] == "committed" or gap < -0.01:
                m["v"] = min(cruise, cur + acc * dt)
            elif ped_green_at(now):
                # 녹색인데 정지 거리(최대 감속 1.5배)가 남은 거리보다 길면 정지 불가 -> 통과
                if m["phase"] not in ("approach", "hold") and cur ** 2 / (2 * 1.5 * dec) > gap + 0.05:
                    m["phase"] = "committed"
                    m["v"] = min(cruise, cur + acc * dt)
                    if events is not None:
                        events.append({"t": round(now, 2), "id": v["id"], "event": "comply_cannot_stop"})
                else:
                    target = min(cruise, math.sqrt(max(0.0, 2 * dec * gap)))
                    if m["phase"] == "hold" or gap <= 0.03 or (target < 0.05 and cur < 0.3):
                        if m["phase"] != "hold" and events is not None:
                            events.append({"t": round(now, 2), "id": v["id"], "event": "comply_stop"})
                        m["phase"], m["v"] = "hold", 0.0
                    else:
                        m["phase"] = "approach"
                        m["v"] = min(target, cur + acc * dt) if target > cur else max(target, cur - 1.5 * dec * dt)
            else:
                if m["phase"] == "hold" and events is not None:
                    events.append({"t": round(now, 2), "id": v["id"], "event": "comply_resume"})
                m["phase"] = "resume" if m["phase"] in ("hold", "resume") else "moving"
                m["v"] = min(cruise, cur + acc * dt)
        elif typ == "slow":
            d_rel = m["pos"] - vh["s_enter"]
            slow = float(p["slow_mps"])
            f0, f1 = float(p.get("from_m", -8.0)), float(p.get("to_m", 3.0))
            if d_rel < f0:  # 구간 앞에서 slow_mps까지 줄일 수 있게 미리 감속 (v^2 = slow^2 + 2 a d)
                target = min(cruise, math.sqrt(slow ** 2 + 2 * dec * (f0 - d_rel)))
            elif d_rel <= f1:
                target = slow
            else:
                target = cruise
            m["v"] = min(target, cur + acc * dt) if target > cur else max(target, cur - dec * dt)
        else:
            m["v"] = cruise
        m["pos"] = min(vh["s"][-1], m["pos"] + m["v"] * dt)

    def ped_green_at(t):
        """타임라인 시각 t에 로봇 횡단보도 보행자 신호가 녹색(점멸 포함)인가. 마지막으로 읽은 신호 시간에서
        앞으로 진행 (신호가 멈춰 있으면 그대로). 미래 예측(predict_eta)에도 같은 함수를 씀."""
        t_read, elapsed, frozen = st["signal"]
        e = elapsed if frozen else elapsed + (t - t_read)
        return sig["ped_start"] <= e % sig["cycle"] < sig["ped_end"]

    def predict_eta(vh, now, rx, limit=20.0, dt=0.1, edge=False):
        """정해진 움직임(지연·감속·양보 정지)을 앞으로 진행해 횡단보도(+margin)에 닿는 시간. 안 닿으면 None.
        edge=True면 실제 횡단보도(여유 0) 경계 기준 (위험 판정용).
        양보 정지 중인 차량은 로봇이 지나가기 전에는 다시 출발하지 않으므로 None (예측 중 로봇은 그 자리)."""
        target = vh["s_edge"] if edge else vh["s_enter"]
        if st["trigger_t"] is None or not vh["crosses"] or vh["m"]["pos"] >= target:
            return None
        m = dict(vh["m"])
        t = 0.0
        while t < limit:
            step(vh, m, now + t, dt, rx)
            t += dt
            if m["pos"] >= target:
                return t
        return None

    def predict_leave(vh, now, rx, limit=30.0, dt=0.1):
        """정해진 움직임으로 횡단보도(+margin)를 완전히 벗어나는 시간 (이미 벗어났으면 None, 안 벗어나면 limit)."""
        if st["trigger_t"] is None or not vh["crosses"] or vh["m"]["pos"] >= vh["s_leave"]:
            return None
        m = dict(vh["m"])
        t = 0.0
        while t < limit:
            step(vh, m, now + t, dt, rx)
            t += dt
            if m["pos"] >= vh["s_leave"]:
                return t
        return limit

    def on_update(_e):
        try:
            if not tl.is_playing():
                return
            now = tl.get_current_time()
            st["signal"] = _read_signal(now)
            dt = 0.0 if st["last_t"] is None else max(0.0, min(0.2, now - st["last_t"]))
            st["last_t"] = now
            rx, ry = _robot_xy()
            # 공통 시계(trigger: episode)면 start_episode가 시작 시각을 정함 (로봇 움직임과 무관)
            if st["trigger_t"] is None and not episode and math.hypot(rx - rx0, ry - ry0) >= trig_m:
                st["trigger_t"], st["fired"] = now, True
            items, boxes, any_conflict = [], {}, False
            for vh in veh:
                v, m = vh["cfg"], vh["m"]
                step(vh, m, now, dt, rx, st["events"])
                x, y, yaw = s2["_at"](vh["pts"], vh["s"], m["pos"])
                _set_pose(v, vh["prim"], x, y, yaw)
                pts4 = _corners(x, y, yaw, vh["hl"], vh["hw"])
                inside = _in_rect(pts4, rect, margin)
                on_cw = _in_rect(pts4, rect, 0.0)
                eta = predict_eta(vh, now, rx)
                eta_leave = predict_leave(vh, now, rx, limit=30.0) if (eta is not None or inside) else None
                vh["eta_leave"] = eta_leave
                vh["eta_edge"] = predict_eta(vh, now, rx, edge=True)
                # 위험 = 실제 횡단보도(여유 0) 위에 있거나, 정해진 앞으로의 움직임(감속·준수 정지 포함)으로 horizon 안에
                # 횡단보도에 들어감 (미래 궤적 기반 정답). 2026-11-03 이전엔 여유(margin) 구역에 움직이며 있거나 여유
                # 구역에 horizon 안에 닿으면 위험이었는데, 우회전 차량은 원래 차로(y=3)에서부터 옆면이 여유 구역에
                # 들어와 있어 횡단보도 앞에서 멈출 준수 차량(G3)도 정지 전까지 위험으로 표시됐음. 여유는 최소 간격으로 평가
                eta_edge = vh["eta_edge"]
                hz = max(horizon, (rx - robot_clear_wx) / robot_speed + 1.0) if rx > robot_clear_wx else horizon
                conflict = on_cw or (eta_edge is not None and eta_edge <= hz)
                clr = _clearance(rx, ry, x, y, yaw, vh["hl"], vh["hw"])
                if vh["crosses"]:
                    # PET 상충 구역: 횡단보도 안에서 차량 경로가 지나는 폭(통과 점 x ± 반폭) x 횡단보도 폭.
                    # 차량은 상자가 구역에 겹칠 때, 로봇은 중심이 구역에서 ROBOT_RADIUS 안일 때 점유
                    cx = vh["cross_pt"][0]
                    zone = (cx - vh["hw"], cx + vh["hw"], rect[2], rect[3])
                    occ = st["pet_occ"].setdefault(v["id"], {"veh": None, "robot": None})
                    r_in = math.hypot(max(zone[0] - rx, 0.0, rx - zone[1]), max(zone[2] - ry, 0.0, ry - zone[3])) \
                        <= ROBOT_RADIUS
                    for key, inside_zone in (("veh", _in_rect(pts4, zone, 0.0)), ("robot", r_in)):
                        if inside_zone:
                            occ[key] = [occ[key][0] if occ[key] else round(now, 2), round(now, 2)]
                vh["min_clearance"] = min(vh["min_clearance"], clr)
                st["min_clearance"] = min(st["min_clearance"], clr)
                if m["v"] > 0.1:
                    st["min_clearance_moving"] = min(st["min_clearance_moving"], clr)
                st["conflict_seen"] = st["conflict_seen"] or conflict
                any_conflict = any_conflict or conflict
                boxes[v["id"]] = cam.box(x, y, yaw, vh["hl"], vh["hw"], vh["h"])
                items.append((vh, x, y, yaw, inside, eta, conflict, clr))
            poses = {vh["cfg"]["id"]: (x, y, yaw, vh["hl"], vh["hw"]) for vh, x, y, yaw, *_ in items}
            boxes3 = {vh["cfg"]["id"]: (x, y, yaw, vh["hl"], vh["hw"], vh["h"]) for vh, x, y, yaw, *_ in items}
            vis = {k: camera_visibility(cam, b, [o for j, o in boxes3.items() if j != k]) for k, b in boxes3.items()}
            vehicles_msg = []
            for vh, x, y, yaw, inside, eta, conflict, clr in items:
                vid = vh["cfg"]["id"]
                cv = vis[vid]
                rv = robot_view_occlusion(rx, ry, poses[vid], [p for k, p in poses.items() if k != vid])
                # 위험한데 (거의) 안 보인 시간 누적: 인프라 영상 기준 / 로봇 시점 기준 (가림·사각의 정답 지표)
                if conflict and cv["visible_frac"] < 0.2:
                    st["hidden_conflict_s"][vid] = round(st["hidden_conflict_s"].get(vid, 0.0) + dt, 3)
                if conflict and rv >= 0.8:
                    st["robot_hidden_conflict_s"][vid] = round(st["robot_hidden_conflict_s"].get(vid, 0.0) + dt, 3)
                mx, my, myaw = to_map(x, y, yaw)
                cpx = to_map(vh["cross_pt"][0], vh["cross_pt"][1], 0.0)[0] if vh["crosses"] else None
                vehicles_msg.append({"id": vid, "x": round(mx, 3), "y": round(my, 3), "yaw_deg": round(myaw, 1),
                                     "conflict_x": None if cpx is None else round(cpx, 3),
                                     "speed": round(vh["m"]["v"], 2), "in_crosswalk": inside,
                                     "eta_crosswalk_s": None if eta is None else round(eta, 2),
                                     "eta_edge_s": None if vh.get("eta_edge") is None else round(vh["eta_edge"], 2),
                                     "eta_leave_s": None if vh.get("eta_leave") is None else round(vh["eta_leave"], 2),
                                     "half_wid": vh["hw"],
                                     "conflict": conflict, "phase": vh["m"]["phase"], "camera": cv,
                                     # 보행자 보호 의무 준수 차량인가 (평가 전용, 판단 방법 입력 아님)
                                     "compliant": (vh["cfg"].get("profile") or {}).get("type") == "comply",
                                     "robot_view": {"occluded_frac": rv}})
                st["vehicles"][vid] = {"min_clearance": round(vh["min_clearance"], 3), "phase": vh["m"]["phase"],
                                       "pos": round(vh["m"]["pos"], 2), "speed": round(vh["m"]["v"], 2)}
            if st["last_pub"] is None or not 0.0 <= now - st["last_pub"] < 0.1:
                st["last_pub"] = now
                pub, msg_type = _publisher()
                pub.publish(msg_type(data=json.dumps({
                    "t": round(now, 3), "vehicles": vehicles_msg,
                    "crosswalk_conflict": any_conflict or st_statics["path_blocked"], **st_statics,
                    # 차량이 없는 장면(T 계열 빈 장면)도 "위험 없음"을 계속 발행 (판단 노드 READY와 위험 판단용)
                    "robot_clearance_m": round(min((i[7] for i in items), default=99.0), 3)})))
        except Exception as e:  # noqa: BLE001
            st["error"] = repr(e)
            print(f"[scenario_vehicles] 오류로 해제: {e!r}")
            c.sub = None

    c.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        on_update, name="scenario_vehicles")
    return {"vehicles": [{"id": vh["cfg"]["id"], "path_len_m": round(vh["s"][-1], 2),
                          "delay_s": vh["cfg"].get("delay_s"), "speed_mps": vh["cfg"].get("speed_mps"),
                          "crosswalk_enter_at_m": round(vh["s_enter"], 2),
                          "crosswalk_edge_at_m": round(vh["s_edge"], 2)} for vh in veh],
            "robot_start": st["robot_start"]}


def start_episode(now):
    """공통 시계 시작 (scenario_apply.start_episode가 신호 재개와 같은 타임라인 시각으로 호출)."""
    st = _cache().state
    if st.get("trigger_t") is None:
        st["trigger_t"], st["fired"] = now, True
    return st.get("trigger_t")


def disarm():
    _cache().sub = None


def status():
    st = dict(_cache().state)
    for k in ("min_clearance", "min_clearance_moving"):
        if st.get(k, 1e9) > 1e8:
            st[k] = None
    return st
