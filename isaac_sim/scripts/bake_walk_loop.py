"""
Step C: stand_walk_loop_in_place.skelanim.usd(짧은 1주기 클립)을 크로싱 전체 길이만큼
반복 복제해 CharacterVisual 하위에 새 SkelAnimation prim으로 구워 넣는 1회성 스크립트.

extension(omni.anim.graph, omni.anim.retarget) 없이 순수 UsdSkel time-sample 복제만
사용한다 - 지난 세션에서 겪은 extension 활성화 중 MCP 연결 hang 리스크를 피하기 위함.

실행 후 pedestrian_crossing_controller.py가 state=="CROSSING"일 때
WALK_ANIM_PRIM_PATH를 skel:animationSource로 바인딩하고, 그 외 상태에서는
바인딩을 해제해 기존처럼 bind pose로 되돌린다.

Isaac Sim Script Editor 또는 MCP 에이전트에서, Step B(캐릭터 교체)가 끝난 뒤 실행할 것.
"""

import omni.usd
from pxr import Usd, UsdSkel, UsdGeom

ASSET_ROOT = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0"
WALK_CLIP_URL = f"{ASSET_ROOT}/Isaac/People/Animations/stand_walk_loop_in_place.skelanim.usd"

# Step A(inspect_biped_demo.py) 결과: biped_demo 자체엔 SkelRoot가 없어, CharacterVisual 하위에
# SkelRoot 타입 wrapper(BipedDemoRoot)를 새로 만들어 참조를 걸었음 - 그게 실제 SkelRoot 경로.
PEDESTRIAN_PATH = "/World/Actors/Pedestrians/Pedestrian_01"
CHARACTER_VISUAL_PATH = f"{PEDESTRIAN_PATH}/CharacterVisual/BipedDemoRoot"
SKEL_ROOT_PATH = CHARACTER_VISUAL_PATH

WALK_ANIM_PRIM_PATH = f"{CHARACTER_VISUAL_PATH}/WalkLoopBaked"

# 60fps 가정, 60초 분량 = 3600 frame (WAYPOINT 이동은 보통 13초 내외이므로 넉넉한 버퍼)
BAKE_SECONDS = 60


def _find_skeleton(stage, root_path):
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        raise RuntimeError(f"{root_path} 가 유효하지 않음 - Step B를 먼저 완료할 것")
    binding_api = UsdSkel.BindingAPI(root_prim)
    skeleton = binding_api.GetSkeleton()
    if skeleton:
        return skeleton, binding_api
    for p in Usd.PrimRange(root_prim):
        if p.GetTypeName() == "Skeleton":
            return UsdSkel.Skeleton(p), UsdSkel.BindingAPI(p.GetParent())
    raise RuntimeError(f"{root_path} 하위에서 Skeleton을 찾지 못함")


def run():
    stage = omni.usd.get_context().get_stage()
    fps = stage.GetTimeCodesPerSecond() or 60.0
    target_frames = int(BAKE_SECONDS * fps)

    skeleton, binding_api = _find_skeleton(stage, SKEL_ROOT_PATH)
    print(f"[bake] Skeleton: {skeleton.GetPath()}, fps={fps}, target_frames={target_frames}")

    tmp_path = f"{CHARACTER_VISUAL_PATH}/_walk_clip_src_tmp"
    tmp_prim = stage.DefinePrim(tmp_path, "SkelAnimation")
    tmp_prim.GetReferences().AddReference(WALK_CLIP_URL)
    src_anim = UsdSkel.Animation(tmp_prim)

    joints = src_anim.GetJointsAttr().Get()
    if not joints:
        raise RuntimeError("walk clip에 joints 속성이 없음 - asset 경로 확인 필요")

    trans_attr = src_anim.GetTranslationsAttr()
    rot_attr = src_anim.GetRotationsAttr()
    scale_attr = src_anim.GetScalesAttr()

    trans_times = trans_attr.GetTimeSamples()
    if not trans_times:
        raise RuntimeError("walk clip translations에 timeSample이 없음")
    loop_len = len(trans_times)
    has_scale = scale_attr.HasAuthoredValue()
    print(f"[bake] source loop length = {loop_len} frames, has_scale={has_scale}")

    target_prim = stage.DefinePrim(WALK_ANIM_PRIM_PATH, "SkelAnimation")
    target_anim = UsdSkel.Animation(target_prim)
    target_anim.CreateJointsAttr().Set(joints)
    out_trans = target_anim.CreateTranslationsAttr()
    out_rot = target_anim.CreateRotationsAttr()
    out_scale = target_anim.CreateScalesAttr() if has_scale else None

    for frame in range(target_frames):
        src_t = trans_times[frame % loop_len]
        out_trans.Set(trans_attr.Get(src_t), Usd.TimeCode(frame))
        out_rot.Set(rot_attr.Get(src_t), Usd.TimeCode(frame))
        if out_scale is not None:
            out_scale.Set(scale_attr.Get(src_t), Usd.TimeCode(frame))

    stage.RemovePrim(tmp_path)
    print(f"[bake] 완료: {WALK_ANIM_PRIM_PATH} 에 {target_frames} frame 반복 저장됨")
    print("[bake] pedestrian_crossing_controller.py의 WALK_ANIM_PRIM_PATH 상수를 이 경로로 맞출 것")


run()
