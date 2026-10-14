"""
Step A: biped_demo_meters.usd의 prim 구조를 확인하기 위한 1회성 인스펙션 스크립트.

Isaac Sim Script Editor에 붙여넣어 실행하거나, isaacsim-mcp-server를 통해 실행한다.
출력 결과(defaultPrim, Skeleton path, joint 목록, upAxis)를 보고 아래 값들을 확정한다:
    - CHARACTER_ASSET_PATH의 primPath 인자
    - pedestrian_crossing_controller.py 상단의 SKELETON_PATH / ANIM 관련 상수

phase6a2 보고서의 조사 방식과 동일하게, 조인트 교집합 여부까지 함께 출력해
stand_walk_loop_in_place.skelanim.usd / stand_idle_loop.skelanim.usd와 실제로
호환되는지 재확인한다 (biped_demo는 호환된다고 보고서에 기록되어 있으나, 재검증 목적).
"""

import omni.usd
from pxr import Usd, UsdSkel, UsdGeom

ASSET_ROOT = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0"
BIPED_DEMO_URL = f"{ASSET_ROOT}/Isaac/People/Characters/biped_demo/biped_demo_meters.usd"
WALK_CLIP_URL = f"{ASSET_ROOT}/Isaac/People/Animations/stand_walk_loop_in_place.skelanim.usd"
IDLE_CLIP_URL = f"{ASSET_ROOT}/Isaac/People/Animations/stand_idle_loop.skelanim.usd"

INSPECT_PRIM_PATH = "/InspectBipedDemo"


def _print_joints(label, joints):
    print(f"  {label} ({len(joints)}): {list(joints)[:10]}{' ...' if len(joints) > 10 else ''}")


def run():
    stage = omni.usd.get_context().get_stage()

    # 임시 prim에 참조로 열어서 구조만 확인 (스테이지에 영구 반영 X, 끝나면 삭제)
    prim = stage.DefinePrim(INSPECT_PRIM_PATH, "Xform")
    prim.GetReferences().AddReference(BIPED_DEMO_URL)

    print(f"[inspect] defaultPrim of {BIPED_DEMO_URL} -> {prim.GetPrimStack()[0].layer.defaultPrim if prim.GetPrimStack() else 'N/A'}")
    print(f"[inspect] upAxis = {UsdGeom.GetStageUpAxis(stage)} (stage) vs asset root layer 확인 필요")

    skel_root = None
    for p in Usd.PrimRange(prim):
        print(f"  prim: {p.GetPath()} ({p.GetTypeName()})")
        if p.GetTypeName() == "SkelRoot":
            skel_root = p

    if skel_root is None:
        print("[inspect] SkelRoot를 찾지 못함 - 참조 경로 확인 필요")
        stage.RemovePrim(INSPECT_PRIM_PATH)
        return

    # SkelBindingAPI 로 직접 Skeleton 탐색
    binding_api = UsdSkel.BindingAPI(skel_root)
    skeleton = binding_api.GetSkeleton()
    if not skeleton:
        for p in Usd.PrimRange(skel_root):
            if p.GetTypeName() == "Skeleton":
                skeleton = UsdSkel.Skeleton(p)
                break

    if not skeleton:
        print("[inspect] Skeleton prim을 찾지 못함")
        stage.RemovePrim(INSPECT_PRIM_PATH)
        return

    skel_joints = set(skeleton.GetJointsAttr().Get() or [])
    print(f"[inspect] Skeleton path: {skeleton.GetPath()}")
    _print_joints("skeleton joints", skel_joints)

    # walk / idle 클립의 joint order와 비교
    for label, url in [("walk_in_place", WALK_CLIP_URL), ("idle", IDLE_CLIP_URL)]:
        clip_path = f"{INSPECT_PRIM_PATH}_{label}_clip"
        clip_prim = stage.DefinePrim(clip_path, "SkelAnimation")
        clip_prim.GetReferences().AddReference(url)
        anim = UsdSkel.Animation(clip_prim)
        clip_joints = set(anim.GetJointsAttr().Get() or [])
        _print_joints(f"{label} clip joints", clip_joints)
        compatible = clip_joints.issubset(skel_joints) or skel_joints.issubset(clip_joints) or clip_joints == skel_joints
        print(f"  -> {label} 호환 여부(issubset/equal 기준): {compatible}")
        stage.RemovePrim(clip_path)

    stage.RemovePrim(INSPECT_PRIM_PATH)
    print("[inspect] 완료 (임시 prim 정리됨)")


run()
