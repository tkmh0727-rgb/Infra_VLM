"""
Curb ramps that smoothly connect the crosswalk to the sidewalk.

Currently /World/Infrastructure/Sidewalk is a raised box with a hard
vertical curb face at the crosswalk boundary (see the screenshot from
2026-09-02: pedestrian/robot would have to step up a sheer wall). This
script inserts a sloped wedge mesh that bridges street level (crosswalk
top) to sidewalk top, flush with both surfaces.

PURELY ADDITIVE. Never edits /World/Infrastructure/Road, /Sidewalk, or
/Crosswalk -- those are PROTECTED_PRIMS in phase9_scenario_config.py and
must not be moved/reparented/deleted/attribute-changed by any Phase 9
script. This module only reads their bounding boxes.

Usage (inside an Isaac Sim MCP execute_script call, with the stage from
phase9_scenario_config.BASELINE_STAGE_PATH already open):

    import sys
    sys.path.insert(0, "/home/tupa/infra_vlm_isaacsim/isaac_sim/scripts")
    import create_curb_ramps as ramps
    ramps.inspect_curb_geometry()   # read-only, print detected numbers first
    ramps.create_curb_ramps()       # then actually create the meshes
"""

from pxr import Usd, UsdGeom, UsdShade, UsdPhysics, Gf
import omni.usd

ROAD_PATH = "/World/Infrastructure/Road"
SIDEWALK_PATH = "/World/Infrastructure/Sidewalk"
CROSSWALK_PATH = "/World/Infrastructure/Crosswalk"
RAMP_GROUP_PATH = "/World/Infrastructure/CurbRamps"
SIDEWALK_MATERIAL_PATH = "/World/Infrastructure/Materials/SidewalkConcrete"

BOUNDARY_TOLERANCE_M = 0.3  # max gap between crosswalk edge and sidewalk edge to count as "adjacent"


def _world_range(prim):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    return cache.ComputeWorldBound(prim).ComputeAlignedRange()


def _get_protected_prims(stage):
    road = stage.GetPrimAtPath(ROAD_PATH)
    sidewalk = stage.GetPrimAtPath(SIDEWALK_PATH)
    crosswalk = stage.GetPrimAtPath(CROSSWALK_PATH)
    if not (road and road.IsValid()):
        raise RuntimeError(f"{ROAD_PATH} not found -- check the stage is the Phase 9 baseline")
    if not (sidewalk and sidewalk.IsValid()):
        raise RuntimeError(f"{SIDEWALK_PATH} not found")
    if not (crosswalk and crosswalk.IsValid()):
        raise RuntimeError(f"{CROSSWALK_PATH} not found")
    return road, sidewalk, crosswalk


MIN_WIDTH_OVERLAP_M = 1.0  # a corner touch (e.g. SideWest/SideEast clipping the
# crosswalk's far corner by a few cm) must not be mistaken for a real curb
# boundary; require substantial overlap along the crosswalk's width axis.


def _find_ramp_edges(stage):
    """Read-only: figure out where each individual sidewalk piece's curb face
    borders the crosswalk, which axis is width vs. depth, and the two
    z-heights to bridge. Returns a list of edge dicts, one per detected curb
    boundary.

    Iterates the /Sidewalk group's direct children individually rather than
    using one bbox for the whole group -- the sidewalk here is a multi-piece
    network wrapping the whole intersection (NorthWest, NorthEast, SideWest,
    ...), so a single combined bbox spans the crosswalk's width entirely and
    never looks like an "edge". Children whose name contains "Ramp" are
    skipped so an already-built ramp (e.g. Ramp_NorthWest_Crosswalk) is never
    re-detected as a bare curb needing another one.
    """
    road, sidewalk, crosswalk = _get_protected_prims(stage)

    road_r = _world_range(road)
    cross_r = _world_range(crosswalk)

    road_z = road_r.GetMax()[2]
    cross_size = cross_r.GetMax() - cross_r.GetMin()
    # the crosswalk's longer footprint dimension is the direction people walk
    # across the road (depth axis); the shorter one is the crosswalk's own
    # width, which is also the width the curb ramp should be cut to.
    width_axis, depth_axis = (0, 1) if cross_size[0] < cross_size[1] else (1, 0)
    cross_min_w = cross_r.GetMin()[width_axis]
    cross_max_w = cross_r.GetMax()[width_axis]
    cross_min_d = cross_r.GetMin()[depth_axis]
    cross_max_d = cross_r.GetMax()[depth_axis]
    cross_center_u = (cross_min_w + cross_max_w) / 2.0

    edges = []
    checked = []
    for child in sidewalk.GetChildren():
        if "ramp" in child.GetName().lower():
            continue
        walk_r = _world_range(child)
        walk_z = walk_r.GetMax()[2]
        curb_h = walk_z - road_z
        overlap_w = min(cross_max_w, walk_r.GetMax()[width_axis]) - max(cross_min_w, walk_r.GetMin()[width_axis])
        checked.append((child.GetName(), overlap_w, curb_h))
        if overlap_w < MIN_WIDTH_OVERLAP_M or curb_h <= 0.001:
            continue

        walk_min_d = walk_r.GetMin()[depth_axis]
        walk_max_d = walk_r.GetMax()[depth_axis]
        ramp_width = overlap_w

        if abs(cross_min_d - walk_max_d) < BOUNDARY_TOLERANCE_M:
            edges.append({
                "name": child.GetName(), "boundary_d": (cross_min_d + walk_max_d) / 2.0,
                "side": "near", "ramp_width": ramp_width, "curb_h": curb_h, "walk_z": walk_z,
            })
        if abs(cross_max_d - walk_min_d) < BOUNDARY_TOLERANCE_M:
            edges.append({
                "name": child.GetName(), "boundary_d": (cross_max_d + walk_min_d) / 2.0,
                "side": "far", "ramp_width": ramp_width, "curb_h": curb_h, "walk_z": walk_z,
            })

    if not edges:
        raise RuntimeError(
            f"No per-piece sidewalk/crosswalk adjacency found within {BOUNDARY_TOLERANCE_M}m on "
            f"depth axis {depth_axis} (crosswalk range [{cross_min_d:.3f}, {cross_max_d:.3f}]). "
            f"Checked children (name, width-axis overlap, curb height): {checked}. "
            f"The geometry may not match the assumed layout -- inspect manually."
        )

    for edge in edges:
        edge.update(width_axis=width_axis, depth_axis=depth_axis, center_u=cross_center_u, road_z=road_z)
    return edges


def inspect_curb_geometry(stage=None):
    """Read-only. Print what the script detects before creating anything."""
    stage = stage or omni.usd.get_context().get_stage()
    edges = _find_ramp_edges(stage)
    axis_name = {0: "X", 1: "Y"}
    for e in edges:
        print(
            f"[curb_ramp] sidewalk_piece='{e['name']}' side={e['side']} "
            f"width_axis={axis_name[e['width_axis']]} "
            f"depth_axis={axis_name[e['depth_axis']]} boundary_depth={e['boundary_d']:.3f}m "
            f"ramp_width={e['ramp_width']:.3f}m curb_height={e['curb_h']:.3f}m "
            f"road_z={e['road_z']:.3f} sidewalk_z={e['walk_z']:.3f}"
        )
    return edges


def _make_ramp_mesh(stage, path, width_axis, depth_axis, center_u, ramp_width,
                     depth_street, depth_walk, z_street, z_walk):
    half_w = ramp_width / 2.0

    def pt(u, d, z):
        v = [0.0, 0.0, 0.0]
        v[width_axis] = u
        v[depth_axis] = d
        v[2] = z
        return Gf.Vec3f(*v)

    points = [
        pt(center_u - half_w, depth_street, z_street),  # 0
        pt(center_u + half_w, depth_street, z_street),  # 1
        pt(center_u + half_w, depth_walk, z_street),     # 2
        pt(center_u - half_w, depth_walk, z_street),     # 3
        pt(center_u - half_w, depth_walk, z_walk),       # 4
        pt(center_u + half_w, depth_walk, z_walk),       # 5
    ]

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4, 4, 4, 3, 3])
    mesh.CreateFaceVertexIndicesAttr([
        0, 1, 5, 4,   # sloped ramp surface
        3, 2, 5, 4,   # vertical face flush with the sidewalk curb line
        0, 1, 2, 3,   # bottom, flush with the road/crosswalk
        0, 3, 4,      # side wall (tapers from 0 at street end to curb_h at sidewalk end)
        1, 2, 5,      # side wall (mirror)
    ])
    mesh.CreateDoubleSidedAttr().Set(True)

    # bind the sidewalk's own concrete material instead of a flat gray
    # displayColor -- a flat unlit-looking gray slab reads as a glaring white
    # rectangle under RTX daylight on the ramp's steeply-angled surface and
    # visually clobbers the crosswalk stripes it partially overlaps.
    concrete = UsdShade.Material.Get(stage, SIDEWALK_MATERIAL_PATH)
    if concrete:
        UsdShade.MaterialBindingAPI(mesh.GetPrim()).Bind(concrete)
    else:
        mesh.GetDisplayColorAttr().Set([(0.55, 0.55, 0.55)])

    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    return mesh.GetPrim()


def create_curb_ramps(stage=None, slope_ratio=4.0, width_margin=0.05):
    """Create one ramp mesh per detected sidewalk/crosswalk boundary.

    slope_ratio: horizontal run per unit of rise (4 -> ~14 degree slope).
    The only place this run can physically go, without touching the
    protected Road/Sidewalk/Crosswalk prims, is out onto the crosswalk's own
    painted area -- so keep this low. slope_ratio=8 (run=1.2m on this
    scene's 0.15m curb) visibly buried ~2 of the 6 crosswalk stripes under a
    plain quad; slope_ratio=4 (run=0.6m) fits within about one stripe width.
    """
    stage = stage or omni.usd.get_context().get_stage()
    edges = _find_ramp_edges(stage)

    sidewalk = stage.GetPrimAtPath(SIDEWALK_PATH)
    existing_ramp_names = " ".join(
        c.GetName().lower() for c in sidewalk.GetChildren() if "ramp" in c.GetName().lower()
    )

    UsdGeom.Scope.Define(stage, RAMP_GROUP_PATH)

    created = []
    for e in edges:
        if e["name"].lower() in existing_ramp_names:
            print(f"[curb_ramp] skipping '{e['name']}' -- an existing ramp already covers this boundary")
            continue
        ramp_depth = e["curb_h"] * slope_ratio
        boundary_d = e["boundary_d"]
        # figure out which side of the boundary the road/crosswalk is on by
        # comparing against the sidewalk's own extent, then step ramp_depth
        # further out onto the road side for the "street" end of the wedge.
        sign = -1.0 if e["side"] == "near" else 1.0
        depth_street = boundary_d - sign * ramp_depth
        depth_walk = boundary_d

        path = f"{RAMP_GROUP_PATH}/Ramp_{e['name']}"
        prim = _make_ramp_mesh(
            stage, path,
            e["width_axis"], e["depth_axis"], e["center_u"],
            e["ramp_width"] - width_margin,
            depth_street, depth_walk,
            e["road_z"], e["walk_z"],
        )
        created.append(str(prim.GetPath()))
        print(f"[curb_ramp] created {prim.GetPath()} (depth {depth_street:.3f} -> {depth_walk:.3f}m)")

    return created
