"""
Vehicle_Moving_01/02/03 signal-gated loop driver for dero_test_nav2.usd.

Drives the three real-vehicle actors under /World/Actors/Vehicles along a
straight-line spawn -> stop-line -> (through junction) -> exit -> despawn path,
gated on the live 4-way signal cycle from phase8_traffic_light_phases.py
(read via the debug:active_vehicles / debug:sub_state attributes that script
writes onto /World/Infrastructure/TrafficSignals every tick). On reaching
its despawn point a vehicle instantly loops back to its spawn point and
starts over -- this is a continuous-traffic background loop for the Nav2
test course, not a one-shot scenario.

The old /World/Scenario/Waypoints/* prims are leftover data from the
original T-junction phase8 scenario and do NOT match this file's actual
road layout (confirmed by comparing them against current vehicle spawn
positions and the real Road/*, RoadMarkings/StopLine_* prim bounding
boxes) -- waypoints here are hardcoded from the actual current geometry
instead. Stop-line targets are the real StopLine_EastWest_East /
StopLine_SideRoad prims' measured position, offset back by each vehicle's
own half-length (below) so the front bumper stops at the line, not the
pivot.

Vehicle_Moving_01 (ambulance) and Vehicle_Moving_03 (sedan01) share the
same lane/stop line (both approach from the east) -- there is no separate
per-vehicle lane offset for them, so without the collision-avoidance check
below they would drive to the exact same point and overlap. The
_blocked_by_neighbor() check makes a following vehicle hold back the
moment another vehicle is within its own+the other's half-length (+margin)
and roughly ahead of it, which naturally makes it queue behind a stopped
or slower leader anywhere on the shared path, not just at the stop line.

ScriptNode(OnPlaybackTick -> ScriptNode) interface: setup(db)/compute(db).
Module-level globals hold per-vehicle state since this embedded
interpreter cannot be trusted to reload edited top-level code -- see
project memory on the stale-import bug.
"""

# Isaac ScriptNode들은 전역 이름 공간 하나를 같이 쓴다. 이름이 겹치면 다른 스크립트의 함수가 불린다
# (2026-10: 이 파일과 pedestrian_crossing_controller.py의 _reset_state가 충돌해 Stop 때마다 TypeError, 직후
# Isaac이 멈추는 일이 반복됨). 그래서 setup/compute를 제외한 모듈 수준 이름은 모두 _vt_ 접두어를 쓴다.

import math
import time
import omni.usd
import omni.timeline
from pxr import UsdGeom, Gf

_vt_SIGNAL_BASE = "/World/Infrastructure/TrafficSignals"
_vt_SPEED = 45.0  # m/s (was 40 -- too fast; 15/25/35 -- too slow)
_vt_SAFETY_MARGIN = 1.0  # m, extra gap on top of the two vehicles' half-lengths
_vt_FORWARD_CONE_COS = 0.75  # cos(~41 deg) -- only an obstacle within this forward cone blocks motion.
# Narrowed from 0.5 (60 deg): with 2+ vehicles crossing paths in the junction
# (one turning, one going straight), each can end up inside the OTHER's wide
# forward cone simultaneously -- a mutual deadlock (both think the other is
# "ahead", both freeze forever). A tighter cone makes that far less likely.
# DEADLOCK_STALL_TICKS is the backstop in case it still happens anyway.
_vt_DEADLOCK_STALL_SECONDS = 3.0  # real timeline-seconds fully blocked (not signal-held,
# actually neighbor-blocked) before a vehicle just ignores the neighbor check and
# eases through -- guarantees no permanent freeze even if two vehicles' directions
# still happen to point at each other.
# Was DEADLOCK_STALL_TICKS=120 (a raw compute() tick count). That broke badly in
# this environment: ScriptNode compute() fires in unpredictable bursts (measured
# from a few hundred to tens of thousands of ticks between two step_simulation
# calls), so 120 ticks can flash by in a small fraction of a real second -- a
# vehicle simply queued behind a stopped leader (completely normal, not a real
# deadlock) got shoved through the leader almost instantly, looking like it
# drove straight through the other car. Tracking against timeline.get_current_time()
# instead (same clock phase8_traffic_light_phases.py uses for its own phase
# durations) ties this to actual elapsed time regardless of how bursty ticking is.
_vt_MAX_TURN_RATE_DEG = 400.0  # deg/s -- yaw smoothing so direction changes ease in
# instead of snapping instantly at each waypoint corner (was the "안 부드럽게,
# 끊기는" jerkiness reported at the turn -- each corner used to whip the heading
# straight to the next segment's angle in a single tick). Needs to be high
# enough to never actually become the bottleneck on a real curve (e.g.
# Vehicle_Moving_01's bezier turn needs ~106 deg/s on average just to keep the
# heading pointed the way the car is actually moving -- capping much below
# that made the visible facing direction lag behind the actual travel
# direction, which read as "차선을 정확하게 가지 못한다" even though the
# path itself was already geometrically correct). This is a safety clamp
# against a literal instant-snap, not a deliberate turn-rate limit.
_vt_STOP_ZONE_DISTANCE = 1.0  # m (was 2.0, per user) -- signal only affects the vehicle within this range of
# the stop line (like real driving: you react to the light as you approach the
# intersection, not only exactly on the paint line). Outside this range the
# vehicle drives freely regardless of signal state. (Was 6.0, narrowed to 2.0
# per user request.)

# waypoints: (spawn, stopline, exit, despawn) are all fixed coordinates below --
# spawn used to be "wherever the actor's translate happened to be when setup()
# last ran", which silently relocated the spawn point to wherever the car was
# sitting at the moment of a Stop/Play (e.g. right at the stop line, if that's
# where it happened to be) -- fixed by hardcoding it like the other waypoints.
# half_length = vehicle's own extent (m) along its forward axis / 2, measured
# from each real-vehicle USD's local bbox (see infra_vlm session notes) --
# used to stop the front bumper at the stop line / clear a leader by enough gap.


def _vt_quadratic_bezier_samples(p0, p1, p2, n):
    """n points sampled at t=1/n..1 along the quadratic bezier p0->p1->p2 (excludes
    t=0/p0, since that's already the preceding waypoint in the list). p1 is a pure
    corner control point, not a point the path passes through -- placing it at
    (p2.x, p0.y) makes the curve start exactly tangent to p0's incoming direction
    and end exactly tangent to p2's outgoing direction (a proper quarter-turn arc,
    not a sequence of straight segments with mismatched, hand-guessed corners)."""
    pts = []
    for i in range(1, n + 1):
        t = i / n
        u = 1.0 - t
        x = u * u * p0[0] + 2 * u * t * p1[0] + t * t * p2[0]
        y = u * u * p0[1] + 2 * u * t * p1[1] + t * t * p2[1]
        pts.append((x, y))
    return pts


# Vehicle_Moving_01's right turn: a smooth arc from the stop line (heading -X)
# into the NorthSouth road's right-hand lane (x=1.5, heading +Y), built as a
# real quadratic-bezier arc rather than 3-4 hand-placed straight segments --
# the straight-segment version looked unnatural and drifted off the target
# lane on exit (reported by user), because each corner's incoming/outgoing
# direction didn't actually match the next segment's direction.
_vt_V01_STOPLINE = (8.837, 3.0)     # = the stop line point itself (gate is skipped for this vehicle)
_vt_V01_TURN_ENTRY = (6.0, 3.0)     # short straight lead-in past the line, THEN the curve starts here --
# was 8.837 (right at the line, 7.3m leg -> too weak/gradual), then 5.0, then
# 3.0 (1.5m leg -> too tight, the 90-degree turn no longer read as a proper
# right angle, just a diagonal cut) -- 4.5m leg is the middle ground: still a
# clearly-tighter-than-original turn, but long enough to actually look like a
# real 90-degree corner while it happens.
_vt_V01_TURN_EXIT = (1.5, 6.0)     # on the NorthSouth road, already heading +Y
_vt_V01_TURN_CORNER = (_vt_V01_TURN_EXIT[0], _vt_V01_TURN_ENTRY[1])  # (1.5, 3.0) -- makes tangents line up exactly
_vt_V01_TURN_SAMPLES = _vt_quadratic_bezier_samples(_vt_V01_TURN_ENTRY, _vt_V01_TURN_CORNER, _vt_V01_TURN_EXIT, 24)  # was 14 --
# finer sampling makes each per-tick step smaller, so an occasional Fabric-sync
# glitch (see the arrival-stuck bug found this session) overshoots by less,
# reducing the chance it visibly cuts into the oncoming lane before correcting.

# Vehicle_Moving_02's left turn: from the NorthSouth road's south-bound
# (west side, x=-1.5) lane, gated on Vehicle_North at the real StopLine_SideRoad
# marking, into the EastWest_East road's east-bound (south side, y=0) lane.
# Same tangent-matching-corner bezier construction as V01's right turn, just
# built for a -Y (south) -> +X (east) turn instead of -X (west) -> +Y (north).
_vt_V02_STOPLINE_FACE = (-1.5, 8.4)  # StopLine_SideRoad marking's own position (lane x, line y)
_vt_V02_HALF_LENGTH = 1.77            # suv02's own length/2 (established when it was first placed)
_vt_V02_STOPLINE = (_vt_V02_STOPLINE_FACE[0], _vt_V02_STOPLINE_FACE[1] + _vt_V02_HALF_LENGTH)  # front bumper stops AT the line
_vt_V02_TURN_ENTRY = (-1.5, 3.0)     # short straight lead-in past the line before the curve starts (tight turn, as V01)
_vt_V02_TURN_EXIT = (6.5, 0.0)       # just past the junction's east edge (x=6.1), on the eastbound lane
_vt_V02_TURN_CORNER = (_vt_V02_TURN_ENTRY[0], _vt_V02_TURN_EXIT[1])  # (-1.5, 0.0) -- makes tangents line up exactly
_vt_V02_TURN_SAMPLES = _vt_quadratic_bezier_samples(_vt_V02_TURN_ENTRY, _vt_V02_TURN_CORNER, _vt_V02_TURN_EXIT, 24)

_vt_VEHICLES = {
    # all three active together per user request -- collision avoidance between
    # them is handled generically by _blocked_by_neighbor() below (distance +
    # forward-cone check using each vehicle's own half_length), not anything
    # specific to which two vehicles happen to be near each other.
    "/World/Actors/Vehicles/Vehicle_Moving_02": {  # suv02, north approach, left turn onto EastWest_East
        "signal": "Vehicle_North",
        "half_length": _vt_V02_HALF_LENGTH,
        "spawn": (-1.5, 34.0),          # north of the junction, on the south-bound (west) lane (was 30, moved back per user; road extends to y=35.6)
        "spawn_yaw": -90.0,             # facing south
        "stopline_face": _vt_V02_STOPLINE_FACE,
        "stopline_axis": "y",           # front bumper offset applied along -y (heading south)
        "gate_at_stopline": True,       # per user: left turn DOES wait for Vehicle_North's signal
        "decel_distance": 4.0,
        "decel_min_speed_factor": 0.35,
        "stop_pause_seconds": 0.0,
        "path_after_stopline": [_vt_V02_TURN_ENTRY] + _vt_V02_TURN_SAMPLES + [(35.0, 0.0)],
        "slow_waypoint_indices": set(range(2, 3 + len(_vt_V02_TURN_SAMPLES))),
        "turn_speed_factor": 0.9,  # was 0.3, 0.45, 0.6, 0.75 -- still too slow through the turn, per user
        # suv02's 4 tire Pivot Xforms -- see _spin_wheel_simple, these are
        # purpose-built pivots (distinct, symmetric per-corner translate,
        # clean rotateXYZ=(0,0,0) baseline) so no mesh-center correction needed.
        # radius from the tire mesh's own bbox (5.41x46.22x46.97 native units
        # * 0.01 scale -> ~0.466m diameter).
        "wheels_simple": {
            "paths": [
                "RealVehicle/Car/Left_Front_Tire_Pivot", "RealVehicle/Car/Right_Front_Tire_Pivot",
                "RealVehicle/Car/Left_Back_Tire_Pivot", "RealVehicle/Car/Right_Back_Tire_Pivot",
            ],
            "radius_m": 0.233,
        },
    },
    "/World/Actors/Vehicles/Vehicle_Moving_01": {  # sedan03 (swapped from ambulance -- no separate wheel
        # geometry to spin; sedan03 has clean FL/FR/RL/RR wheel meshes), east approach, right turn onto NorthSouth
        "signal": "Vehicle_East",
        "half_length": 2.237,
        "spawn": (35.0, 3.0),           # further back than 03's spawn, behind it on the same EastWest_East lane
        "stopline_face": (6.6, 3.0),    # same physical StopLine_EastWest_East line as 03
        "stopline_axis": "x",
        "gate_at_stopline": False,      # right turn on red is fine, per user -- never held by the signal
        "decel_distance": 4.0,          # m -- start easing off SPEED this far before the stop line (was 8.0, too gradual)
        "decel_min_speed_factor": 0.35, # speed at the line itself, as a fraction of SPEED (was 0.12, too slow)
        "stop_pause_seconds": 0.8,      # re-added per user request -- brief stop at the line before turning (was 0.6, then removed, now back)
        # 우회전 뒤 지나는 로봇 횡단보도(CW_N, world x[-3.1, 3.1] y[4.9, 7.9]): 보행자 녹색이면 그 앞에서 정지
        "yield_crosswalk": {"rect": (-3.1, 3.1, 4.9, 7.9), "signal": "Pedestrian_South", "margin": 0.5},
        # right turn: a real bezier arc (see _V01_TURN_SAMPLES above) from the
        # stop line into the NorthSouth road's right-hand (east side, x=+1.5)
        # lane for northbound traffic, then straight north to despawn well
        # inside that road's span (NorthSouth road is x:[-3.1,3.1] y:[4.6,35.6]).
        "path_after_stopline": [_vt_V01_TURN_ENTRY] + _vt_V01_TURN_SAMPLES + [(1.5, 30.0)],
        # the short lead-in point plus every bezier sample point is driven at
        # turn_speed_factor instead of SPEED; the final straight run to
        # despawn (last index) is back to full speed.
        "slow_waypoint_indices": set(range(2, 3 + len(_vt_V01_TURN_SAMPLES))),
        "turn_speed_factor": 0.9,  # matched to V02's tuned value
        # sedan03's 4 wheel meshes -- spun around their own local X axis (each
        # wheel mesh's own bbox is 24.9 units wide on X vs 63.55 on Y/Z, i.e.
        # X is the thin/axle direction) by however far the car actually moves
        # each tick, rolling-without-slipping style (angle = distance/radius).
        "wheels": {
            "paths": ["RealVehicle/FL_Wheel", "RealVehicle/FR_Wheel", "RealVehicle/RL_Wheel", "RealVehicle/RR_Wheel"],
            "radius_m": 0.31775,
        },
    },
    "/World/Actors/Vehicles/Vehicle_Moving_03": {  # sedan01, east approach (same lane as 01 -- collision
        # avoidance below keeps them from overlapping; no separate wheel geometry on this model)
        "signal": "Vehicle_East",
        "half_length": 2.065,
        "spawn": (20.0, 3.0),
        "stopline_face": (6.6, 3.0),
        "stopline_axis": "x",
        "gate_at_stopline": True,
        "decel_distance": 4.0,
        "decel_min_speed_factor": 0.35,
        "path_after_stopline": [(-6.5, 0.0), (-30.0, 0.0)],
    },
}

for _cfg in _vt_VEHICLES.values():
    fx, fy = _cfg["stopline_face"]
    if _cfg["stopline_axis"] == "x":
        _cfg["stopline"] = (fx + _cfg["half_length"], fy)
    else:
        _cfg["stopline"] = (fx, fy + _cfg["half_length"])

_vt_ARRIVAL_TOLERANCE = 0.1  # m -- was bumped to 0.5 to dodge a one-off stuck-at-0.1058
# incident, but that turned out to be stale Fabric state (fixed by a full Stop/Play,
# not by this), and 0.5 is bigger than the ~0.25-0.6m spacing between the turn's
# bezier sample points -- it made the car "arrive" at (and snap through) several
# fine curve points in one tick, skipping the yaw update that only runs on ticks
# that actually travel (see the arrival branch below, which now also updates yaw
# for exactly this reason). Back to 0.1 for real curve fidelity.

_vt_state = {}  # path -> {"index": int, "spawn": (x,y), "z": float}
_vt_timeline_sub = None
_vt_last_wall_time = None


def _vt_get_ops(prim):
    xf = UsdGeom.Xformable(prim)
    t_op = r_op = None
    for op in xf.GetOrderedXformOps():
        if op.GetOpName() == "xformOp:translate":
            t_op = op
        elif op.GetOpName() == "xformOp:rotateXYZ":
            r_op = op
    return t_op, r_op


_vt_wheel_base = {}  # full wheel prim path -> (base Gf.Matrix4d, pivot Gf.Vec3d), cached once


def _vt_get_wheel_base(stage, full_path):
    cached = _vt_wheel_base.get(full_path)
    if cached is not None:
        return cached
    prim = stage.GetPrimAtPath(full_path)
    if not prim.IsValid():
        return None
    xf = UsdGeom.Xformable(prim)
    base = xf.GetLocalTransformation()
    # mesh child's own local bbox center -- the wheel Xform's translate/rotate
    # is an identical shared placeholder across all 4 wheels (confirmed by
    # inspection), the actual per-wheel position lives in the mesh vertices,
    # so we must pivot around the MESH's own center, not this Xform's origin,
    # or the wheel visibly orbits/wobbles instead of spinning in place.
    mesh_prim = stage.GetPrimAtPath(f"{full_path}/{prim.GetName()}")
    mesh = UsdGeom.Mesh(mesh_prim)
    ext = mesh.GetExtentAttr().Get() if mesh else None
    if ext:
        pivot = Gf.Vec3d(*[(ext[0][i] + ext[1][i]) / 2.0 for i in range(3)])
    else:
        pivot = Gf.Vec3d(0, 0, 0)
    result = (base, pivot)
    _vt_wheel_base[full_path] = result
    return result


def _vt_spin_wheel(stage, full_path, angle_deg):
    cached = _vt_get_wheel_base(stage, full_path)
    if cached is None:
        return
    base, pivot = cached
    prim = stage.GetPrimAtPath(full_path)
    xf = UsdGeom.Xformable(prim)
    spin = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), angle_deg))
    # pivot around the mesh's own center (in its local space), THEN apply the
    # wheel's existing authored transform on top, unchanged.
    combined = Gf.Matrix4d(1.0).SetTranslate(-pivot) * spin * Gf.Matrix4d(1.0).SetTranslate(pivot) * base
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(combined)


def _vt_spin_wheel_simple(stage, full_path, angle_deg):
    """For wheels with a dedicated, purpose-built pivot Xform already centered
    on the wheel (suv02's Left/Right_Front/Back_Tire_Pivot -- confirmed via
    inspection: each has its own distinct, front/back/left/right-symmetric
    translate and a clean rotateXYZ=(0,0,0) baseline), spinning is just
    setting that pivot's own rotateXYZ.x -- no mesh-center bbox correction
    needed like sedan03's shared-placeholder-transform wheels required."""
    prim = stage.GetPrimAtPath(full_path)
    if not prim.IsValid():
        return
    _, r_op = _vt_get_ops(prim)
    if r_op is not None:
        r_op.Set(Gf.Vec3d(angle_deg, 0, 0))


def _vt_reset_state(stage):
    global _vt_state
    _vt_state = {}
    for path, cfg in _vt_VEHICLES.items():
        prim = stage.GetPrimAtPath(path)
        t_op, r_op = _vt_get_ops(prim)
        z = t_op.Get()[2] if t_op is not None else 0.101
        yaw = r_op.Get()[2] if r_op is not None else 180.0
        sx, sy = cfg["spawn"]
        if t_op is not None:
            t_op.Set(Gf.Vec3d(sx, sy, z))  # snap visibly back to the fixed spawn point too
        if r_op is not None:
            r_op.Set(Gf.Vec3d(0, 0, yaw))
        _vt_state[path] = {"index": 0, "spawn": (sx, sy), "z": z, "yaw": yaw, "wheel_angle": 0.0}


def _vt_on_timeline_event(event):
    if event.type == int(omni.timeline.TimelineEventType.STOP):
        stage = omni.usd.get_context().get_stage()
        _vt_reset_state(stage)


def setup(db):
    global _vt_timeline_sub, _vt_last_wall_time
    _vt_last_wall_time = None
    stage = omni.usd.get_context().get_stage()
    _vt_reset_state(stage)
    timeline = omni.timeline.get_timeline_interface()
    _vt_timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(_vt_on_timeline_event)


def _vt_read_signal_gate(stage):
    prim = stage.GetPrimAtPath(_vt_SIGNAL_BASE)
    if not prim.IsValid():
        return set(), "red", set()
    active_attr = prim.GetAttribute("debug:active_vehicles")
    sub_attr = prim.GetAttribute("debug:sub_state")
    peds_attr = prim.GetAttribute("debug:active_peds")
    active = set((active_attr.Get() or "").split(",")) if active_attr.IsValid() else set()
    sub_state = sub_attr.Get() if sub_attr.IsValid() else "red"
    peds = set((peds_attr.Get() or "").split(",")) if peds_attr.IsValid() else set()
    return active, sub_state, peds


def _vt_in_rect(x, y, rect, margin):
    x0, x1, y0, y1 = rect
    return x0 - margin <= x <= x1 + margin and y0 - margin <= y <= y1 + margin


def _vt_smooth_yaw(current, target, max_rate_deg, dt):
    diff = (target - current + 180.0) % 360.0 - 180.0  # shortest signed angle, (-180,180]
    max_step = max_rate_deg * dt
    if diff > max_step:
        diff = max_step
    elif diff < -max_step:
        diff = -max_step
    return current + diff


def _vt_blocking_neighbor(path, cx, cy, ux, uy, half_length, positions, safety_margin=_vt_SAFETY_MARGIN, cone_cos=_vt_FORWARD_CONE_COS):
    """Returns the path of the neighbor currently blocking `path`'s forward cone
    within the safety distance, or None. (Used to also return a plain bool --
    now returns the identity so the caller can tell simple single-direction
    queueing (only I am blocked) apart from a genuine mutual stand-off (we are
    blocking each other) -- see the deadlock-backstop note below.)"""
    for other_path, (ox, oy) in positions.items():
        if other_path == path:
            continue
        dx, dy = ox - cx, oy - cy
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            continue
        safety = half_length + _vt_VEHICLES[other_path]["half_length"] + safety_margin
        if dist >= safety:
            continue
        forward_dot = (dx * ux + dy * uy) / dist
        if forward_dot >= cone_cos:
            return other_path
    return None


def _vt_is_mutual_block(path, other_path, cx, cy, positions, safety_margin, cone_cos):
    """True if `other_path` is ALSO currently blocked by `path` (i.e. each
    vehicle's forward cone points at the other) -- a genuine crossing-path
    stand-off, as opposed to plain single-direction queueing behind a leader
    (e.g. waiting at a red light), which should never time out."""
    other_st = _vt_state.get(other_path)
    if other_st is None:
        return False
    other_yaw = other_st.get("yaw")
    if other_yaw is None:
        return False
    ox, oy = positions[other_path]
    rad = math.radians(other_yaw)
    nux, nuy = math.cos(rad), math.sin(rad)
    dx, dy = cx - ox, cy - oy
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return True
    safety = _vt_VEHICLES[path]["half_length"] + _vt_VEHICLES[other_path]["half_length"] + safety_margin
    if dist >= safety:
        return False
    forward_dot = (dx * nux + dy * nuy) / dist
    return forward_dot >= cone_cos


_vt_tick_count = 0
_vt_accum_dt = 0.0


def compute(db):
    global _vt_last_wall_time, _vt_tick_count, _vt_accum_dt

    # Neither time.time() wall-clock dt nor timeline.get_current_time() delta
    # produced sane accumulated dt across many compute() calls in this session
    # (both stayed ~0 despite hundreds of ticks and real/sim time visibly
    # advancing) -- this ScriptNode is empirically getting invoked ~7.7-8.2x
    # per requested physics frame (measured directly: 932 ticks / 120 steps and
    # 1010 ticks / 123 steps), root cause not identified. Using a fixed per-tick
    # dt scaled down by that measured ratio as a stand-in for a real per-tick
    # delta, so SPEED is at least approximately calibrated to real seconds --
    # NOT exact, ask the user to eyeball actual speed and adjust SPEED if it
    # still looks off.
    TICKS_PER_FRAME = 8.0
    dt = (1.0 / 60.0) / TICKS_PER_FRAME
    _vt_last_wall_time = 0.0

    stage = omni.usd.get_context().get_stage()
    _vt_tick_count += 1
    _vt_accum_dt += dt
    debug_prim = stage.GetPrimAtPath(_vt_SIGNAL_BASE)
    if debug_prim.IsValid():
        for name, val in [("debug:veh_tick_count", float(_vt_tick_count)), ("debug:veh_accum_dt", _vt_accum_dt)]:
            attr = debug_prim.GetAttribute(name)
            if not attr.IsValid():
                from pxr import Sdf
                attr = debug_prim.CreateAttribute(name, Sdf.ValueTypeNames.Double)
            attr.Set(val)

    if dt <= 0.0:
        return True

    active_signals, sub_state, active_peds = _vt_read_signal_gate(stage)

    prims = {}
    positions = {}
    for path in _vt_VEHICLES:
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            continue
        t_op, r_op = _vt_get_ops(prim)
        if t_op is None:
            continue
        prims[path] = (prim, t_op, r_op)
        cur = t_op.Get()
        positions[path] = (cur[0], cur[1])

    for path, cfg in _vt_VEHICLES.items():
        if path not in prims:
            continue
        _, t_op, r_op = prims[path]
        st = _vt_state.setdefault(path, {"index": 0, "spawn": cfg["spawn"], "z": 0.101})

        waypoints = [st["spawn"], cfg["stopline"]] + cfg["path_after_stopline"]
        idx = st["index"]
        cx, cy = positions[path]

        # Signal only matters within STOP_ZONE_DISTANCE of the stop line, and
        # only while still approaching it (idx 0) or sitting exactly on it
        # (idx 1) -- once past the line (idx >= 2) the crossing is already
        # committed and the signal no longer applies, same as real driving.
        # Some vehicles (e.g. a right turn) skip this gate entirely (right
        # turn on red is fine, per user).
        if cfg.get("gate_at_stopline", True) and idx in (0, 1):
            slx, sly = cfg["stopline"]
            dist_to_line = math.hypot(slx - cx, sly - cy)
            if dist_to_line <= _vt_STOP_ZONE_DISTANCE:
                is_go = sub_state in ("green", "yellow") and cfg["signal"] in active_signals
                if not is_go:
                    continue  # hold wherever we are in the zone, no movement
                # is_go: fall through and drive toward waypoints[idx+1] below.
                # When idx==1 that's waypoints[2] (exit) -- st["index"] advances
                # via the arrival check once we actually get there, never bumped
                # here, or the vehicle would skip straight from the stop line to
                # despawn without ever heading to exit.

        # Independent of the signal gate above: a full stop held at the line
        # for stop_pause_seconds before proceeding (real driving doesn't snap
        # straight from decelerating into a turn -- it actually stops for a
        # beat first, signal or not). Only meaningful once actually arrived
        # (idx==1); does nothing for vehicles with stop_pause_seconds unset/0.
        pause_total = cfg.get("stop_pause_seconds", 0.0)
        if idx == 1 and pause_total > 0.0 and not st.get("stop_pause_done", False):
            # stop_pause_done distinguishes "already served this arrival's pause"
            # from "not started yet" -- stop_timer alone can't do that, since it
            # also needs to reset to None when the pause finishes (to fall
            # through to movement that same tick). Without this separate flag,
            # idx stays 1 for the ENTIRE stopline->turn-entry leg (idx only
            # advances on arrival at the *next* waypoint, not right after the
            # pause), so the very next tick saw stop_timer back at None and
            # treated it as a brand new arrival -- restarting the full pause
            # from scratch, forever: 0.8s pause -> one tick of movement -> 0.8s
            # pause -> one tick... which looked just like the car being stuck.
            remaining = st.get("stop_timer")
            if remaining is None:
                remaining = pause_total
            remaining -= dt
            if remaining > 0.0:
                st["stop_timer"] = remaining
                continue  # still holding at the line
            st["stop_timer"] = None
            st["stop_pause_done"] = True  # pause finished -- fall through and drive on

        target = waypoints[idx + 1]
        tx, ty = target
        dx, dy = tx - cx, ty - cy
        dist = math.hypot(dx, dy)

        if dist <= _vt_ARRIVAL_TOLERANCE:
            if idx == len(waypoints) - 2:
                # reached despawn -- loop back to spawn instantly
                sx, sy = st["spawn"]
                t_op.Set(Gf.Vec3d(sx, sy, st["z"]))
                positions[path] = (sx, sy)
                st["index"] = 0
                st["stop_pause_done"] = False  # re-arm the stopline pause for the next lap
                st["crosswalk_entered"] = False
                st["yaw"] = cfg.get("spawn_yaw", 180.0)
                if r_op is not None:
                    r_op.Set(Gf.Vec3d(0, 0, st["yaw"]))
            else:
                t_op.Set(Gf.Vec3d(tx, ty, st["z"]))
                positions[path] = (tx, ty)
                st["index"] = idx + 1
                # also face the direction just travelled -- otherwise a tick that
                # arrives-and-snaps (common on closely-spaced turn curve points)
                # skips the yaw update entirely, since that used to only happen
                # in the "still travelling" branch below, leaving the car's
                # facing stuck pointing the old direction through the whole turn.
                if r_op is not None and dist > 1e-6:
                    target_yaw = math.degrees(math.atan2(dy, dx))
                    st["yaw"] = _vt_smooth_yaw(st.get("yaw", target_yaw), target_yaw, _vt_MAX_TURN_RATE_DEG, dt)
                    r_op.Set(Gf.Vec3d(0, 0, st["yaw"]))
            continue

        ux, uy = dx / dist, dy / dist
        # while turning (on the fine curve waypoints), use a much tighter
        # margin/cone -- a turning car crawling through closely-spaced curve
        # points was stopping for any other vehicle merely near its target
        # lane (e.g. already on the road it's merging into, further along and
        # moving away), not an actual collision risk. Straight-line following
        # still uses the full margin/cone.
        is_turning = (idx + 1) in cfg.get("slow_waypoint_indices", ())
        margin = 0.3 if is_turning else _vt_SAFETY_MARGIN
        cone = 0.9 if is_turning else _vt_FORWARD_CONE_COS  # cos(~26 deg) while turning
        blocker = _vt_blocking_neighbor(path, cx, cy, ux, uy, cfg["half_length"], positions, margin, cone)
        if blocker is not None:
            if not _vt_is_mutual_block(path, blocker, cx, cy, positions, margin, cone):
                # plain single-direction queueing (e.g. behind a car stopped at a
                # red light) -- the leader isn't stuck forever, it's just not
                # moving THIS tick, so wait indefinitely, no timeout. Applying a
                # timeout here (the old bug) made a following car shove straight
                # through a leader that was legitimately going to sit still for
                # many seconds (a full red-light phase easily exceeds any
                # reasonable timeout), which looked like driving through it.
                st["blocked_since"] = None
                continue
            now = omni.timeline.get_timeline_interface().get_current_time()
            blocked_since = st.get("blocked_since")
            if blocked_since is None:
                st["blocked_since"] = now
                continue  # queue behind whoever's ahead, don't move this tick
            if (now - blocked_since) < _vt_DEADLOCK_STALL_SECONDS:
                continue  # still within the normal "wait for leader" window
            # deadlock backstop: a genuine MUTUAL stand-off (both vehicles'
            # forward cones point at each other -- only possible with crossing
            # paths, e.g. two turns overlapping in the junction) persisted too
            # long -- ignore the check this tick and ease through anyway rather
            # than freeze permanently.
        else:
            st["blocked_since"] = None

        if (idx + 1) in cfg.get("slow_waypoint_indices", ()):
            speed = _vt_SPEED * cfg.get("turn_speed_factor", 1.0)
        elif idx + 1 == 1 and cfg.get("decel_distance", 0.0) > 0.0 and dist <= cfg["decel_distance"]:
            # easing off SPEED on the final approach to the stop line, instead
            # of driving at full speed right up to it and then instantly
            # dropping to turn speed -- linear ramp, dist==decel_distance is
            # full SPEED, dist==0 (at the line) is decel_min_speed_factor*SPEED.
            min_factor = cfg.get("decel_min_speed_factor", 0.15)
            ramp = min_factor + (1.0 - min_factor) * (dist / cfg["decel_distance"])
            speed = _vt_SPEED * ramp
        else:
            speed = _vt_SPEED
        step = min(speed * dt, dist)
        new_pos = (cx + ux * step, cy + uy * step)
        # 보행자 보호 (2026-11-03): 우회전 후 지나는 횡단보도의 보행자 신호가 녹색(점멸 포함)이면 앞 범퍼가
        # 횡단보도(+여유)에 닿기 직전에 정지하고, 녹색이 끝나면 통과. 이미 들어선 뒤에는 멈추지 않음.
        # 로봇 위치와 무관하게 신호만으로 정해지므로 모든 판단 방법이 같은 배경 교통을 받는다.
        yc = cfg.get("yield_crosswalk")
        if yc and not st.get("crosswalk_entered", False):
            front_now = (cx + ux * cfg["half_length"], cy + uy * cfg["half_length"])
            front_next = (new_pos[0] + ux * cfg["half_length"], new_pos[1] + uy * cfg["half_length"])
            if _vt_in_rect(*front_now, yc["rect"], yc["margin"]):
                st["crosswalk_entered"] = True
            elif _vt_in_rect(*front_next, yc["rect"], yc["margin"]) and yc["signal"] in active_peds:
                continue
        t_op.Set(Gf.Vec3d(new_pos[0], new_pos[1], st["z"]))
        positions[path] = new_pos
        if r_op is not None:
            target_yaw = math.degrees(math.atan2(uy, ux))
            st["yaw"] = _vt_smooth_yaw(st.get("yaw", target_yaw), target_yaw, _vt_MAX_TURN_RATE_DEG, dt)
            r_op.Set(Gf.Vec3d(0, 0, st["yaw"]))

        wheels = cfg.get("wheels")
        if wheels:
            st["wheel_angle"] = (st.get("wheel_angle", 0.0) + math.degrees(step / wheels["radius_m"])) % 360.0
            for rel_path in wheels["paths"]:
                _vt_spin_wheel(stage, f"{path}/{rel_path}", st["wheel_angle"])

        wheels_simple = cfg.get("wheels_simple")
        if wheels_simple:
            st["wheel_angle"] = (st.get("wheel_angle", 0.0) + math.degrees(step / wheels_simple["radius_m"])) % 360.0
            for rel_path in wheels_simple["paths"]:
                _vt_spin_wheel_simple(stage, f"{path}/{rel_path}", st["wheel_angle"])

    return True
