import omni.usd
import omni.timeline
from pxr import UsdShade, Gf, Sdf

BASE = "/World/Infrastructure/TrafficSignals"
LENS_BASE = "/World/Infrastructure/TrafficSignalLenses"

# time.time() measured from OUTSIDE Isaac Sim (a plain shell `date`) does not
# track a fixed ratio against time.time() read INSIDE this Isaac Sim process --
# two back-to-back measurements gave a ~16x speedup, then a ~2.7x slowdown, in
# the same session. That inconsistency means the two are very likely reading
# two different system clocks entirely (this Isaac Sim process and the shell
# are probably in separate containers/environments), so no fixed correction
# factor on time.time() can be reliable here.
# Using the simulation's OWN timeline time instead: it doesn't match a real
# stopwatch exactly (it lags behind wall-clock when rendering is heavy, since
# it advances with actual simulated frames), but it IS internally exact and
# consistent -- 14.0 here always means exactly 14 simulated seconds, the same
# clock vehicle_traffic_controller.py's gate check reads via this script's
# active_vehicles/sub_state output, so the light and the vehicle it gates
# always agree with each other even if neither matches a human's stopwatch
# perfectly.
# TO ADJUST BY HAND: just change GREEN_DURATION/YELLOW_DURATION below to
# whatever feels right when you watch it live, then have Claude (or you,
# following the same delete_object+create_action_graph recreation pattern
# used throughout this session) recreate this ScriptNode's Action Graph --
# a plain Stop/Play does not reliably pick up an edited script file here.
GREEN_DURATION = 50.0
YELLOW_DURATION = 4.0
PHASE_DURATION = GREEN_DURATION + YELLOW_DURATION

PHASES = [
    ["Vehicle_South"],
    ["Vehicle_West"],
    ["Vehicle_North"],
    ["Vehicle_East", "Pedestrian_South", "Pedestrian_North"],
]

ALL_SIGNALS = ["Vehicle_South", "Vehicle_West", "Vehicle_North", "Vehicle_East",
               "Pedestrian_South", "Pedestrian_North"]

# bright HDR-style emissive values so the change reads clearly even under daylight lighting
RED_EMISSIVE_ON = Gf.Vec3f(30.0, 0.2, 0.2)
RED_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)
GREEN_EMISSIVE_ON = Gf.Vec3f(0.2, 30.0, 1.5)
GREEN_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)

# diffuse color also swaps; OFF keeps a dim tint of the lens's own color (like a dark
# tinted-glass lens catching ambient light) instead of flat near-black, so an unlit bulb
# still reads as "a red/green lens" rather than a plain dark sphere
RED_DIFFUSE_ON = Gf.Vec3f(0.9, 0.0, 0.0)
GREEN_DIFFUSE_ON = Gf.Vec3f(0.0, 0.9, 0.1)
RED_DIFFUSE_OFF = Gf.Vec3f(0.14, 0.02, 0.02)
GREEN_DIFFUSE_OFF = Gf.Vec3f(0.02, 0.14, 0.04)

YELLOW_EMISSIVE_ON = Gf.Vec3f(30.0, 22.0, 0.0)
YELLOW_EMISSIVE_OFF = Gf.Vec3f(0.0, 0.0, 0.0)
YELLOW_DIFFUSE_ON = Gf.Vec3f(0.9, 0.7, 0.0)
YELLOW_DIFFUSE_OFF = Gf.Vec3f(0.14, 0.11, 0.02)

# pedestrian panels keep their baked pictogram texture; only emissive glow + diffuse
# brightness are toggled on the duplicated OmniPBR-style shader (Ped_Red_Mat/Ped_Green_Mat).
# Red's background grid (unlike green's naturally-dark backdrop) is diffuse-bright in the
# source texture, so its ON-state diffuse is kept low to preserve figure/background contrast.
PED_EMISSIVE_OFF = 0.0
PED_DIFFUSE_OFF = Gf.Vec3f(0.15, 0.15, 0.15)
PED_GREEN_EMISSIVE_ON = 2000.0
PED_GREEN_DIFFUSE_ON = Gf.Vec3f(0.8, 0.8, 0.8)
PED_RED_EMISSIVE_ON = 3000.0
PED_RED_DIFFUSE_ON = Gf.Vec3f(0.30, 0.12, 0.12)

_elapsed = 0.0
_last_state = None
_shaders = {}
_last_wall_time = None
_timeline_sub = None


def _get_shader(stage, signal_name, color_name):
    key = (signal_name, color_name)
    shader = _shaders.get(key)
    if shader is not None:
        return shader
    # vehicle signals use separate bulb spheres (RedMat/GreenMat/YellowMat);
    # pedestrian signals have no controllable LED currently
    path = f"{LENS_BASE}/{signal_name}/{color_name}Mat/Shader"
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid():
        shader = UsdShade.Shader(prim)
        _shaders[key] = shader
        return shader
    return None


def _get_ped_shader(stage, signal_name, color_name):
    key = ("ped", signal_name, color_name)
    shader = _shaders.get(key)
    if shader is not None:
        return shader
    path = f"{BASE}/{signal_name}/Looks/Ped_{color_name}_Mat/Pedestrian_Traffic_Ligh"
    prim = stage.GetPrimAtPath(path)
    if prim.IsValid():
        shader = UsdShade.Shader(prim)
        _shaders[key] = shader
        return shader
    return None


def _reset_state():
    global _elapsed, _last_state, _last_wall_time
    _elapsed = 0.0
    _last_state = None
    _last_wall_time = None


def _on_timeline_event(event):
    import omni.timeline
    if event.type == int(omni.timeline.TimelineEventType.STOP):
        _reset_state()


def setup(db):
    global _shaders, _timeline_sub
    _reset_state()
    _shaders = {}
    timeline = omni.timeline.get_timeline_interface()
    _timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(_on_timeline_event)


def compute(db):
    global _elapsed, _last_state, _last_wall_time

    now = omni.timeline.get_timeline_interface().get_current_time()  # sim time, not wall clock -- see note above
    if _last_wall_time is None:
        dt = 0.0
    else:
        dt = now - _last_wall_time
        dt = max(0.0, min(dt, 0.5))  # guard against huge/negative gaps (stall, or a Stop/Play reset) throwing the clock off
    _last_wall_time = now

    _elapsed += dt
    cycle_len = PHASE_DURATION * len(PHASES)
    t = _elapsed % cycle_len
    phase_idx = int(t // PHASE_DURATION)
    t_in_phase = t - phase_idx * PHASE_DURATION
    sub_state = "yellow" if t_in_phase >= GREEN_DURATION else "green"

    stage = omni.usd.get_context().get_stage()
    debug_prim = stage.GetPrimAtPath(BASE)
    if debug_prim.IsValid():
        for attr_name, val in [("debug:elapsed", _elapsed), ("debug:dt", dt), ("debug:wallnow", now)]:
            attr = debug_prim.GetAttribute(attr_name)
            if not attr.IsValid():
                attr = debug_prim.CreateAttribute(attr_name, Sdf.ValueTypeNames.Double)
            attr.Set(val)

    active_set = set(PHASES[phase_idx])
    active_vehicles = {n for n in active_set if n.startswith("Vehicle")}
    active_peds = {n for n in active_set if n.startswith("Pedestrian")}

    # exposed for other independent ScriptNodes (e.g. vehicle_traffic_controller.py) to
    # gate on -- written every tick (not just on state change) so a freshly-attached
    # reader never has to wait for the next phase transition to see current state
    if debug_prim.IsValid():
        for attr_name, val in [
            ("debug:active_vehicles", ",".join(sorted(active_vehicles))),
            ("debug:sub_state", sub_state),
        ]:
            attr = debug_prim.GetAttribute(attr_name)
            if not attr.IsValid():
                attr = debug_prim.CreateAttribute(attr_name, Sdf.ValueTypeNames.String)
            attr.Set(val)

    state = (phase_idx, sub_state)
    if state == _last_state:
        return True
    _last_state = state

    for name in ALL_SIGNALS:
        if name.startswith("Pedestrian"):
            is_active = name in active_peds
            red_shader = _get_ped_shader(stage, name, "Red")
            green_shader = _get_ped_shader(stage, name, "Green")
            if red_shader is not None:
                red_shader.GetInput("emissive_intensity").Set(PED_EMISSIVE_OFF if is_active else PED_RED_EMISSIVE_ON)
                red_shader.GetInput("diffuse_color_constant").Set(PED_DIFFUSE_OFF if is_active else PED_RED_DIFFUSE_ON)
            if green_shader is not None:
                green_shader.GetInput("emissive_intensity").Set(PED_GREEN_EMISSIVE_ON if is_active else PED_EMISSIVE_OFF)
                green_shader.GetInput("diffuse_color_constant").Set(PED_GREEN_DIFFUSE_ON if is_active else PED_DIFFUSE_OFF)
            continue

        is_green = name in active_vehicles and sub_state == "green"
        is_yellow = name in active_vehicles and sub_state == "yellow"
        is_red = not (is_green or is_yellow)

        red_shader = _get_shader(stage, name, "Red")
        green_shader = _get_shader(stage, name, "Green")
        yellow_shader = _get_shader(stage, name, "Yellow")
        if red_shader is not None:
            red_shader.GetInput("emissiveColor").Set(RED_EMISSIVE_ON if is_red else RED_EMISSIVE_OFF)
            red_shader.GetInput("diffuseColor").Set(RED_DIFFUSE_ON if is_red else RED_DIFFUSE_OFF)
        if green_shader is not None:
            green_shader.GetInput("emissiveColor").Set(GREEN_EMISSIVE_ON if is_green else GREEN_EMISSIVE_OFF)
            green_shader.GetInput("diffuseColor").Set(GREEN_DIFFUSE_ON if is_green else GREEN_DIFFUSE_OFF)
        if yellow_shader is not None:
            yellow_shader.GetInput("emissiveColor").Set(YELLOW_EMISSIVE_ON if is_yellow else YELLOW_EMISSIVE_OFF)
            yellow_shader.GetInput("diffuseColor").Set(YELLOW_DIFFUSE_ON if is_yellow else YELLOW_DIFFUSE_OFF)

    print(f"[phase8_traffic_light_phases] phase {phase_idx + 1}/4 [{sub_state}] -> vehicles: {sorted(active_vehicles)}")
    return True
