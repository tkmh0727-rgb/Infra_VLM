"""
Motion realism helpers for Phase 8/9 actor controllers: acceleration/
deceleration speed ramping and yaw smoothing.

Pure math only -- no `pxr`/`omni` imports, no USD stage access, no knowledge
of waypoints/signals/gating. `phase8_intersection_logic.py` is the only
caller; it loads this file via the same exec-based source-read technique it
is itself loaded with (never a plain `import motion_profiles`), because plain
`import` is unreliable in this environment once a module has already been
imported once in the session (confirmed stale-bytecode-caching bug, see
project memory / PHASE_PROGRESS.md).

None of the functions here touch gating, state machines, or waypoint
selection -- they only decide how smoothly an already-permitted motion
happens (current speed given a target speed, current heading given a target
heading).
"""

import math


def ramp_speed(current_speed, target_speed, accel, decel, dt):
    """Move `current_speed` toward `target_speed`, limited by `accel` (m/s^2)
    when speeding up or `decel` (m/s^2) when slowing down, over `dt` seconds.
    Never overshoots `target_speed`."""
    if dt <= 0.0:
        return current_speed
    if target_speed > current_speed:
        return min(target_speed, current_speed + accel * dt)
    return max(target_speed, current_speed - decel * dt)


def braking_speed_limit(distance_remaining, decel):
    """Fastest speed from which a `decel` (m/s^2) stop still finishes exactly
    at `distance_remaining` (m): sqrt(2 * decel * distance)."""
    if distance_remaining <= 0.0 or decel <= 0.0:
        return 0.0
    return math.sqrt(2.0 * decel * distance_remaining)


def target_speed_for_approach(distance_remaining, max_speed, decel, must_stop):
    """Desired speed for the current segment: `max_speed`, capped by the
    braking-distance limit when `must_stop` is True (final arrival, or a
    vehicle approaching a red stop line)."""
    if not must_stop:
        return max_speed
    return min(max_speed, braking_speed_limit(distance_remaining, decel))


def smooth_yaw_deg(current_yaw, target_yaw, max_turn_rate_deg_per_s, dt):
    """Rotate `current_yaw` toward `target_yaw` (degrees) by at most
    `max_turn_rate_deg_per_s * dt`, turning the short way around the circle.
    Returns `target_yaw` unchanged if there is no prior heading yet."""
    if target_yaw is None:
        return current_yaw
    if current_yaw is None or dt <= 0.0:
        return target_yaw
    diff = (target_yaw - current_yaw + 180.0) % 360.0 - 180.0
    max_step = max_turn_rate_deg_per_s * dt
    if diff > max_step:
        diff = max_step
    elif diff < -max_step:
        diff = -max_step
    return current_yaw + diff


def vertical_bob_offset(distance_traveled, amplitude, wavelength):
    """Optional additive z-offset for a walking bob effect. Returns 0.0
    whenever `amplitude` or `wavelength` is <= 0 -- callers keep this
    disabled by default by passing amplitude=0.0."""
    if amplitude <= 0.0 or wavelength <= 0.0:
        return 0.0
    return amplitude * abs(math.sin(2.0 * math.pi * distance_traveled / wavelength))
