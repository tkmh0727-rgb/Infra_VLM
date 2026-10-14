import math


def direction_to_quat(position, target):
    """Return a Gf.Quatd that points a USD camera toward target."""
    from pxr import Gf

    px, py, pz = position
    tx, ty, tz = target
    direction = Gf.Vec3d(tx - px, ty - py, tz - pz).GetNormalized()

    # USD cameras look along local -Z with local +Y as up.
    forward = Gf.Vec3d(0.0, 0.0, -1.0)
    axis = Gf.Cross(forward, direction)
    dot = max(-1.0, min(1.0, Gf.Dot(forward, direction)))

    if axis.GetLength() < 1e-6:
        if dot > 0.0:
            return Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0))
        return Gf.Quatf(0.0, Gf.Vec3f(0.0, 1.0, 0.0))

    axis = axis.GetNormalized()
    angle = math.acos(dot)
    vec = axis * math.sin(angle / 2.0)
    return Gf.Quatf(math.cos(angle / 2.0), Gf.Vec3f(vec[0], vec[1], vec[2]))


def yaw_to_quat(yaw_rad):
    from pxr import Gf

    return Gf.Quatf(math.cos(yaw_rad / 2.0), Gf.Vec3f(0.0, 0.0, math.sin(yaw_rad / 2.0)))
