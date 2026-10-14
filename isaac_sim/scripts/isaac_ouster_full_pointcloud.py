"""
Custom Ouster scan-data sender for FAST-LIO motion de-skewing.

Background: Isaac Sim's built-in isaacsim.ros2.bridge.ROS2RtxLidarHelper only
ever publishes x,y,z (no per-point timestamp), so FAST-LIO cannot correct for
sensor motion during a scan. The real robot's hardware provides a genuine
per-point timestamp, which is why the real robot tracks far more accurately
than this simulation did.

This node reads the RTX Lidar's native per-point data (position + timestamp +
intensity) via the IsaacCreateRTXLidarScanBuffer replicator annotator -- which
IS available even though the standard ROS2 writer discards it.

Isaac Sim's embedded Python is 3.11, but the system's ROS2 Humble rclpy C
extension is compiled for Python 3.10 (import fails: no module named
'rclpy._rclpy_pybind11'), so this process cannot publish to ROS2 directly.
Instead it sends each scan as a UDP datagram to a companion process
(scratchpad/ouster_full_bridge.py, run under /usr/bin/python3 where rclpy
works) which does the actual PointCloud2 publish.
"""

import socket
import struct

import numpy as np
import omni.graph.core as og
import omni.replicator.core as rep

UDP_HOST = "127.0.0.1"
UDP_PORT = 8712
SENSOR_PRIM_PATH = "/World/Delivery_Robot/base_footprint/ouster_mount/ouster_frame/Ouster_OS1/sensor"
SIM_TIME_ATTR = "/World/Delivery_Robot/Graphs/OusterIMU/isaac_read_simulation_time.outputs:simulationTime"

_state = {
    "sock": None,
    "annotator": None,
    "render_product": None,
    "logged_timestamp_sample": False,
}


def _ensure_socket():
    if _state["sock"] is not None:
        return
    _state["sock"] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def _ensure_annotator():
    if _state["annotator"] is not None:
        return
    rp = rep.create.render_product(
        SENSOR_PRIM_PATH, [1, 1], name="OusterFullScanRP",
        render_vars=["GenericModelOutput", "RtxSensorMetadata"],
    )
    ann = rep.AnnotatorRegistry.get_annotator("IsaacCreateRTXLidarScanBuffer")
    ann.attach([rp.path])
    _state["render_product"] = rp
    _state["annotator"] = ann


def setup(db):
    pass


DEBUG_FILE = "/tmp/claude-1000/-home-tupa-infra-vlm-isaacsim/c597c3a5-4fe0-4173-a6f4-e134b8cdac30/scratchpad/ouster_scriptnode_debug.txt"
_tick_count = [0]


def _debug_write(msg):
    _tick_count[0] += 1
    try:
        with open(DEBUG_FILE, "a") as f:
            f.write(f"tick={_tick_count[0]} {msg}\n")
    except Exception:
        pass


def compute(db):
    try:
        _ensure_socket()
        _ensure_annotator()
    except Exception as e:
        _debug_write(f"setup EXCEPTION: {e}")
        return True

    data = _state["annotator"].get_data()
    if data is None or "data" not in data:
        if _tick_count[0] % 60 == 0:
            _debug_write(f"data is None or missing 'data' key: {list(data.keys()) if data else None}")
        _tick_count[0] += 1
        return True
    xyz = data["data"]
    n = xyz.shape[0] if xyz is not None else 0
    if n == 0:
        if _tick_count[0] % 60 == 0:
            _debug_write("n == 0 (empty scan buffer)")
        _tick_count[0] += 1
        return True
    timestamp = data.get("timestamp")
    intensity = data.get("intensity")

    ts_len = None if timestamp is None else len(timestamp)
    azimuth = data.get("azimuth")
    beamid = data.get("beamId")
    idx = data.get("index")
    az_info = "None" if azimuth is None else f"len={len(azimuth)} sample={np.asarray(azimuth[:5]).tolist()}"
    beam_info = "None" if beamid is None else f"len={len(beamid)} sample={np.asarray(beamid[:5]).tolist()}"
    idx_info = "None" if idx is None else f"len={len(idx)} sample={np.asarray(idx[:5]).tolist()}"
    _debug_write(f"n={n} timestamp_len={ts_len} azimuth=({az_info}) beamId=({beam_info}) index=({idx_info})")

    if timestamp is not None and len(timestamp) == n:
        t = np.asarray(timestamp, dtype=np.float64)
        t_rel_sec = t - t.min()
    else:
        t_rel_sec = np.zeros(n, dtype=np.float64)

    if intensity is not None and len(intensity) == n:
        intensity_f32 = np.asarray(intensity, dtype=np.float32)
    else:
        intensity_f32 = np.zeros(n, dtype=np.float32)

    sim_time = og.Controller.get(og.Controller.attribute(SIM_TIME_ATTR))

    # Packet layout: sim_time(f64) + n(u32) + n*(x,y,z,intensity: f32, t_rel_sec: f64)
    header = struct.pack("<dI", float(sim_time), n)
    body = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                               ("intensity", "<f4"), ("t_rel_sec", "<f8")])
    body["x"] = xyz[:, 0].astype(np.float32)
    body["y"] = xyz[:, 1].astype(np.float32)
    body["z"] = xyz[:, 2].astype(np.float32)
    body["intensity"] = intensity_f32
    body["t_rel_sec"] = t_rel_sec
    packet = header + body.tobytes()

    try:
        _state["sock"].sendto(packet, (UDP_HOST, UDP_PORT))
    except OSError as e:
        print(f"[isaac_ouster_full_pointcloud] UDP send failed: {e}", flush=True)

    return True
