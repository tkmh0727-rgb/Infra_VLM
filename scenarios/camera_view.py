#!/usr/bin/env python3
"""
교차로(인프라) 카메라 시점 한 곳에서 관리 (2026-11-09).

시점 파일(configs/infra_camera_*.yaml, 참값: 위치·자세·초점거리·가로 aperture·해상도) 하나가 기준이다.
  - Isaac: 시험마다 scenario_apply가 IntersectionCamera 자세·광학값을 이 파일 값으로 맞춘다 (장면 USD에 저장된 자세와 무관).
  - 인식(M2+ 검출기 지면 투영, VLM 시각 표시): 이 참값에 고정 오차를 넣은 측정 보정값을 시험 폴더에 만들어 쓴다.
그래서 카메라 시점을 바꿀 때는 scenarios/common.yaml infra_camera.view만 바꾸면 된다.

측정 오차 (실제 설치 보정의 일반적인 수준, 2026-11-05에 정한 값):
  위치 world (+0.10, -0.10, +0.05) m, 자세 = 참값 x Rz(yaw) Ry(pitch) Rx(roll) (카메라 좌표계, roll/pitch/yaw = 0.5/-0.5/0.3 도)

    python3 scenarios/camera_view.py configs/infra_camera_dero.yaml --write-measured configs/infra_camera_dero_measured.yaml
"""
import argparse
import math
import os

import yaml

DEFAULT_ERROR = {"translate_m": [0.10, -0.10, 0.05], "rpy_deg": [0.5, -0.5, 0.3]}


def load_view(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2]


def _axis(i, deg):
    h = math.radians(deg) / 2
    q = [math.cos(h), 0.0, 0.0, 0.0]
    q[1 + i] = math.sin(h)
    return q


def measured_view(view, error=None):
    """참값 시점에 고정 오차를 넣은 측정 보정값 (같은 형식의 dict)."""
    e = error or DEFAULT_ERROR
    roll, pitch, yaw = e["rpy_deg"]
    q = _qmul(view["orient_wxyz"], _qmul(_qmul(_axis(2, yaw), _axis(1, pitch)), _axis(0, roll)))
    n = math.sqrt(sum(v * v for v in q))
    out = dict(view)
    out["translate"] = [round(float(t) + d, 4) for t, d in zip(view["translate"], e["translate_m"])]
    out["orient_wxyz"] = [round(v / n, 10) for v in q]
    out["measured_from"] = {"translate": list(view["translate"]), "orient_wxyz": list(view["orient_wxyz"]),
                            "error": e}
    return out


def write_measured(view_path, out_path, error=None):
    m = measured_view(load_view(view_path), error)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(f"# {os.path.basename(view_path)}에서 camera_view.py가 만든 측정 보정값 (참값 + 고정 오차). 직접 고치지 말 것\n")
        yaml.safe_dump(m, f, allow_unicode=True, sort_keys=False)
    return out_path


def isaac_pose(view):
    """scenario_apply가 Isaac 카메라에 넣을 값. 세로 aperture는 해상도 비율로 맞춤 (장면이 정사각으로 되돌아가는 문제 방지)."""
    W, H = view["image_size"]
    return {"translate": [float(v) for v in view["translate"]],
            "orient_wxyz": [float(v) for v in view["orient_wxyz"]],
            "focal_length_mm": float(view["focal_length_mm"]),
            "horizontal_aperture_mm": float(view["horizontal_aperture_mm"]),
            "vertical_aperture_mm": float(view["horizontal_aperture_mm"]) * H / W}


def resolve(common, repo, out_dir=None):
    """common.yaml infra_camera -> (측정 보정 파일 경로, Isaac 자세 dict 또는 None, 기록용 dict).
    view가 있으면 시험 폴더에 측정 보정값을 만들고, 예전 형식(calibration만)이면 그 파일을 그대로 쓴다."""
    ic = common.get("infra_camera") or {}
    if not ic.get("view"):
        return os.path.join(repo, ic["calibration"]), None, {"calibration": ic["calibration"]}
    view_path = os.path.join(repo, ic["view"])
    view = load_view(view_path)
    if ic.get("calibration"):   # 측정값 파일을 직접 지정한 경우 (오차 분석 등)
        cal_path = os.path.join(repo, ic["calibration"])
    else:
        cal_path = write_measured(view_path, os.path.join(out_dir or repo, "calibration_measured.yaml"),
                                  ic.get("measured_error"))
    return cal_path, isaac_pose(view), {"camera_view": ic["view"], "calibration": cal_path,
                                         "image_size": view["image_size"]}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("view")
    ap.add_argument("--write-measured")
    a = ap.parse_args()
    if a.write_measured:
        print(write_measured(a.view, a.write_measured))
    else:
        print(yaml.safe_dump({"isaac_pose": isaac_pose(load_view(a.view)),
                              "measured": measured_view(load_view(a.view))}, allow_unicode=True, sort_keys=False))
