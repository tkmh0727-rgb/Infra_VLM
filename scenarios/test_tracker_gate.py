#!/usr/bin/env python3
"""infra_perception.Tracker 연관 문턱 점검 (ROS 없이). 2026-11-29 v6.
  1. v4/v5 동작(v_max 0): 6 m/s 차량, 검출 주기 0.5/0.6 s -> 이동 3.0/3.6 m > gate 2.5 m -> 트랙 미확정 (상충 보고 불가 재현)
  2. v6(v_max 16.7): 같은 조건에서 2번째 검출에 확정, 이후 속도 예측으로 gate 2.5 m 안에서 계속 연관, 속도 추정 ≈ 6 m/s
  3. 3.9 m/s 차량 주기 1.0 s(급등)도 확정. 두 차량(앞뒤 8 m)도 서로 바뀌지 않음
    python3 scenarios/test_tracker_gate.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2_ws", "scripts"))
import infra_perception as ip  # noqa: E402


def run(v_max, speed, period, n=6, x0=-25.0):
    tr = ip.Tracker(v_max_mps=v_max)
    confirmed = []
    for k in range(n):
        t, x = 100.0 + k * period, x0 + speed * k * period
        confirmed.append(tr.update(t, [("vehicle", x, 3.8, 0.4)]))
    return tr, confirmed


# 1. 예전 동작: 미확정
for period in (0.5, 0.6):
    tr, conf = run(0.0, 6.0, period)
    assert all(c == [] for c in conf), (period, conf)
    assert all(t["hits"] == 1 for t in tr.tracks), "연관이 안 돼 트랙마다 검출 1회여야 함 (max_age 1 s 안의 것만 남음)"
# 2. v6: 2번째 검출에 확정, 속도 ≈ 6
for period in (0.5, 0.6, 0.7):
    tr, conf = run(16.7, 6.0, period)
    assert conf[0] == [] and len(conf[1]) == 1 and all(len(c) == 1 for c in conf[1:]), (period, [len(c) for c in conf])
    ids = {c[0]["id"] for c in conf[1:]}
    assert len(ids) == 1, f"트랙이 바뀜 {ids}"
    assert abs(conf[-1][0]["vx"] - 6.0) < 0.05, conf[-1][0]["vx"]
# 3. 3.9 m/s, 주기 1.0 s (max_age 1.0 s 경계): 확정
tr, conf = run(16.7, 3.9, 1.0)
assert len(conf[1]) == 1 and all(len(c) == 1 for c in conf[1:]), [len(c) for c in conf]
# 두 차량(8 m 간격, 같은 속도): 서로 바뀌지 않음
tr = ip.Tracker(v_max_mps=16.7)
for k in range(5):
    t = 100.0 + k * 0.6
    out = tr.update(t, [("vehicle", -25.0 + 6.0 * k * 0.6, 3.8, 0.4), ("vehicle", -33.0 + 6.0 * k * 0.6, 3.8, 0.4)])
    if k >= 1:
        assert len(out) == 2 and all(abs(o["vx"] - 6.0) < 0.05 for o in out), out
        xs = sorted((o["id"], o["x"]) for o in out)
        assert xs[0][1] > xs[1][1], xs   # vehicle1(앞) > vehicle2(뒤) 유지
# gate 계산
tr = ip.Tracker(v_max_mps=16.7)
assert abs(tr.gate_for({"hits": 1}, 0.6) - (2.5 + 16.7 * 0.6)) < 1e-9 and tr.gate_for({"hits": 2}, 0.6) == 2.5
print("ALL_TRACKER_TESTS_PASSED")
