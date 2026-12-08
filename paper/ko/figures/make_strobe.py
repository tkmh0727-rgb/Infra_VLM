"""Stroboscopic composites from recorded infra-camera videos (runs/2026-11-16-v4samples/*/infra_camera.mp4, 640x360, ~0.17 s sim per frame).
For each cell: background = per-pixel median over a frame window (moving vehicle/robot vanish), then the moving regions of selected frames
(frame-difference masks) are pasted back with increasing opacity, oldest first. Output: <out_dir>/<cell>.png + <cell>.json (frame times).
    python3 make_strobe.py <samples_root> <out_dir>
"""
import json, os, sys
import cv2
import numpy as np

ROOT, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
ONSET = json.load(open(f"{ROOT}/compare/green_onset.json"))
DT = 0.173   # sim seconds per infra frame (trial sim span / frame count, GG1 M5 rep1)

# cell -> (trial dir, frame offsets relative to green onset); None offsets = single frame
CELLS = {
    "T1": ("T_timing/TT1_ample_M5_rep1", [8]), "T2": ("T_timing/TT2_margin_M5_rep1", [8]), "T3": ("T_timing/TT3_short_M5_rep1", [8]), "T4": ("T_timing/TT4_flash_M5_rep1", [8]),
    "T5": ("T_timing/TT5_vehicle_then_short_M5_rep1", [-30, -5, 20, 45, 70]),
    "G1": ("G_conflict/GG1_conflict_M5_rep1", [-16, -8, 0, 6, 12]),
    "G2": ("G_conflict/GG2_slow_proceed_M5_rep1", [-16, -6, 4, 14, 24]),
    "G3": ("G_conflict/GG3_comply_stop_M5_rep2", [-16, -6, 4, 30, 50]),
    "G4": ("G_conflict/GG4_straight_M5_rep1", [-16, -8, 0, 8, 16, 30]),
    "G5": ("G_conflict/GG5_leaving_M5_rep1", [-20, -10, 0, 8, 30]),
    "L1": ("L_late/LL1_late_conflict_M5_rep8", [-8, 2, 10, 18, 26]),
    "L2": ("L_late/LL2_fast_conflict_M5_rep1", [-6, 2, 8, 14, 20]),
    "L3": ("L_late/LL3_late_straight_M5_rep1", [-8, 2, 12, 22, 36]),
    "L4": ("L_late/LL4_late_comply_M5_rep1", [-8, 2, 12, 30, 50]),
    "U":  ("U_open/UOD1_closed_works_M5_rep1", [8]),
}

def read_frames(path, idxs):
    cap = cv2.VideoCapture(path); n = int(cap.get(7)); out = {}
    for i in idxs:
        if 0 <= i < n:
            cap.set(1, i); ok, f = cap.read()
            if ok: out[i] = f
    cap.release(); return out, n

def moving_mask(frame, bg, thr=28, min_area=120):
    d = np.abs(frame.astype(np.int16) - bg.astype(np.int16)).max(axis=2).astype(np.uint8)
    m = (d > thr).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    keep = np.zeros_like(m)
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] >= min_area: keep[lab == k] = 1
    keep = cv2.dilate(keep, np.ones((5, 5), np.uint8))
    return cv2.GaussianBlur(keep.astype(np.float32), (7, 7), 0)[..., None]

meta = {}
for cell, (trial, offs) in CELLS.items():
    path = f"{ROOT}/{trial}/infra_camera.mp4"; on = ONSET[trial]["infra"]
    sel = [on + o for o in offs]
    if len(offs) == 1:
        fr, n = read_frames(path, sel); img = fr[sel[0]]
    else:
        win = list(range(max(0, on - 40), min(ONSET[trial]["infra_n"], on + 70), 2))
        fr, n = read_frames(path, sorted(set(win + sel)))
        bg = np.median(np.stack([fr[i] for i in win if i in fr]), axis=0).astype(np.uint8)
        img = bg.astype(np.float32); k = len(sel)
        for j, i in enumerate(sel):
            if i not in fr: continue
            a = 0.45 + 0.55 * j / max(1, k - 1)
            m = moving_mask(fr[i], bg) * a
            img = img * (1 - m) + fr[i].astype(np.float32) * m
        img = img.clip(0, 255).astype(np.uint8)
    cv2.imwrite(f"{OUT}/{cell}.png", img)
    meta[cell] = dict(trial=trial, onset_frame=on, frames=sel, t_rel_s=[round(o * DT, 1) for o in offs])
    print(cell, trial, [round(o * DT, 1) for o in offs])
json.dump(meta, open(f"{OUT}/strobe_meta.json", "w"), indent=1)
