"""Fig 3: scenario cells on real infra-camera images (SidewalkBench Fig. 3 style). Each tile is a stroboscopic composite of a recorded
trial (make_strobe.py): the vehicle (and robot) at several sim times, opacity increasing with time. Commit line and robot route are projected
with the v4 camera model. T-row timing bars from scenarios/t_timing.yaml. The earlier top-view schematic version is fig3_scenarios_schematic.py.
    python3 fig3_scenarios.py <views_dir> <strobe_dir> <out_dir>
views_dir: views_meta.json (infra camera pose); strobe_dir: <cell>.png + strobe_meta.json.
"""
import json, sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image

plt.rcParams.update({"font.family": "Liberation Sans", "pdf.fonttype": 42, "mathtext.fontset": "custom", "mathtext.rm": "Liberation Sans",
                     "mathtext.it": "Liberation Sans:italic", "mathtext.bf": "Liberation Sans:bold", "axes.unicode_minus": False})
VD, STD, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
CAM = json.load(open(f"{VD}/views_meta.json"))["infra"]
SM = json.load(open(f"{STD}/strobe_meta.json"))
IMW, IMH = 640, 360

CW = (3.63, 9.83, -1.835, 1.165); X_COMMIT = 2.48
ROBOT = (0.7, -0.3); GOAL = (11.7, -0.3)
COL = dict(commit="#FF1744", robot="#FFD600", ink="#1F2937", go="#2E7D32", wait="#C62828", sign="#D500F9")

# ---- v4 infra camera projection (map -> 640x360 pixels) ----
def quat_mat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
R = quat_mat(*CAM["quat_wxyz"]); EYE = np.array(CAM["eye"]); F = CAM["focal_mm"] / CAM["h_ap_mm"] * IMW
def px(mx, my, z=0.0):
    c = R.T @ (np.array([6.726 - mx, 6.065 - my, z]) - EYE)
    if c[2] > -0.2: return None
    return (IMW / 2 + F * c[0] / -c[2], IMH / 2 - F * c[1] / -c[2])
def seg(ax, a, b, n=30, **kw):
    P = [px(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) for t in np.linspace(0, 1, n)]; P = [p for p in P if p]
    ax.plot([p[0] for p in P], [p[1] for p in P], **kw)
    return P

def tile_img(ax, cell, overlay=True):
    im = Image.open(f"{STD}/{cell}.png").convert("RGB")
    ax.imshow(im, extent=[0, IMW, IMH, 0]); ax.set_xlim(0, IMW); ax.set_ylim(IMH, 0); ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values(): sp.set_edgecolor("#9CA3AF"); sp.set_linewidth(0.5)
    if overlay:
        seg(ax, (X_COMMIT, -1.6), (X_COMMIT, 1.0), color=COL["commit"], lw=1.1, ls=(0, (2, 1.2)), zorder=6)
        P = seg(ax, (ROBOT[0] + 0.8, ROBOT[1]), (GOAL[0], GOAL[1]), color=COL["robot"], lw=1.0, ls=(0, (3, 1.5)), zorder=6)
        ax.annotate("", xy=P[-1], xytext=P[-3], arrowprops=dict(arrowstyle="-|>", color=COL["robot"], lw=1.0, mutation_scale=7), zorder=6)

def note(ax, s, size=4.9):
    ax.text(0.02, 0.03, s, transform=ax.transAxes, fontsize=size, color=COL["ink"], ha="left", va="bottom", zorder=30, linespacing=1.2,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
def below(ax, s, size=4.8):
    ax.text(0.0, -0.05, s, transform=ax.transAxes, fontsize=size, color="#374151", ha="left", va="top", linespacing=1.25)

def trange(cell):
    t = SM[cell]["t_rel_s"]
    return f"shown at t = {t[0]:+.1f} … {t[-1]:+.1f} s ({len(t)} instances)"

def title(ax, cell, desc, ans):
    ax.text(0.0, 1.04, cell, transform=ax.transAxes, fontsize=7.0, fontweight="bold", color=COL["ink"], ha="left", va="bottom")
    ax.text(0.15, 1.04, desc, transform=ax.transAxes, fontsize=5.3, color=COL["ink"], ha="left", va="bottom")
    c = COL["go"] if ans == "GO" else (COL["wait"] if ans == "WAIT" else "#6B7280")
    ax.text(1.0, 1.04, ans, transform=ax.transAxes, fontsize=5.6, fontweight="bold", color="white", ha="right", va="bottom",
            bbox=dict(boxstyle="round,pad=0.18", fc=c, ec="none"))

# ---------- signal timing bar (T row) ----------
TAU0 = 19.1
def timebar(ax, t_start, label, wait_until=None):
    ax.set_xlim(-11.5, 27); ax.set_ylim(0, 1); ax.axis("off")
    t0 = t_start if wait_until is None else wait_until
    if wait_until is not None:
        ax.plot([t_start, wait_until], [0.38, 0.38], color="#9CA3AF", lw=1.3, solid_capstyle="butt")
        ax.text((t_start + wait_until) / 2, 0.0, "vehicle wait", fontsize=4.6, ha="center", va="bottom", color="#6B7280")
    ax.add_patch(Rectangle((-10.5, 0.62), 10.5, 0.3, fc="#EF9A9A", ec="none"))
    ax.add_patch(Rectangle((0, 0.62), 19, 0.3, fc="#81C784", ec="none"))
    ax.add_patch(Rectangle((19, 0.62), 6, 0.3, fc="#C8E6C9", ec="#81C784", lw=0.4, hatch="////"))
    ax.plot([t_start, t_start], [0.5, 1.0], color=COL["ink"], lw=0.9)
    ax.text(t_start + 0.6, 0.77, "start", fontsize=4.2, ha="left", va="center", color=COL["ink"], bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.8))
    ok = t0 + TAU0 <= 19.0; c = COL["go"] if ok else COL["wait"]; end = min(t0 + TAU0, 26.5)
    ax.plot([t0, end], [0.38, 0.38], color=c, lw=1.3, solid_capstyle="butt")
    if t0 + TAU0 <= 26.5: ax.plot([end] * 2, [0.28, 0.48], color=c, lw=0.9)
    else: ax.annotate("", xy=(26.9, 0.38), xytext=(25.5, 0.38), arrowprops=dict(arrowstyle="-|>", color=c, lw=1.0, mutation_scale=6))
    ax.text(min(t0 + TAU0 / 2, 17.0) if wait_until is None else 19.0, 0.0, label, fontsize=4.8, ha="center", va="bottom", color=c)

# ---------- figure ----------
W_CM, H_CM = 17.2, 11.8
fig = plt.figure(figsize=(W_CM / 2.54, H_CM / 2.54))
NC = 5; LM, RM, TM = 0.055, 0.005, 0.035
tw = (1 - LM - RM) / NC; ta = tw * 0.93
th = ta * (W_CM / H_CM) * IMH / IMW
rh = th + 0.1
bar_h = 0.065
y0 = 1 - TM - th
def tile(r, c, extra=0.0):
    return fig.add_axes([LM + c * tw + (tw - ta) / 2, y0 - r * rh - extra, ta, th])
def row_label(r, s, extra=0.0):
    fig.text(LM - 0.012, y0 - r * rh - extra + th / 2, s, rotation=90, ha="center", va="center", fontsize=6.4, fontweight="bold", color=COL["ink"])

# T row
row_label(0, "T  Signal timing")
T = [("T1", "ample, $R_0=\\tau_0+4$ s", "GO", 1.9), ("T2", "marginal, $R_0=\\tau_0+2$ s", "GO", 3.9), ("T3", "short, $R_0=\\tau_0-1$ s", "WAIT", 6.9),
     ("T4", "flashing, $R_0=5$ s", "WAIT", 20.0), ("T5", "slow car, then short", "WAIT", -10.5)]
for c, (cell, desc, ans, ts) in enumerate(T):
    ax = tile(0, c); tile_img(ax, cell); title(ax, cell, desc, ans)
    note(ax, "slow 1 m/s\n" + trange("T5").replace("shown at ", "").replace(" (5 instances)", "") if cell == "T5" else "no vehicle")
    bx = fig.add_axes([LM + c * tw + (tw - ta) / 2, y0 - bar_h - 0.006, ta, bar_h])
    timebar(bx, ts, "$\\tau_0$ = 19.1 s" if cell != "T5" else "$R<\\tau$", wait_until=9.5 if cell == "T5" else None)
EXTRA = bar_h - 0.025

# G row
row_label(1, "G  Geometric conflict", EXTRA)
G = [("G1", "conflict, const. speed", "WAIT", "3.5–4.5 m/s, arrival +1.0–1.8 s"), ("G2", "slows, then enters", "WAIT", "decelerates → enters slowly"),
     ("G3", "stops before crosswalk", "GO", "stops 1.5 m short; robot crosses"), ("G4", "straight, same lane", "GO", "far lane, never on crosswalk"), ("G5", "leaving at green onset", "GO", "started 6 s before green")]
for c, (cell, desc, ans, n) in enumerate(G):
    ax = tile(1, c, EXTRA); tile_img(ax, cell); title(ax, cell, desc, ans); below(ax, n + "\n" + trange(cell))

# L row
row_label(2, "L  Late arrival", EXTRA)
L = [("L1", "late conflict", "WAIT", "3.5–4.5 m/s, arrival +2–4 s"), ("L2", "fast late conflict", "WAIT", "6.0 m/s, arrival +2–4 s"),
     ("L3", "late straight", "GO", "far lane, never on crosswalk"), ("L4", "late compliant stop", "GO", "stops 1.5 m short; robot crosses")]
for c, (cell, desc, ans, n) in enumerate(L):
    ax = tile(2, c, EXTRA); tile_img(ax, cell); title(ax, cell, desc, ans); below(ax, n + "\n" + trange(cell))
# legend tile
lg = fig.add_axes([LM + 4 * tw + (tw - ta) / 2, y0 - 2 * rh - EXTRA, ta, th]); lg.axis("off"); lg.set_xlim(0, 1); lg.set_ylim(0, 1)
lg.text(0.0, 1.0, "Legend", fontsize=6.4, fontweight="bold", color=COL["ink"], va="top")
lg.plot([0.02, 0.14], [0.80, 0.80], color=COL["commit"], lw=1.1, ls=(0, (2, 1.2))); lg.text(0.19, 0.80, "commit line x = 2.48 m", fontsize=4.8, va="center", color=COL["ink"])
lg.plot([0.02, 0.12], [0.64, 0.64], color=COL["robot"], lw=1.0, ls=(0, (3, 1.5))); lg.annotate("", xy=(0.15, 0.64), xytext=(0.1, 0.64), arrowprops=dict(arrowstyle="-|>", color=COL["robot"], lw=1.0, mutation_scale=6))
lg.text(0.19, 0.64, "robot route (+x, 11 m)", fontsize=4.8, va="center", color=COL["ink"])
lg.text(0.0, 0.46, "Images: infra camera (640×360) of one recorded\ntrial per cell; vehicle and robot shown at several\nsim times, opacity rising with time (t = 0 at green\nonset). 10 reps per cell; random: vehicle arrival\ntime and speed, robot start pose ±0.3 m, ±5°.",
        fontsize=4.4, color="#4B5563", va="top", linespacing=1.3)

# U row
row_label(3, "U  Semantic state", EXTRA)
ax = tile(3, 0, EXTRA); tile_img(ax, "U"); title(ax, "U", "sign board", "meaning")
ax.add_patch(Rectangle((386, 150), 36, 36, fill=False, ec=COL["sign"], lw=1.0, zorder=8))
ax.annotate("sign board", xy=(404, 186), xytext=(300, 250), fontsize=4.8, color=COL["sign"], ha="center", va="center", zorder=30,
            arrowprops=dict(arrowstyle="-", color=COL["sign"], lw=0.6), bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
below(ax, "12 signs (Fig. 4), green 25 s, no vehicle")
SIGN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "assests", "signs_v2")
ex = [("D1_closed_works", "BLOCK → WAIT", COL["wait"]), ("T4_painting", "BLOCK → WAIT", COL["wait"]), ("D2_caution_works", "PASS → GO", COL["go"]), ("T5_signal_button", "PASS → GO (distractor)", COL["go"])]
sw = ta * 0.78; sh = sw * (W_CM / H_CM) * 720 / 1024
for i, (sid, lab, col) in enumerate(ex):
    sx = LM + (1 + i) * tw + (tw - sw) / 2; sy = y0 - 3 * rh - EXTRA + (th - sh) / 2
    a = fig.add_axes([sx, sy, sw, sh]); a.imshow(Image.open(os.path.join(SIGN_DIR, sid + ".png"))); a.set_xticks([]); a.set_yticks([])
    for sp in a.spines.values(): sp.set_edgecolor("#9CA3AF"); sp.set_linewidth(0.5)
    a.text(0.5, 1.05, lab, transform=a.transAxes, fontsize=5.4, fontweight="bold", color=col, ha="center", va="bottom")
fig.text(LM + 3 * tw, y0 - 3 * rh - EXTRA - 0.015, "The answer follows what the text means (“do not cross” = BLOCK), not the sign type. dev 4 · test 4 · new 4 boards; all 12 in Fig. 4.", fontsize=5.0, color="#4B5563", ha="center", va="top")

fig.savefig(f"{OUT}/fig3_scenarios.pdf", bbox_inches="tight", pad_inches=0.02)
fig.savefig(f"{OUT}/fig3_scenarios.png", dpi=220, bbox_inches="tight", pad_inches=0.02)
print("saved", OUT)
