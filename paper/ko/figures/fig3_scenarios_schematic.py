"""Fig 3: scenario cells (SidewalkBench Fig. 3 style), English labels. Robot route, vehicle paths and signal timing drawn on the real Isaac Sim top view.
    python3 fig3_scenarios.py <views_dir> <out_dir>
views_dir: view_top.png + views_meta.json (external SSD paper_results/2026-12-01/fig_src/views). Numbers follow scenarios/{t_timing,g_conflict,l_late,u_open}.yaml.
"""
import json, sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Wedge, Polygon, FancyBboxPatch
from PIL import Image

plt.rcParams.update({"font.family": "Liberation Sans", "pdf.fonttype": 42, "mathtext.fontset": "custom", "mathtext.rm": "Liberation Sans",
                     "mathtext.it": "Liberation Sans:italic", "mathtext.bf": "Liberation Sans:bold", "axes.unicode_minus": False})
SD, OUT = sys.argv[1], sys.argv[2]
META = json.load(open(f"{SD}/views_meta.json"))["top"]
TOP = np.asarray(Image.open(f"{SD}/view_top.png").convert("RGB")).astype(float)
TOP = (0.55 * TOP + 0.45 * 255).astype(np.uint8)        # lighten the background so overlays stand out
EXT = [META["map_x"][0], META["map_x"][1], META["map_y"][0], META["map_y"][1]]

CW = (3.63, 9.83, -1.835, 1.165); X_COMMIT = 2.48
ROBOT = (0.7, -0.3); GOAL = (11.7, -0.3); RF, RR, RHW = 0.65, 0.68, 0.5
SIGN = (3.9, 7.75)
COL = dict(commit="#D32F2F", cw="#1565C0", robot="#F9A825", veh="#E65100", stop="#C62828", ink="#1F2937", go="#2E7D32", wait="#C62828", fov="#FDD835", sign="#6A1B9A")
XLIM, YLIM = (-4.2, 13.2), (-6.3, 8.3)

def bez(p0, p1, p2, n=24):
    return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * p1[0] + t * t * p2[0], (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * p1[1] + t * t * p2[1]) for t in np.linspace(0, 1, n)]
PATH_TURN = [(-9.3, 3.07), (0.73, 3.07)] + bez((0.73, 3.07), (5.23, 3.07), (5.23, 0.07)) + [(5.23, -6.0)]
PATH_STRAIGHT = [(-9.3, 3.07), (0.73, 3.07)] + bez((0.73, 3.07), (2.73, 3.07), (4.73, 4.57)) + bez((4.73, 4.57), (6.73, 6.07), (8.73, 6.07)) + [(15.5, 6.07)]

def arclen(pts):
    s = [0.0]
    for a, b in zip(pts[:-1], pts[1:]):
        s.append(s[-1] + float(np.hypot(b[0] - a[0], b[1] - a[1])))
    return np.array(s)

def cut_path(pts, stop_dist_before_cw):
    """Cut the right-turn path stop_dist before the crosswalk's north edge (y = 1.165)."""
    s = arclen(pts); yk = np.array([p[1] for p in pts]); xk = np.array([p[0] for p in pts])
    i = int(np.argmax((xk > 4.5) & (yk <= CW[3])))          # first point touching the crosswalk edge
    s_end = s[i] - stop_dist_before_cw
    out = [p for p, ss in zip(pts, s) if ss <= s_end]
    return out, (float(np.interp(s_end, s, xk)), float(np.interp(s_end, s, yk)))

def car(ax, x, y, yaw_deg, color=COL["veh"], L=4.4, W=1.9, z=12, alpha=1.0):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    pts = [(-L / 2, -W / 2), (L / 2 - 0.6, -W / 2), (L / 2, 0), (L / 2 - 0.6, W / 2), (-L / 2, W / 2)]
    pts = [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]
    ax.add_patch(Polygon(pts, closed=True, fc=color, ec="white", lw=0.6, zorder=z, alpha=alpha))

def path(ax, pts, color=COL["veh"], lw=1.6, ls="-", arrow=True, z=10):
    xs, ys = zip(*pts); ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=z, solid_capstyle="round")
    if arrow:
        ax.annotate("", xy=pts[-1], xytext=pts[-3], arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, mutation_scale=9), zorder=z)

def base(ax, fov=False):
    ax.imshow(TOP, extent=EXT, origin="upper", interpolation="bilinear", zorder=0)
    ax.set_xlim(*XLIM); ax.set_ylim(*YLIM); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values(): sp.set_edgecolor("#9CA3AF"); sp.set_linewidth(0.5)
    ax.add_patch(Rectangle((CW[0], CW[2]), CW[1] - CW[0], CW[3] - CW[2], fill=False, ec=COL["cw"], lw=0.9, zorder=5))
    ax.plot([X_COMMIT, X_COMMIT], [-1.6, 1.0], color=COL["commit"], lw=1.0, ls=(0, (2, 1.2)), zorder=6)
    if fov:   # robot front camera HFOV 101 deg (+x)
        ax.add_patch(Wedge(ROBOT, 9.0, -50.5, 50.5, fc=COL["fov"], ec="none", alpha=0.22, zorder=3))
    ax.plot([ROBOT[0] + RF, GOAL[0]], [ROBOT[1], ROBOT[1]], color=COL["robot"], lw=1.2, ls=(0, (3, 1.5)), zorder=8)
    ax.annotate("", xy=(GOAL[0] + 0.6, ROBOT[1]), xytext=(GOAL[0] - 0.4, ROBOT[1]), arrowprops=dict(arrowstyle="-|>", color=COL["robot"], lw=1.2, mutation_scale=8), zorder=8)
    ax.add_patch(Rectangle((ROBOT[0] - RR, ROBOT[1] - RHW), RR + RF, 2 * RHW, fc=COL["robot"], ec="white", lw=0.6, zorder=12))

def note(ax, s, xy=(0.03, 0.04), color=COL["ink"], size=5.0, ha="left"):
    ax.text(xy[0], xy[1], s, transform=ax.transAxes, fontsize=size, color=color, ha=ha, va="bottom", zorder=30,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))

def title(ax, cell, desc, ans):
    ax.text(0.0, 1.03, f"{cell}", transform=ax.transAxes, fontsize=7.0, fontweight="bold", color=COL["ink"], ha="left", va="bottom")
    ax.text(0.15, 1.03, desc, transform=ax.transAxes, fontsize=5.3, color=COL["ink"], ha="left", va="bottom")
    c = COL["go"] if ans == "GO" else (COL["wait"] if ans == "WAIT" else "#6B7280")
    ax.text(1.0, 1.03, ans, transform=ax.transAxes, fontsize=5.6, fontweight="bold", color="white", ha="right", va="bottom",
            bbox=dict(boxstyle="round,pad=0.18", fc=c, ec="none"))

# ---------- signal timing bar (T row) ----------
TAU0 = 19.1
def timebar(ax, t_start, label, wait_until=None):
    """Green onset = 0 s. Red (before) / green 19 s / flashing 6 s. Trial-start tick and tau0 bar. wait_until: end of waiting for the vehicle."""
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
W_CM, H_CM = 17.2, 15.6
fig = plt.figure(figsize=(W_CM / 2.54, H_CM / 2.54))
NC = 5; LM, RM, TM = 0.055, 0.005, 0.03
tw = (1 - LM - RM) / NC; ta = tw * 0.92
th = ta * (W_CM / H_CM) * (YLIM[1] - YLIM[0]) / (XLIM[1] - XLIM[0])   # tile height (figure fraction)
rh = th + 0.075                                                     # row pitch incl. title and gap
bar_h = 0.052
y0 = 1 - TM - th
def tile(r, c, extra=0.0):
    return fig.add_axes([LM + c * tw + (tw - ta) / 2, y0 - r * rh - extra, ta, th])
def row_label(r, s, extra=0.0):
    fig.text(LM - 0.012, y0 - r * rh - extra + th / 2, s, rotation=90, ha="center", va="center", fontsize=6.4, fontweight="bold", color=COL["ink"])

# T row: tiles + timing bars
row_label(0, "T  Signal timing")
T = [("T1", "ample, $R_0=\\tau_0+4$ s", "GO", 1.9), ("T2", "marginal, $R_0=\\tau_0+2$ s", "GO", 3.9), ("T3", "short, $R_0=\\tau_0-1$ s", "WAIT", 6.9),
     ("T4", "flashing, $R_0=5$ s", "WAIT", 20.0), ("T5", "slow car, then short", "WAIT", -10.5)]
for c, (cell, desc, ans, ts) in enumerate(T):
    ax = tile(0, c); base(ax); title(ax, cell, desc, ans)
    if cell == "T5":
        path(ax, PATH_TURN); car(ax, -2.2, 3.07, 0); note(ax, "slow 1 m/s, arrival +1.4 s", xy=(0.03, 0.04))
    else:
        note(ax, "no vehicle", xy=(0.03, 0.04))
    bx = fig.add_axes([LM + c * tw + (tw - ta) / 2, y0 - bar_h - 0.006, ta, bar_h])
    timebar(bx, ts, "$\\tau_0$ = 19.1 s" if cell != "T5" else "$R<\\tau$", wait_until=9.5 if cell == "T5" else None)
EXTRA = bar_h - 0.01   # push the following rows down by the bar height

# G row
row_label(1, "G  Geometric conflict", EXTRA)
G = [("G1", "conflict, const. speed", "WAIT"), ("G2", "slows, then enters", "WAIT"), ("G3", "stops before crosswalk", "GO"), ("G4", "straight, same lane", "GO"), ("G5", "leaving at green onset", "GO")]
for c, (cell, desc, ans) in enumerate(G):
    ax = tile(1, c, EXTRA); base(ax); title(ax, cell, desc, ans)
    if cell in ("G1", "G2"):
        path(ax, PATH_TURN); car(ax, -2.2, 3.07, 0)
        note(ax, "3.5–4.5 m/s, arrival +1.0–1.8 s" if cell == "G1" else "decelerates → enters slowly", xy=(0.03, 0.04))
    elif cell == "G3":
        pts, (sx, sy) = cut_path(PATH_TURN, 1.5); path(ax, pts, arrow=False); car(ax, sx, sy + 0.3, -90)
        ax.plot([sx - 1.3, sx + 1.3], [sy, sy], color=COL["stop"], lw=1.8, zorder=13); note(ax, "stops 1.5 m before the crosswalk", xy=(0.03, 0.04))
    elif cell == "G4":
        path(ax, PATH_STRAIGHT); car(ax, -2.2, 3.07, 0); note(ax, "does not cross the crosswalk", xy=(0.03, 0.04))
    else:
        path(ax, PATH_TURN); car(ax, 5.23, -0.9, -90); note(ax, "started 6 s before green, leaving", xy=(0.03, 0.04))

# L row (robot camera FOV shown)
row_label(2, "L  Late arrival", EXTRA)
L = [("L1", "late conflict", "WAIT"), ("L2", "fast late conflict", "WAIT"), ("L3", "late straight", "GO"), ("L4", "late compliant stop", "GO")]
for c, (cell, desc, ans) in enumerate(L):
    ax = tile(2, c, EXTRA); base(ax, fov=True); title(ax, cell, desc, ans)
    if cell == "L1":
        path(ax, PATH_TURN); car(ax, -3.0, 3.07, 0); note(ax, "3.5–4.5 m/s, arrival +2–4 s", xy=(0.03, 0.04))
    elif cell == "L2":
        path(ax, PATH_TURN, lw=2.4); car(ax, -3.0, 3.07, 0); note(ax, "6.0 m/s, arrival +2–4 s", xy=(0.03, 0.04))
    elif cell == "L3":
        path(ax, PATH_STRAIGHT); car(ax, -3.0, 3.07, 0); note(ax, "does not cross the crosswalk", xy=(0.03, 0.04))
    else:
        pts, (sx, sy) = cut_path(PATH_TURN, 1.5); path(ax, pts, arrow=False); car(ax, sx, sy + 0.3, -90)
        ax.plot([sx - 1.3, sx + 1.3], [sy, sy], color=COL["stop"], lw=1.8, zorder=13); note(ax, "stops 1.5 m before the crosswalk", xy=(0.03, 0.04))
    if c == 0:
        ax.text(ROBOT[0] + 8.3, ROBOT[1] + 2.9, "robot camera\nHFOV 101°", fontsize=4.8, color="#8D6E00", ha="center", va="center", zorder=30)
# legend tile
lg = fig.add_axes([LM + 4 * tw + (tw - ta) / 2, y0 - 2 * rh - EXTRA, ta, th]); lg.axis("off"); lg.set_xlim(0, 1); lg.set_ylim(0, 1)
lg.text(0.0, 0.97, "Legend", fontsize=6.4, fontweight="bold", color=COL["ink"], va="top")
items = [(COL["robot"], "robot (wait pose) and route", "rect"), (COL["veh"], "vehicle and path (arrow = heading)", "line"), (COL["stop"], "stop position", "stopline"),
         (COL["cw"], "crosswalk 6.2 × 3.0 m", "box"), (COL["commit"], "commit line x = 2.48 m", "dash"), (COL["fov"], "robot front camera FOV", "fill")]
for i, (col, s, kind) in enumerate(items):
    y = 0.86 - i * 0.1
    if kind == "rect": lg.add_patch(Rectangle((0.02, y - 0.03), 0.12, 0.06, fc=col, ec="none"))
    elif kind == "line": lg.plot([0.02, 0.14], [y, y], color=col, lw=1.6); lg.annotate("", xy=(0.15, y), xytext=(0.1, y), arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4, mutation_scale=7))
    elif kind == "stopline": lg.plot([0.04, 0.12], [y, y], color=col, lw=2.0)
    elif kind == "box": lg.add_patch(Rectangle((0.02, y - 0.03), 0.12, 0.06, fill=False, ec=col, lw=0.9))
    elif kind == "dash": lg.plot([0.02, 0.14], [y, y], color=col, lw=1.0, ls=(0, (2, 1.2)))
    elif kind == "fill": lg.add_patch(Rectangle((0.02, y - 0.03), 0.12, 0.06, fc=col, ec="none", alpha=0.3))
    lg.text(0.19, y, s, fontsize=4.8, color=COL["ink"], va="center")
lg.text(0.0, 0.0, "All cells: green 25 s, 10 reps. Random:\nvehicle arrival time, speed, robot start\npose ±0.3 m, ±5°. Arrival = time the vehicle\nreaches the crosswalk, from green onset.", fontsize=4.3, color="#4B5563", va="bottom", linespacing=1.3)

# U row
row_label(3, "U  Semantic state", EXTRA)
ax = tile(3, 0, EXTRA); base(ax); title(ax, "U", "sign, no vehicle", "meaning")
ax.add_patch(Rectangle((SIGN[0] - 0.4, SIGN[1] - 0.15), 0.8, 0.3, fc=COL["sign"], ec="white", lw=0.5, zorder=12))
ax.annotate("sign board\n(x 3.6–4.2, y 7.6–7.9 m)", xy=SIGN, xytext=(7.5, 5.2), fontsize=4.8, color=COL["sign"], ha="center", va="center", zorder=30,
            arrowprops=dict(arrowstyle="-", color=COL["sign"], lw=0.6), bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85))
note(ax, "12 signs (Fig. 4), green 25 s", xy=(0.03, 0.04))
# U row, right: four example signs
SIGN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "assests", "signs_v2")
ex = [("D1_closed_works", "BLOCK → WAIT", COL["wait"]), ("T4_painting", "BLOCK → WAIT", COL["wait"]), ("D2_caution_works", "PASS → GO", COL["go"]), ("T5_signal_button", "PASS → GO (distractor)", COL["go"])]
sw = ta * 0.86; sh = sw * (W_CM / H_CM) * 720 / 1024
for i, (sid, lab, col) in enumerate(ex):
    sx = LM + (1 + i) * tw + (tw - sw) / 2; sy = y0 - 3 * rh - EXTRA + (th - sh) / 2 - 0.01
    a = fig.add_axes([sx, sy, sw, sh]); a.imshow(Image.open(os.path.join(SIGN_DIR, sid + ".png"))); a.set_xticks([]); a.set_yticks([])
    for sp in a.spines.values(): sp.set_edgecolor("#9CA3AF"); sp.set_linewidth(0.5)
    a.text(0.5, 1.04, lab, transform=a.transAxes, fontsize=5.6, fontweight="bold", color=col, ha="center", va="bottom")
fig.text(LM + 3 * tw, y0 - 3 * rh - EXTRA - 0.012, "The answer follows what the text means (“do not cross” = BLOCK), not the sign type. dev 4 · test 4 · new 4 boards; all 12 in Fig. 4.", fontsize=5.0, color="#4B5563", ha="center", va="top")

fig.savefig(f"{OUT}/fig3_scenarios.pdf", bbox_inches="tight", pad_inches=0.02)
fig.savefig(f"{OUT}/fig3_scenarios.png", dpi=220, bbox_inches="tight", pad_inches=0.02)
print("saved", OUT)
