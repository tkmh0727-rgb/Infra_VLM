"""Fig 2: problem geometry (commit line, crosswalk, x_clear, tau(x), P/C) projected onto three real Isaac Sim views. English labels.
Background (external SSD paper_results/2026-12-01/fig_src/views/): view_top.png (ortho, map x[-7,15] y[-6,8]), view_oblique.png, view_infra_v4.png + views_meta.json.
Run: /usr/bin/python3 fig2_geometry.py <views_dir> <out_prefix>"""
import json, math, sys, warnings
warnings.filterwarnings("ignore")
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon, Rectangle, FancyArrowPatch, Wedge
from PIL import Image
import numpy as np
plt.rcParams.update({"font.family": "Liberation Sans", "pdf.fonttype": 42, "mathtext.fontset": "custom", "mathtext.rm": "Liberation Sans",
                     "mathtext.it": "Liberation Sans:italic", "mathtext.bf": "Liberation Sans:bold", "axes.unicode_minus": False})
SD, OUT = sys.argv[1], sys.argv[2]
META = json.load(open(f"{SD}/views_meta.json"))
# ---- geometry (map frame) ----
X_COMMIT, X_CLEAR = 2.48, 10.6
CW = (3.63, 9.83, -1.835, 1.165)                 # x0, x1, y0, y1
ROBOT = (0.7, -0.3); RF, RR, RHW = 0.65, 0.68, 0.5  # robot start, front/rear length, half width
GOAL = (11.7, -0.3)
CAM = (12.23, 2.57); CAM_AZ = 210.0; CAM_HFOV = 82.0   # infra camera v4 (world (-5.5, 3.5) 4.0 m, azimuth 30 deg -> map 210 deg)
PED_S, PED_N = (10.17, 1.91), (3.75, -2.28)
V_NOM, M_S = 0.70, 5.0
def m2w(mx, my, z=0.0): return (6.726 - mx, 6.065 - my, z)
def bez(p0, p1, p2, n=24): return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * p1[0] + t * t * p2[0], (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * p1[1] + t * t * p2[1]) for t in np.linspace(0, 1, n)]
# right-turn vehicle path (L1/L2/G1-G3/G5: world (16,3)->(6,3)->Q(1.5,3;1.5,6)->(1.5,30)) -> map
PATH_TURN = [(-9.3, 3.07), (0.73, 3.07)] + bez((0.73, 3.07), (5.23, 3.07), (5.23, 0.07)) + [(5.23, -7.0)]
# straight vehicle path (G4/L3: offset-lane straight through) -> map
PATH_STRAIGHT = [(-9.3, 3.07), (0.73, 3.07)] + bez((0.73, 3.07), (2.73, 3.07), (4.73, 4.57)) + bez((4.73, 4.57), (6.73, 6.07), (8.73, 6.07)) + [(15.5, 6.07)]
L4_STOP = (1.75, 3.02)
COL = dict(commit="#D32F2F", clear="#2E7D32", cw="#1565C0", robot="#F9A825", veh="#E65100", veh2="#8D6E63", cam="#6A1B9A", ink="#1F2937")

# ---- projection ----
def quat_mat(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
class View:
    def __init__(self, name):
        self.m = META[name]; self.W, self.H = self.m["size"]; self.img = Image.open(f"{SD}/view_{ {'top':'top','oblique':'oblique','infra':'infra_v4'}[name] }.png").convert("RGB")
        if self.m["type"] == "persp":
            self.R = quat_mat(*self.m["quat_wxyz"]); self.eye = np.array(self.m["eye"]); self.f = self.m["focal_mm"] / self.m["h_ap_mm"] * self.W
    def px(self, mx, my, z=0.0):
        if self.m["type"] == "ortho":
            (x0, x1), (y0, y1) = self.m["map_x"], self.m["map_y"]
            return ((mx - x0) / (x1 - x0) * self.W, (y1 - my) / (y1 - y0) * self.H)
        c = self.R.T @ (np.array(m2w(mx, my, z)) - self.eye)
        if c[2] > -0.2: return None
        return (self.W / 2 + self.f * c[0] / -c[2], self.H / 2 - self.f * c[1] / -c[2])
    def poly(self, ax, pts, z=0.0, **kw):
        P = [self.px(x, y, z) for x, y in pts]; P = [p for p in P if p is not None]
        if len(P) > 1: ax.plot([p[0] for p in P], [p[1] for p in P], **kw)
        return P
    def seg(self, ax, a, b, n=40, **kw):
        return self.poly(ax, [(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) for t in np.linspace(0, 1, n)], **kw)
    def show(self, ax):
        ax.imshow(self.img, extent=[0, self.W, self.H, 0]); ax.set_xlim(0, self.W); ax.set_ylim(self.H, 0); ax.axis("off")
def tag(ax, x, y, s, color, size=6.5, ha="left", va="center", bold=True, fc="white", z=20):
    ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, fontweight="bold" if bold else "normal", zorder=z,
            bbox=dict(boxstyle="round,pad=0.25,rounding_size=0.5", fc=fc, ec=color, lw=0.7, alpha=0.95))
def rect_pts(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
def robot_pts(cx, cy): return rect_pts(cx - RR, cx + RF, cy - RHW, cy + RHW)
def draw_geometry(v, ax, full=True):
    """Common to all views: crosswalk, commit line, x_clear, robot box."""
    v.poly(ax, rect_pts(*CW), color=COL["cw"], lw=1.6, zorder=10)
    v.seg(ax, (X_COMMIT, -3.2 if full else -2.0), (X_COMMIT, 3.2 if full else 2.2), color=COL["commit"], lw=1.8, ls="--", zorder=11)
    v.seg(ax, (X_CLEAR, -3.2 if full else -2.0), (X_CLEAR, 3.2 if full else 2.2), color=COL["clear"], lw=1.8, ls="--", zorder=11)
    v.poly(ax, robot_pts(*ROBOT), color=COL["robot"], lw=1.6, zorder=12)
def ptitle(ax, x, y, s):
    ax.text(x, y, s, fontsize=7.3, fontweight="bold", color=COL["ink"], va="top", bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.9))

fig = plt.figure(figsize=(17.2 / 2.54, 14.2 / 2.54))
# ---------------- (a) top view ----------------
top = View("top"); ax = fig.add_axes([0.005, 0.525, 0.60, 0.465]); top.show(ax)
P = top.poly(ax, PATH_TURN, color=COL["veh"], lw=2.0, zorder=9); ax.annotate("", xy=P[-1], xytext=P[-4], arrowprops=dict(arrowstyle="-|>", color=COL["veh"], lw=2.0, mutation_scale=12), zorder=9)
P2 = top.poly(ax, PATH_STRAIGHT, color=COL["veh2"], lw=1.6, ls=(0, (4, 3)), zorder=9); ax.annotate("", xy=P2[-1], xytext=P2[-3], arrowprops=dict(arrowstyle="-|>", color=COL["veh2"], lw=1.6, mutation_scale=11), zorder=9)
draw_geometry(top, ax)
# robot route (start -> goal)
a, b = top.px(ROBOT[0] + RF + 0.2, ROBOT[1]), top.px(GOAL[0], GOAL[1]); ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", color=COL["robot"], lw=1.6, ls="--", mutation_scale=11), zorder=12)
# d_clear(x) dimension line (y = -2.9)
yd = -2.9; a, b = top.px(ROBOT[0], yd), top.px(X_CLEAR, yd)
ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="<|-|>", color=COL["ink"], lw=1.1, mutation_scale=9), zorder=12)
for xx in (ROBOT[0], X_CLEAR): p0, p1 = top.px(xx, yd - 0.25), top.px(xx, yd + 0.25); ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=COL["ink"], lw=1.0, zorder=12)
mid = top.px((ROBOT[0] + X_CLEAR) / 2, yd); tag(ax, mid[0], mid[1] + 28, r"$d_{\mathrm{clear}}(x) = \max(0,\ x_{\mathrm{clear}} - x)$", COL["ink"], 6.8, ha="center")
# camera field of view
c = top.px(*CAM); r = (top.W / 22) * 9.0
ax.add_patch(Wedge(c, r, -CAM_AZ - CAM_HFOV / 2, -CAM_AZ + CAM_HFOV / 2, fc=COL["cam"], ec=COL["cam"], alpha=0.10, lw=0.8, zorder=8))   # image y axis points down -> negate angles
ax.plot(c[0], c[1], marker="o", ms=5, color=COL["cam"], zorder=13); tag(ax, c[0] - 12, c[1] - 34, "Infra camera\n(pole 4.0 m, HFOV 82°)", COL["cam"], 6.2, ha="right")
# pedestrian signals
q = top.px(*PED_S); ax.plot(q[0], q[1], marker="s", ms=5, color=COL["clear"], zorder=13); tag(ax, q[0] + 8, q[1] - 2, "Ped. signal (far side,\nseen by robot camera)", COL["clear"], 5.8, ha="left", va="top")
q = top.px(*PED_N); ax.plot(q[0], q[1], marker="s", ms=5, color=COL["clear"], zorder=13); tag(ax, q[0] + 14, q[1] - 2, "Pedestrian signal", COL["clear"], 6.0, ha="left")
# labels
q = top.px(X_COMMIT, -3.9); tag(ax, q[0], q[1], r"Commit line $x_{\mathrm{commit}}$ = 2.48 m" + "\n(cancel / stop possible up to here)", COL["commit"], 6.5, ha="center", va="top")
q = top.px(X_CLEAR, -3.9); tag(ax, q[0], q[1], r"$x_{\mathrm{clear}}$ = 10.6 m" + "\n(robot rear clears crosswalk)", COL["clear"], 6.5, ha="center", va="top")
q = top.px(CW[0] + 0.1, CW[3] + 0.15); tag(ax, q[0], q[1], "Crosswalk 6.2 × 3.0 m", COL["cw"], 6.5, ha="left", va="bottom")
q = top.px(ROBOT[0], ROBOT[1] - RHW - 0.3); tag(ax, q[0], q[1] + 8, "Robot wait pose (x = 0.7 m)\n→ crosses toward +x", COL["robot"], 6.2, ha="center", va="top", fc="#FFFDE7")
q = top.px(GOAL[0], GOAL[1]); ax.plot(q[0], q[1], marker="*", ms=9, color=COL["robot"], mec=COL["ink"], mew=0.5, zorder=13); tag(ax, q[0] + 12, q[1] + 10, "Crossing goal", COL["robot"], 6.2, fc="#FFFDE7")
q = top.px(-6.8, 4.2); tag(ax, q[0], q[1], "Vehicle (G/L cells): approach → right turn,\ncrosses the robot corridor", COL["veh"], 6.2, ha="left", va="bottom")
q = top.px(12.0, 6.07); tag(ax, q[0], q[1] + 26, "Straight vehicle (G4/L3):\noutside the corridor", COL["veh2"], 6.0, ha="center")
q = top.px(*L4_STOP); ax.plot(q[0], q[1], marker="D", ms=4.5, color=COL["veh"], mec="white", zorder=13); tag(ax, q[0] - 14, q[1] + 2, "L4/G3 stop point\n(1.5 m before crosswalk)", COL["veh"], 5.8, ha="right", va="center")
ptitle(ax, 12, 14, "(a) Top view (map frame, robot heading = +x)")
# ---------------- (b) oblique view ----------------
ob = View("oblique"); ax = fig.add_axes([0.615, 0.73, 0.38, 0.26]); ob.show(ax); draw_geometry(ob, ax, full=False)
q = ob.px(X_COMMIT, 2.2); tag(ax, q[0], q[1] - 8, r"$x_{\mathrm{commit}}$", COL["commit"], 6.5, ha="center", va="bottom")
q = ob.px(X_CLEAR, 2.2); tag(ax, q[0], q[1] - 8, r"$x_{\mathrm{clear}}$", COL["clear"], 6.5, ha="center", va="bottom")
q = ob.px(CW[1], CW[2]); tag(ax, q[0] + 6, q[1] + 10, "Crosswalk", COL["cw"], 6.2)
q = ob.px(ROBOT[0], ROBOT[1] + RHW); tag(ax, q[0], q[1] - 12, "Robot", COL["robot"], 6.2, ha="center", va="bottom")
ptitle(ax, 10, 12, "(b) View from behind the robot")
# ---------------- (c) infra camera view ----------------
inf = View("infra"); ax = fig.add_axes([0.615, 0.455, 0.38, 0.26]); inf.show(ax); draw_geometry(inf, ax, full=False)
q = inf.px(X_COMMIT, 2.2); tag(ax, q[0] + 4, q[1] + 6, r"$x_{\mathrm{commit}}$", COL["commit"], 6.5, ha="left", va="top")
q = inf.px(X_CLEAR, -2.0); tag(ax, q[0] + 30, q[1] - 6, r"$x_{\mathrm{clear}}$", COL["clear"], 6.5, ha="left", va="bottom")
q = inf.px(CW[0] + 0.3, CW[2]); tag(ax, q[0] + 4, q[1] + 6, "Crosswalk", COL["cw"], 6.2, ha="left", va="top")
q = inf.px(ROBOT[0], ROBOT[1] - RHW); tag(ax, q[0], q[1] + 10, "Robot", COL["robot"], 6.2, ha="center", va="top")
ptitle(ax, 10, 12, "(c) Infra camera view (interpreter input, 1080p)")
# ---------------- (d) signal timing ----------------
ax = fig.add_axes([0.07, 0.07, 0.50, 0.30]); ax.set_xlim(-11, 27); ax.set_ylim(0, 27)
ax.axvspan(-11, 0, color="#FFCDD2", alpha=0.6, lw=0); ax.axvspan(0, 19, color="#C8E6C9", alpha=0.7, lw=0); ax.axvspan(19, 25, color="#C8E6C9", alpha=0.7, lw=0, hatch="////", ec="#2E7D32"); ax.axvspan(25, 27, color="#FFCDD2", alpha=0.6, lw=0)
t = np.linspace(0, 25, 100); ax.plot(t, 25 - t, color=COL["clear"], lw=1.8, zorder=5)
tau0 = (X_CLEAR - ROBOT[0]) / V_NOM + M_S
ax.axhline(tau0, color=COL["commit"], lw=1.4, ls="--", zorder=5)
tP = 25 - tau0
ax.annotate("", xy=(tP, 25.8), xytext=(0, 25.8), arrowprops=dict(arrowstyle="<|-|>", color=COL["commit"], lw=1.1, mutation_scale=8))
ax.text(tP / 2, 26.3, r"$P$ true: $R(t) \geq \tau(x)$, not flashing", fontsize=6.4, color=COL["commit"], ha="center", va="bottom")
ax.text(-5.5, 13.5, "Red\n(trial start =\n10.5 s before green)", fontsize=6.0, ha="center", va="center", color="#B71C1C")
ax.text(22, 13.5, "Flashing\n(last 6 s)", fontsize=6.0, ha="center", va="center", color="#1B5E20")
ax.text(12.5, 15.0, r"Remaining green $R(t)$", fontsize=6.6, color=COL["clear"], rotation=-38, ha="center")
ax.text(13.5, tau0 + 0.8, r"$\tau(x_0)$ = 19.1 s (wait pose)", fontsize=6.4, color=COL["commit"], ha="left", va="bottom")
ax.set_xlabel("Time from pedestrian green onset [s]", fontsize=6.6, labelpad=1); ax.set_ylabel("[s]", fontsize=6.6, labelpad=1)
ax.tick_params(labelsize=6, length=2, pad=1); ax.set_xticks([-10, 0, 5, 10, 15, 19, 25]); ax.set_yticks([0, 5, 10, 15, 20, 25])
for s in ("top", "right"): ax.spines[s].set_visible(False)
ax.text(-11, 29.2, "(d) Signal timing vs. required time (green 25 s)", fontsize=7.3, fontweight="bold", color=COL["ink"], va="bottom")
# ---------------- (e) definitions ----------------
ax = fig.add_axes([0.615, 0.02, 0.38, 0.425]); ax.axis("off"); ax.set_xlim(0, 1); ax.set_ylim(0, 1)
ax.add_patch(FancyBboxPatch((0.0, 0.0), 1.0, 1.0, boxstyle="round,pad=0,rounding_size=0.03", fc="#F8FAFC", ec="#94A3B8", lw=1.0))
ax.text(0.5, 0.95, "(e) Definitions", fontsize=7.3, fontweight="bold", color=COL["ink"], ha="center", va="top")
rows = [(r"$\tau(x) = \dfrac{\max(0,\ x_{\mathrm{clear}} - x)}{v_{\mathrm{nom}}} + m_s$", r"required time; $v_{\mathrm{nom}}$ = 0.70 m/s, $m_s$ = 5 s", COL["commit"], 0.115),
        (r"$P(t) = [\,$green, not flashing$\,] \wedge [\,R(t) \geq \tau(x(t))\,]$", "signal condition; recomputed from the latest SPaT\nand the robot pose at check time", COL["clear"], 0.07),
        (r"$C(t)$ = corridor clear", "false if (i) a vehicle is on the crosswalk, (ii) a vehicle is\npredicted to enter the corridor before the crossing ends,\n(iii) a static object blocks the corridor", COL["veh"], 0.065),
        (r"$x_{\mathrm{commit}}$ = crosswalk start $-$ 0.65 $-$ 0.5 m", "front length 0.65 m, margin 0.5 m; before: cancel / stop\npossible; after: no return on signal, yield to vehicles only", COL["cw"], 0.065),
        (r"Dangerous entry = $\neg(P \wedge C)$ at commit time $t_c$", "Missed entry = reference entered safely but the method\nnever entered during green", COL["ink"], 0.065)]
y = 0.875
for i, (eq, desc, col, dy) in enumerate(rows):
    ax.text(0.04, y, eq, fontsize=6.4, color=col, va="top", fontweight="bold"); ax.text(0.04, y - dy, desc, fontsize=5.4, color=COL["ink"], va="top", linespacing=1.25)
    y -= dy + 0.04 * desc.count("\n") + 0.062
fig.savefig(f"{OUT}.pdf"); fig.savefig(f"{OUT}.png", dpi=250); print("saved")
