"""Fig.1 system overview (English labels). Run: /usr/bin/python3 fig1_system.py paper/ko/figures/fig1_system  -> .pdf/.png
Photos: infra camera / VLM input = v4 G3 rep1 M3 logs/perception/frames 00008_{0..3}(_raw).jpg (0.5 s apart, vehicle stopped),
        robot camera = results/v5/figures_src/T4_flashing sample frames (green / flashing-off / red)."""
import matplotlib, sys, warnings
warnings.filterwarnings("ignore"); matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from PIL import Image
plt.rcParams.update({"font.family": "Liberation Sans", "pdf.fonttype": 42, "mathtext.fontset": "custom", "mathtext.rm": "Liberation Sans",
                     "mathtext.it": "Liberation Sans:italic", "mathtext.bf": "Liberation Sans:bold", "axes.unicode_minus": False})
MONO = "Liberation Mono"
OUT = sys.argv[1]
FR = "/media/tupa/SAMSUNG/infra_vlm_data/runs/2026-11-16-v4/G_conflict/GG3_comply_stop_M3_rep1/logs/perception/frames"
RB = "results/v5/figures_src/T4_flashing"
INF = dict(face="#EAF1FB", edge="#3B6FB6"); ROB = dict(face="#FFF4E0", edge="#D1801C")
SHR = dict(face="#EAF6EC", edge="#3C8C4E"); SRV = dict(face="#F0ECFA", edge="#6F4FB3"); WHT = dict(face="#FFFFFF", edge="#D1801C")
INK = "#1F2937"; GREY = "#6B7280"; RED = "#C62828"; GRN = "#2E7D32"; BLU = "#3B6FB6"; ORG = "#D1801C"
W, H = 17.2, 12.9
fig = plt.figure(figsize=(W / 2.54, H / 2.54)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off"); ax.set_aspect("equal")

def rbox(x, y, w, h, c, r=0.25, lw=1.1, z=2):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}", fc=c["face"], ec=c["edge"], lw=lw, zorder=z))
def panel(x, y, w, h, title, c):
    rbox(x, y, w, h, c, r=0.38, lw=1.4, z=1); ax.text(x + w / 2, y + h - 0.34, title, ha="center", va="center", fontsize=8.6, fontweight="bold", color=INK, zorder=2)
def label(x, y, t, size=6.2, color=INK, ha="center", bold=False, mono=False, z=6):
    ax.text(x, y, t, ha=ha, va="center", fontsize=size, color=color, fontweight="bold" if bold else "normal", family=MONO if mono else None, zorder=z, linespacing=1.25)
def box(x, y, w, h, lines, c, size=6.4, step=0.33, z=3):
    rbox(x, y, w, h, c, z=z); n = len(lines)
    for i, t in enumerate(lines):
        mono = t.startswith("/"); yy = y + h / 2 + (n - 1) * step / 2 - i * step
        label(x + w / 2, yy, t, (size + 0.6) if i == 0 else (size - 0.8 if mono else size - 0.2), GREY if mono else INK, bold=(i == 0), mono=mono, z=z + 1)
def arrow(p, q, color=INK, lw=1.2, ls="-", ms=9, z=5):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=ms, color=color, lw=lw, ls=ls, zorder=z, shrinkA=0, shrinkB=0))
def stack(x, y, w, h, files, d=0.12, z=4):
    """Overlapping photo deck. files[0] at the back (upper right), last file in front (lower left)."""
    n = len(files)
    for i, f in enumerate(files):
        k = n - 1 - i; xx, yy = x + k * d, y + k * d * 0.85
        ax.add_patch(FancyBboxPatch((xx - 0.03, yy - 0.03), w + 0.06, h + 0.06, boxstyle="round,pad=0,rounding_size=0.05", fc="#FFFFFF", ec="#9CA3AF", lw=0.6, zorder=z + 2 * i))
        ax.imshow(Image.open(f).convert("RGB"), extent=[xx, xx + w, yy, yy + h], zorder=z + 2 * i + 1, interpolation="lanczos")
    return w + (n - 1) * d, h + (n - 1) * d * 0.85
def card(x, y, w, h, title, files, caption, c, sw, sh, z=3):
    rbox(x, y, w, h, c, z=z); label(x + w / 2, y + h - 0.26, title, 7.0, bold=True)
    tw = sw + (len(files) - 1) * 0.12; stack(x + (w - tw) / 2, y + 0.45, sw, sh, files, z=z + 1)
    label(x + w / 2, y + 0.2, caption, 5.4, GREY)

ax.text(W / 2, H - 0.4, "Intersection infrastructure camera + interpreter + latency-aware execution contract", ha="center", va="center", fontsize=10.5, fontweight="bold", color=INK)

# ---- row 1 ----
y1, h1 = 6.6, 5.4
panel(0.3, y1, 7.1, h1, "Intersection infrastructure (edge PC)", INF)
card(0.55, 9.1, 2.3, 2.2, "Infra camera", [f"{FR}/00008_{i}_raw.jpg" for i in range(4)], "1080p + capture time", INF, 1.3, 0.73)
box(0.55, 7.0, 2.3, 1.3, ["Signal SPaT", "state, flashing,", "remaining time", "/infra/spat"], INF, size=6.0, step=0.28)
rbox(3.15, 7.0, 2.45, 4.3, INF, z=3); label(4.375, 11.04, "Interpreter node", 7.0, bold=True)
label(4.375, 10.5, "M2+: detect, track, rules\nM4/M6: VLM", 5.9); label(4.375, 9.8, "publish delayed by the\nmeasured processing time", 5.6)
stack(3.545, 7.78, 1.3, 0.73, [f"{FR}/00008_{i}.jpg" for i in range(4)], z=4); label(4.375, 7.27, "VLM input (annotated)", 5.0, GREY)
box(5.85, 9.0, 1.45, 1.5, ["GPU server", "VLM", "detector"], SRV, size=5.6, step=0.31)
arrow((2.85, 10.25), (3.15, 10.1)); arrow((2.85, 7.65), (3.15, 7.9))
arrow((5.6, 10.0), (5.85, 10.0), lw=1.0, ms=8); arrow((5.85, 9.55), (5.6, 9.55), lw=1.0, ms=8); label(6.55, 10.72, "HTTP", 5.6, GREY)

panel(9.6, y1, 7.3, h1, "Delivery robot", ROB)
rbox(9.9, 7.0, 2.7, 4.3, ROB, z=3); label(11.25, 11.04, "Execution node", 7.0, bold=True)
label(11.25, 10.4, "contract check:\nGO permit / cancel / wait", 5.9); label(11.25, 9.45, r"signal cond. $P$ $\wedge$ no hazard $C$" + "\nrecomputed with latest SPaT", 5.3)
label(11.25, 8.5, "re-check before commit\nline, every 0.2 s", 5.6); label(11.25, 7.5, "Nav2 goal send / cancel", 5.6)
card(13.0, 9.35, 2.0, 1.95, "Robot camera", [f"{RB}/sample_TT4_M5_rep1_robot1280_frame000_GREEN.png", f"{RB}/sample_TT4_M5_rep1_robot1280_frame023_UNKNOWN_lensOFF.png", f"{RB}/sample_TT4_flash_M5_rep1_robot1280_frame070.png"], "pedestrian signal", ROB, 1.2, 0.68)
box(13.0, 7.3, 2.0, 1.1, ["FAST-LIO, TF", "robot pose"], ROB)
box(15.3, 8.4, 1.4, 1.7, ["Nav2", "crossing goal", "path following"], ROB, size=5.9)
arrow((13.0, 10.2), (12.6, 10.0)); arrow((13.0, 7.85), (12.6, 8.1))
arrow((12.6, 9.1), (15.3, 9.1)); label(14.0, 8.78, "goal / cancel", 5.6)

arrow((7.4, 9.3), (9.6, 9.3), color=BLU, lw=1.8, ms=12)
label(8.5, 10.05, "hazard report /\nentry proposal\n+ capture time", 5.8, BLU, bold=True); label(8.5, 8.97, "/infra/*/hazard", 5.4, GREY, mono=True)
arrow((9.6, 7.9), (7.4, 7.9), color=GREY, lw=1.0, ls="--", ms=8); label(8.5, 7.6, "robot pose (comm.)", 5.6, GREY)

# ---- row 2: contract ----
y2, h2 = 2.95, 3.15
panel(0.3, y2, 16.6, h2, "Latency-aware execution contract: when an interpreter's GO becomes an entry permit", ROB)
steps = [("1  Format/consistency", "JSON schema valid;\ntruncated reply invalid;\nreported hazard → WAIT"),
         ("2  Fresh signal cond.", "P recomputed from SPaT\nand robot pose at check\ntime (not received value)"),
         ("3  Freshness", "evidence image captured\n≤ 3 s ago\n(by capture time)"),
         ("4  Two distinct images", "2 GO in a row, no hazard;\nsame image or reply\ncounted once"),
         ("5  Re-check", "start → commit line:\nsignal, pose, perception\nvalidity re-checked"),
         ("6  Signal cross-check", "robot camera green ≥ 1 s;\nred after start → cancel;\nSPaT lost → wait")]
x0, bw, gap = 0.6, 2.45, 0.25
for i, (t, d) in enumerate(steps):
    x = x0 + i * (bw + gap); rbox(x, 3.2, bw, 2.05, WHT, z=3)
    label(x + bw / 2, 4.9, t, 5.8, bold=True); label(x + bw / 2, 4.0, d, 5.3)
    if i < 5: arrow((x + bw, 4.2), (x + bw + gap, 4.2), lw=1.0, ms=8)
arrow((11.25, 7.0), (11.25, y2 + h2), color=ORG, lw=1.5, ms=11)

# ---- row 3: shared modules ----
y3, h3 = 0.3, 1.85
arrow((8.6, y2), (8.6, y3 + h3), color=GRN, lw=1.5, ms=11)
label(8.85, 2.55, "all pass → GO permit, entry", 6.2, GRN, ha="left", bold=True); label(8.35, 2.55, "any fails → cancel, wait", 6.2, RED, ha="right", bold=True)
panel(0.3, y3, 16.6, h3, "Shared modules after entry (identical for all methods)", SHR)
box(0.6, 0.5, 5.0, 0.95, ["Path following, LiDAR avoidance", "Nav2"], SHR, size=6.2, step=0.3)
box(5.9, 0.5, 5.4, 0.95, ["Yielding while crossing", "vehicle list from infra detection/tracking (no ground truth)"], SHR, size=5.8, step=0.3)
box(11.6, 0.5, 5.0, 0.95, ["Scoring (evaluation only)", r"$P \wedge C$ when crossing commit line $x$ = 2.48 m"], SHR, size=6.2, step=0.3)
for ext in ("pdf", "png"): fig.savefig(f"{OUT}.{ext}", dpi=300 if ext == "png" else None)
print("saved")
