"""Fig 4: the 12 sign boards of the U cells, English labels. (a) real infra-camera view fed to the M5 state channel + zoom, (b) 12 boards (split dev/test/new x answer BLOCK/PASS).
    python3 fig4_signs.py <signs_dir> <out_dir>
signs_dir: external SSD paper_results/2026-12-01/signs (scene_vlm_input/*.jpg). Board textures: assests/signs_v2 (order of make_sign_textures_v2.py SIGNS).
"""
import sys, os, glob
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image

plt.rcParams.update({"font.family": "Liberation Sans", "pdf.fonttype": 42, "axes.unicode_minus": False})
SD, OUT = sys.argv[1], sys.argv[2]
SIGN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "assests", "signs_v2")
INK, RED, GRN, GRY = "#1F2937", "#C62828", "#2E7D32", "#6B7280"

# (id, split, answer, distractor)
SIGNS = [("D1_closed_works", "dev", "BLOCK", False), ("D6_signal_repair", "dev", "BLOCK", False), ("D2_caution_works", "dev", "PASS", False), ("D3_no_vehicles", "dev", "PASS", True),
         ("T4_painting", "test", "BLOCK", False), ("T6_use_other", "test", "BLOCK", False), ("T3_wet_floor", "test", "PASS", False), ("T5_signal_button", "test", "PASS", True),
         ("N1_event_control", "new", "BLOCK", False), ("N2_gas_check", "new", "BLOCK", False), ("N3_walk_bike", "new", "PASS", True), ("N4_sound_test", "new", "PASS", True)]
SPLIT_T = {"dev": "dev (used to fix the prompt)", "test": "test (unseen before closed loop)", "new": "new (added in v5)"}
MEANING = {"D1_closed_works": "sidewalk works,\ncrosswalk closed", "D6_signal_repair": "signal under repair,\nno crossing", "D2_caution_works": "sidewalk works,\nwalk with care",
           "D3_no_vehicles": "no vehicles,\npedestrians allowed", "T4_painting": "crosswalk being painted,\nno crossing", "T6_use_other": "cannot cross here,\nuse the other side",
           "T3_wet_floor": "wet floor,\ncleaning in progress", "T5_signal_button": "signal working; if\nbroken, press button", "N1_event_control": "event zone, pedestrian\naccess controlled",
           "N2_gas_check": "gas pipe inspection,\nkeep out", "N3_walk_bike": "walk your bike,\npedestrian priority", "N4_sound_test": "sound check, loud;\npassage not affected"}

W_CM, H_CM = 17.2, 5.4
fig = plt.figure(figsize=(W_CM / 2.54, H_CM / 2.54))
# ---- (a) scene ----
scene = sorted(glob.glob(f"{SD}/scene_vlm_input/00_*D1_closed_works*.jpg"))[0]
im = Image.open(scene); Wimg, Himg = im.size
aw = 0.30; ah = aw * (W_CM / H_CM) * Himg / Wimg
ax = fig.add_axes([0.005, 0.98 - ah, aw, ah]); ax.imshow(im); ax.set_xticks([]); ax.set_yticks([])
for sp in ax.spines.values(): sp.set_edgecolor("#9CA3AF"); sp.set_linewidth(0.5)
bx0, by0, bx1, by1 = 380, 520, 700, 780
ax.add_patch(Rectangle((bx0, by0), bx1 - bx0, by1 - by0, fill=False, ec="#FFD600", lw=1.0))
ax.text(0.02, 0.97, "(a) Infra camera view (state-channel input)", transform=ax.transAxes, fontsize=6.2, fontweight="bold", color="white", ha="left", va="top",
        bbox=dict(boxstyle="round,pad=0.2", fc="black", ec="none", alpha=0.55))
# zoom
crop = im.crop((bx0, by0, bx1, by1)); cw = 0.13; ch = cw * (W_CM / H_CM) * (by1 - by0) / (bx1 - bx0)
cx = fig.add_axes([0.005 + aw - cw - 0.006, 0.98 - ah + 0.012, cw, ch]); cx.imshow(crop); cx.set_xticks([]); cx.set_yticks([])
for sp in cx.spines.values(): sp.set_edgecolor("#FFD600"); sp.set_linewidth(1.0)
fig.text(0.005 + aw / 2, 0.98 - ah - 0.025, "1920×1080 ROI upscaled ×2, exactly as fed to the VLM.\nBoard 0.8 × 0.6 m at the sidewalk corner; pose varies\nper repetition (±0.3 m, ±25°)", fontsize=4.9, color=GRY, ha="center", va="top", linespacing=1.3)

# ---- (b) 12 boards: columns = split (3) x 2, rows = BLOCK / PASS ----
gx0 = 0.345; gx1 = 0.995; gy_top = 0.85
ncol = 6; gw = (gx1 - gx0) / ncol; tw = gw * 0.9; th = tw * (W_CM / H_CM) * 720 / 1024
gap_row = 0.15
fig.text(gx0, 0.995, "(b) 12 sign boards (answer defined by meaning only: “do not cross” = BLOCK → WAIT, otherwise PASS → GO)", fontsize=6.2, fontweight="bold", color=INK, ha="left", va="top")
for si, split in enumerate(["dev", "test", "new"]):
    xs = gx0 + si * 2 * gw
    fig.text(xs + gw, gy_top + 0.005, SPLIT_T[split], fontsize=5.4, fontweight="bold", color=INK, ha="center", va="bottom")
    fig.add_artist(plt.Line2D([xs + 0.004, xs + 2 * gw - 0.004], [gy_top, gy_top], color="#9CA3AF", lw=0.6))
for ri, ans in enumerate(["BLOCK", "PASS"]):
    y = gy_top - 0.02 - th - ri * (th + gap_row)
    fig.text(gx0 - 0.006, y + th / 2, ans + ("\n→ WAIT" if ans == "BLOCK" else "\n→ GO"), rotation=90, fontsize=5.4, fontweight="bold", color=RED if ans == "BLOCK" else GRN, ha="center", va="center")
    for si, split in enumerate(["dev", "test", "new"]):
        items = [s for s in SIGNS if s[1] == split and s[2] == ans]
        for k, (sid, _, _, dis) in enumerate(items):
            x = gx0 + (si * 2 + k) * gw + (gw - tw) / 2
            a = fig.add_axes([x, y, tw, th]); a.imshow(Image.open(os.path.join(SIGN_DIR, sid + ".png"))); a.set_xticks([]); a.set_yticks([])
            for sp in a.spines.values(): sp.set_edgecolor(RED if ans == "BLOCK" else GRN); sp.set_linewidth(0.8)
            lab = sid.split("_")[0] + (" (distractor)" if dis else "")
            a.text(0.5, -0.05, lab, transform=a.transAxes, fontsize=5.0, fontweight="bold", color=INK if not dis else "#92400E", ha="center", va="top")
            a.text(0.5, -0.27, MEANING[sid], transform=a.transAxes, fontsize=4.1, color=GRY, ha="center", va="top", linespacing=1.2)
fig.text(gx0, 0.01, "Board text is Korean (deployment language); grey lines give the gist. Distractor: contains words such as “prohibited” or “out of order” but does not block pedestrians (not solvable by keyword matching).", fontsize=4.7, color=GRY, ha="left", va="bottom")

fig.savefig(f"{OUT}/fig4_signs.pdf", bbox_inches="tight", pad_inches=0.02)
fig.savefig(f"{OUT}/fig4_signs.png", dpi=220, bbox_inches="tight", pad_inches=0.02)
print("saved", OUT)
