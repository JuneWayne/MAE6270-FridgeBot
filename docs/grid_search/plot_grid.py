import csv
import statistics as st
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap, LogNorm
from matplotlib.patches import Patch, Rectangle

src, out = Path(sys.argv[1]), Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
rows = list(csv.DictReader(src.open()))

TEXT, TEXT2, GRID, SURFACE = "#191919", "#666666", "#e6e6e6", "#ffffff"
BLUE, ORANGE, INVALID = "#257de0", "#f47230", "#d9d9d9"
RAMP = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]
cmap = LinearSegmentedColormap.from_list("blue", RAMP)
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 11, "text.color": TEXT,
    "axes.labelcolor": TEXT, "xtick.color": TEXT2, "ytick.color": TEXT2,
    "axes.edgecolor": GRID, "figure.facecolor": SURFACE, "axes.facecolor": SURFACE,
})

voxels = sorted({float(r["voxel_size_m"]) for r in rows})
waits = sorted({float(r["requested_timeout_s"]) for r in rows})


def grid(key):
    g = np.full((len(voxels), len(waits)), np.nan)
    for r in rows:
        if r["status"] == "ok":
            g[voxels.index(float(r["voxel_size_m"])), waits.index(float(r["requested_timeout_s"]))] = float(r[key])
    return g


def heatmap(ax, key, title, note, log):
    g = np.abs(grid(key))
    norm = LogNorm(vmin=np.nanmin(g), vmax=np.nanmax(g)) if log else None
    im = ax.imshow(g, cmap=cmap, norm=norm, origin="lower", aspect="auto")
    # Failed trials: grey cell with a cross, so failure is not read as a colour value
    for i in range(len(voxels)):
        for j in range(len(waits)):
            if np.isnan(g[i, j]):
                ax.add_patch(Rectangle((j - .5, i - .5), 1, 1, facecolor=INVALID, edgecolor=SURFACE, lw=2))
                ax.text(j, i, "×", ha="center", va="center", color=TEXT2, fontsize=12)
            else:
                ax.add_patch(Rectangle((j - .5, i - .5), 1, 1, fill=False, edgecolor=SURFACE, lw=2))
    ax.set_xticks(range(len(waits)), [f"{w:g}" for w in waits])
    ax.set_yticks(range(len(voxels)), [f"{v:g}" for v in voxels])
    ax.set_xlabel("SLAM transform_timeout (s)")
    ax.set_ylabel("ICP voxel size (m)")
    ax.set_title(title, loc="left", fontsize=12, fontweight="bold", pad=22)
    ax.text(0, 1.02, note, transform=ax.transAxes, fontsize=9.5, color=TEXT2)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(length=0)
    cb = plt.colorbar(im, ax=ax, fraction=0.046, pad=0.03)
    cb.outline.set_visible(False)
    cb.ax.tick_params(colors=TEXT2, length=0)
    cb.set_label("ms", color=TEXT2)
    return ax


def mark_rows(ax):
    # Outline the robot's current setting and the recommended one, named in the row labels
    names = {0.20: "robot now  0.2", 0.25: "recommended  0.25"}
    for v in names:
        i = voxels.index(v)
        ax.add_patch(Rectangle((-.5, i - .5), len(waits), 1, fill=False, edgecolor=TEXT, lw=1.6))
    ax.set_yticks(range(len(voxels)), [names.get(v, f"{v:g}") for v in voxels])


# Figure 1: three heatmaps
fig, axes = plt.subplots(1, 3, figsize=(19, 6.2))
heatmap(axes[0], "odom_mean_ms", "ICP odometry age", "Mean age of odom→base_link. Lower is better", False)
heatmap(axes[1], "scan_age_p95_ms", "SLAM data age (true lag)", "95th pct age of the scan behind map→odom. Log scale. Lower is better", True)
heatmap(axes[2], "tf_abs_p95_ms", "Transform stamp error", "95th pct |stamp − now|, includes the timeout post-dating. Log scale", True)
for ax in axes:
    mark_rows(ax)
fig.legend(handles=[Patch(facecolor=INVALID, label="× trial failed: no map or no advancing transform")],
           loc="lower center", frameon=False, fontsize=10, ncol=1, bbox_to_anchor=(0.5, -0.01))
fig.suptitle("Grid search: 10 voxel sizes × 10 SLAM timeouts, 100 trials, robot standing still (30 s each)",
             x=0.01, ha="left", fontsize=14, fontweight="bold")
fig.tight_layout(rect=(0, 0.05, 0.97, 0.95), w_pad=5)
fig.savefig(out / "grid_heatmaps.png", dpi=160, bbox_inches="tight")
plt.close(fig)


def by_voxel(key):
    med, lo, hi, n = [], [], [], []
    for v in voxels:
        vals = [float(r[key]) for r in rows if r["status"] == "ok" and float(r["voxel_size_m"]) == v]
        n.append(len(vals))
        med.append(st.median(vals) if vals else np.nan)
        lo.append(min(vals) if vals else np.nan)
        hi.append(max(vals) if vals else np.nan)
    return np.array(med), np.array(lo), np.array(hi), n


def style(ax):
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.tick_params(length=0)


# Figure 2: effect of voxel size
fig, ax = plt.subplots(figsize=(10, 5.6))
scan, slo, shi, n = by_voxel("scan_age_p95_ms")
odom, olo, ohi, _ = by_voxel("odom_mean_ms")
ax.fill_between(voxels, slo, shi, color=BLUE, alpha=0.15, lw=0)
ax.fill_between(voxels, olo, ohi, color=ORANGE, alpha=0.15, lw=0)
ax.plot(voxels, scan, color=BLUE, lw=2, marker="o", ms=8, mec=SURFACE, mew=2, label="SLAM data age, p95 (median of 10 timeouts)")
ax.plot(voxels, odom, color=ORANGE, lw=2, marker="o", ms=8, mec=SURFACE, mew=2, label="ICP odometry age, mean (median of 10 timeouts)")
ax.set_yscale("log")
ax.set_ylim(60, 40000)
ax.set_xlim(0.03, 0.6)
ax.set_xticks(voxels, [f"{v:g}" for v in voxels])
ax.set_xlabel("ICP voxel size (m)")
ax.set_ylabel("age (ms, log scale); band = min to max")
style(ax)
ax.text(voxels[-1] + .008, scan[-1], "SLAM data age (p95)", color=TEXT, va="center", fontsize=9.5)
ax.text(voxels[-1] + .008, odom[-1], "ICP odometry age (mean)", color=TEXT, va="center", fontsize=9.5)
for v, k in zip(voxels, n):
    ax.text(v, 25000, f"{k}/10", ha="center", fontsize=9.5, color=TEXT if k else "#b3261e", fontweight="bold" if not k else None)
ax.text(0.03, 34000, "valid trials:", fontsize=9.5, color=TEXT2)
ax.axvspan(0.025, 0.125, color=INVALID, alpha=0.5, lw=0)
ax.text(0.075, 200, "no map:\nICP uses\nall CPU", ha="center", fontsize=9.5, color=TEXT2)
ax.annotate("0.25 m: SLAM keeps up\n(≈200 ms in 10/10)", xy=(0.25, scan[voxels.index(0.25)]), xytext=(0.30, 1500),
            fontsize=10, color=TEXT, arrowprops=dict(arrowstyle="-", color=TEXT2, lw=1))
ax.annotate("0.20 m (robot now):\nSLAM lags 0.8–8 s", xy=(0.20, scan[voxels.index(0.20)]), xytext=(0.215, 9000),
            fontsize=10, color=TEXT, arrowprops=dict(arrowstyle="-", color=TEXT2, lw=1))
ax.set_title("Voxel size decides whether SLAM keeps up", loc="left", fontsize=13, fontweight="bold", pad=24)
ax.text(0, 1.015, "Dots: median over the 10 timeouts. Band: min to max. 100 trials, robot standing still.",
        transform=ax.transAxes, fontsize=9.5, color=TEXT2)
fig.tight_layout()
fig.savefig(out / "grid_voxel_effect.png", dpi=160, bbox_inches="tight")
plt.close(fig)


# Figure 3: effect of transform_timeout (voxel >= 0.25 m, where SLAM keeps up)
good = [r for r in rows if r["status"] == "ok" and float(r["voxel_size_m"]) >= 0.25]
age = [st.median(float(r["scan_age_p95_ms"]) for r in good if float(r["requested_timeout_s"]) == w) for w in waits]
stamp = [st.median(float(r["map_mean_ms"]) for r in good if float(r["requested_timeout_s"]) == w) for w in waits]
fig, ax = plt.subplots(figsize=(10, 5.6))
ax.axhline(0, color=TEXT2, lw=1)
ax.plot(waits, age, color=BLUE, lw=2, marker="o", ms=8, mec=SURFACE, mew=2, label="Real data age of map→odom, p95")
ax.plot(waits, stamp, color=ORANGE, lw=2, marker="o", ms=8, mec=SURFACE, mew=2, label="Stamp age of map→odom, mean (negative = in the future)")
ax.set_xticks(waits, [f"{w:g}" for w in waits])
ax.set_xlabel("SLAM transform_timeout (s)")
ax.set_ylabel("ms")
ax.set_xlim(0.05, 1.2)
style(ax)
ax.text(waits[-1] + .02, age[-1], "real data age, p95\n≈ 190 ms, flat", color=TEXT, va="center", fontsize=10)
ax.text(waits[-1] + .02, stamp[-1], "stamp age, mean:\nmoves into the\nfuture", color=TEXT, va="center", fontsize=10)
ax.set_title("transform_timeout does not make data fresher; it post-dates the stamp", loc="left", fontsize=13, fontweight="bold", pad=24)
ax.text(0, 1.015, "Median over the 60 trials with voxel ≥ 0.25 m. Slope ≈ −1000 ms per 1 s of timeout. Sweep ran with restamp_tf = false.",
        transform=ax.transAxes, fontsize=9.5, color=TEXT2)
ax.set_ylim(-1000, 400)
fig.tight_layout()
fig.savefig(out / "grid_timeout_effect.png", dpi=160, bbox_inches="tight")
plt.close(fig)
print("written", sorted(p.name for p in out.glob("*.png")))
