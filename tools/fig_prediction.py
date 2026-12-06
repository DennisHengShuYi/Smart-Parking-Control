#!/usr/bin/env python3
"""Draw the Part 1 predicted schedule (made from design estimates, before testing)."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

out = sys.argv[1] if len(sys.argv) > 1 else "fig_predicted_schedule.png"
rows = {"SENSOR (P5)": 5, "DISPLAY (P4)": 4, "LINK tx (P4)": 3, "STATUS (P3)": 2, "ANALYTICS (P2)": 1}
col = {"SENSOR (P5)": "#c0392b", "DISPLAY (P4)": "#8e44ad", "LINK tx (P4)": "#7f8c8d",
       "STATUS (P3)": "#2980b9", "ANALYTICS (P2)": "#27ae60"}
segs = {
    "STATUS (P3)": [(0, 5, "ST0")],
    "SENSOR (P5)": [(10, 12, "S0")],
    "DISPLAY (P4)": [(15, 16, ""), (25, 26, "")],
    "ANALYTICS (P2)": [(5, 10, "A0"), (12, 15, ""), (16, 25, "A0"), (26, 69, "A0 (finishes at 69)")],
}
fig, ax = plt.subplots(figsize=(9, 3.2))
for name, ss in segs.items():
    for a, b, t in ss:
        ax.broken_barh([(a, b - a)], (rows[name] - 0.3, 0.6), color=col[name])
        if t:
            ax.text((a + b) / 2, rows[name], t, ha="center", va="center", fontsize=7, color="white")
for a, b, t in [(5, 15, "R1"), (15, 25, "U2")]:
    ax.broken_barh([(a, b - a)], (2.8, 0.4), color=col["LINK tx (P4)"], alpha=0.7)
    ax.text((a + b) / 2, 3, t, ha="center", va="center", fontsize=7, color="white")
ax.broken_barh([(12, 3)], (3.25, 0.2), facecolor="none", edgecolor="#c0392b", hatch="////")
ax.annotate("U2 waiting 12-15 ms (blocked: link busy with R1, non-preemptive)", xy=(15, 3.35), xytext=(32, 3.25),
            fontsize=7, va="center", arrowprops=dict(arrowstyle="->", lw=0.7))
ax.annotate("S0 preempts A0 (10-12 ms)", xy=(11, 1.25), xytext=(18, 1.62), fontsize=7, va="center",
            arrowprops=dict(arrowstyle="->", lw=0.7))
ax.annotate("FULL shown at 26 ms: response 16 ms < 50 ms deadline", xy=(26, 4), xytext=(32, 4.45), fontsize=7,
            va="center", arrowprops=dict(arrowstyle="->", lw=0.7))
for x, r in [(0, "STATUS (P3)"), (0, "ANALYTICS (P2)"), (10, "SENSOR (P5)")]:
    ax.plot([x], [rows[r] + 0.38], marker="v", color="black", ms=5)
ax.set_yticks(list(rows.values()))
ax.set_yticklabels(list(rows.keys()), fontsize=8)
ax.set_xlim(0, 100)
ax.set_xlabel("time since t0 (ms)   [v = job release]")
ax.grid(axis="x", alpha=0.3)
ax.set_title("Predicted schedule (design estimates, before testing)", fontsize=10)
fig.tight_layout()
fig.savefig(out, dpi=200)
