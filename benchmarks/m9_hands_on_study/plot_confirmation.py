"""Plot per-run false positives and event latency from the frozen confirmation CSV."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
with (here / "stability_confirmation.csv").open(newline="") as stream:
    rows = list(csv.DictReader(stream))
fig, axes = plt.subplots(1, 2, figsize=(9.4, 3.9), sharey=True, layout="constrained")
for method, label, colour in [
    ("UI", "UI local", "#626b75"), ("v1", "Bản thử trước", "#b35717"), ("e5-d12-r0.3", "Bản mới", "#006f72")
]:
    part = [r for r in rows if r["method"] == method]
    fp = [100*int(r["fp"])/int(r["off"]) for r in part if r["delays_ms"]]
    delays = [int(v) for r in part for v in r["onset_ms"].split()]
    for ax, samples, total, xmax in zip(axes, (fp, [v for v in delays if v >= 0]), (len(fp), len(delays)), (9, 600)):
        values = np.sort(samples)
        y = 100*np.arange(1, len(values)+1)/total
        ax.step(np.r_[0,values,max(xmax,values[-1])], np.r_[0,y,y[-1]], where="post",
                label=label, color=colour, linewidth=2)
for ax, limit, target, xlabel, title in zip(
        axes, (9,600), (1,200), ("Thời gian hands-off bị báo ON (%)", "Độ trễ kể từ lệnh đặt tay (ms)"),
        ("72 ca có nhả tay", "242 lần đặt tay")):
    ax.set(xlim=(0,limit), ylim=(0,102), xlabel=xlabel, title=title)
    ax.axvline(target, linestyle=":", color="#24292f", linewidth=1.4)
    ax.grid(axis="y", alpha=.23)
axes[0].set_ylabel("Tỷ lệ tích lũy (%)")
axes[0].legend(loc="lower right", frameon=False)
fig.savefig(here/"confirmation.png", dpi=180)
