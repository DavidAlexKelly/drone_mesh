#!/usr/bin/env python3
"""Draws one run: flight paths, link used, latency and deliveries.

    python3 analysis/plot_run.py runs/<run folder>
Needs matplotlib:  python3 -m pip install matplotlib
"""
import csv, json, sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

run = Path(sys.argv[1])
rows = lambda name: list(csv.DictReader(open(run / f"{name}.csv")))
summary = json.loads((run / "summary.json").read_text())
COLOURS = {"mesh": "#2a78d6", "satellite": "#eb6834"}
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": "#e5e4e0"})

fig, ax = plt.subplots(2, 2, figsize=(12, 9), constrained_layout=True)
fig.suptitle(f"{summary['scenario']}, seed {summary['seed']}", fontsize=14, fontweight="bold", x=0.01, ha="left")

# Which link each drone sends on, from its own route changes.
changes = defaultdict(list)
for e in rows("events"):
    if e["event"] == "route_change" and e["node"] != "0":
        changes[e["node"]].append((float(e["time_s"]), e["detail"].split("-> ")[1].split(",")[0]))
track = defaultdict(list)
for r in rows("trajectory"):
    track[r["drone"]].append((float(r["time_s"]), float(r["north_m"]), float(r["east_m"]), float(r["height_m"])))

a = ax[0, 0]
if (run / "map.json").exists():
    for b in json.loads((run / "map.json").read_text())["buildings"]:
        a.fill([p[1] for p in b["o"]], [p[0] for p in b["o"]], color="#c9c7c0", lw=0, zorder=0)
followers = {str(f["drone"]) for f in summary.get("following", [])}
for d, pts in track.items():
    marks = [(0.0, "mesh")] + changes[d] + [(1e12, "")]
    for (t0, link), (t1, _) in zip(marks, marks[1:]):
        part = [p for p in pts if t0 - 0.11 <= p[0] <= t1]
        a.plot([p[2] for p in part], [p[1] for p in part], color=COLOURS.get(link, "#4a3aa7"), lw=1.6, ls="--" if d in followers else "-")
    far = max(pts, key=lambda p: abs(p[1]) + abs(p[2]))
    a.annotate(f"drone {d}", (far[2], far[1]), textcoords="offset points", xytext=(5, 4), fontsize=9)
gn, ge = summary["ground_position"]
a.plot(ge, gn, "k^", ms=8)
a.annotate("ground station", (ge, gn), textcoords="offset points", xytext=(6, -12), fontsize=9)
a.set(title="Flight paths, coloured by link", xlabel="East (m)", ylabel="North (m)")
a.set_aspect("equal", "datalim")

a = ax[0, 1]
for d, pts in track.items():
    a.plot([p[0] for p in pts], [p[3] for p in pts], lw=1.4, label=f"drone {d}")
a.set(title="Height", xlabel="Time (s)", ylabel="Metres")
if len(track) <= 8:
    a.legend(frameon=False, fontsize=8)

if (run / "packets.csv").exists():
    packets = [p for p in rows("packets") if p["result"] in ("delivered", "lost")]
    for link, colour in COLOURS.items():
        mine = [p for p in packets if p["link"] == link]
        if not mine:
            continue
        ok = [p for p in mine if p["result"] == "delivered"]
        ax[1, 0].scatter([float(p["sent_s"]) for p in ok], [float(p["latency_ms"]) for p in ok], s=5, color=colour, alpha=0.5, label=link, lw=0)
        bins = defaultdict(lambda: [0, 0])
        for p in mine:
            b = bins[int(float(p["sent_s"]) // 5)]
            b[0] += 1
            b[1] += p["result"] == "delivered"
        keys = sorted(bins)
        ax[1, 1].plot([k * 5 + 2.5 for k in keys], [100 * bins[k][1] / bins[k][0] for k in keys], color=colour, lw=1.8, marker="o", ms=3, label=link)
ax[1, 0].set(title="Time to deliver each packet", xlabel="Time (s)", ylabel="Milliseconds", yscale="log")
ax[1, 1].set(title="Packets delivered, in 5 s steps", xlabel="Time (s)", ylabel="Per cent", ylim=(-3, 103))
for a in ax[1]:
    if a.get_legend_handles_labels()[0]:
        a.legend(frameon=False)

if followers:
    ax[0, 0].text(0.01, 0.01, "Dashed: following another drone", transform=ax[0, 0].transAxes, fontsize=8, color="#6b6a65")

out = run / "plot.png"
fig.savefig(out, dpi=130)
print(out)
