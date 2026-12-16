"""
02 - Traffic scenarios.

A scenario is a list of missions (start, goal, departure time) on an
environment. This example draws the main generators side by side on the same
map. Agents enter following a Poisson process: `flow_density` is the mean
number of new agents per second during `flow_entering_duration` seconds.

    python 02_scenarios.py
    python 02_scenarios.py --env nyc --density 0.2
    python 02_scenarios.py --env random30-seed101   # synthetic map: no roads, so no hubs

Takes ~5 s. Saves the figure to examples/out/02_scenarios.png.
"""

from _common import setup, plot_obstacles


def arguments(p):
    p.add_argument("--env", default="pompidou", help="environment name (env/environments/)")
    p.add_argument("--density", type=float, default=0.3, help="flow density (agents/s)")
    p.add_argument("--duration", type=float, default=100.0, help="flow entering duration (s)")


args = setup(__doc__, arguments)

import os
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from env import *

common = dict(filename=args.env, flow_entering_duration=args.duration,
              flow_density=args.density, max_time=1000.0, seed=101)

scenarios = {
    "Square convergent flow\n(used in the paper)": square_convergent_flow(**common),
    "Circular flow": circular_flow(deviation_angle_max=0.0, **common),
    "Crossing traffic": cross_traffic(deviation_angle_max=0.0, **common),
    "Opposite traffic": opposite_traffic(deviation_angle_max=0.0, **common),
}
# Hubs are placed on road nodes: only environments extracted from OSM have roads.
if import_data(args.env)["roads"]["nodes"]:
    scenarios["Hubs (4 hubs on road nodes)"] = hubs(n_hubs=4, **common)
else:
    print(f"'{args.env}' has no road network: skipping the hubs scenario.")

fig, axes = plt.subplots(1, len(scenarios), figsize=(5 * len(scenarios), 5.4))

for ax, (title, scenario) in zip(axes, scenarios.items()):
    plot_obstacles(ax, args.env)
    missions = scenario.missions
    segments = [(m.start, m.goal) for m in missions]
    times = [m.instant for m in missions]

    lines = LineCollection(segments, array=times, cmap="viridis", linewidths=0.8, alpha=0.7, zorder=2)
    ax.add_collection(lines)
    ax.scatter(*zip(*[m.start for m in missions]), s=6, c="black", zorder=3, label="start")
    ax.scatter(*zip(*[m.goal for m in missions]), s=12, marker="x", c="tab:red", zorder=3, label="goal")
    ax.set_title(f"{title}\n{len(missions)} agents")
    ax.autoscale()
    ax.set_xticks([]); ax.set_yticks([])

axes[0].legend(loc="lower left", fontsize=8)
fig.colorbar(lines, ax=axes, shrink=0.7, label="departure time (s)")
fig.suptitle(f"Scenario generators on '{args.env}' - straight lines join start and goal")

os.makedirs("out", exist_ok=True)
fig.savefig("out/02_scenarios.png", dpi=120, bbox_inches="tight")
print("Saved examples/out/02_scenarios.png")

# Any scenario can be printed or drawn with the library viewers:
verbose(scenarios["Square convergent flow\n(used in the paper)"])
plt.show()
