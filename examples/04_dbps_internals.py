"""
04 - Inside the DBPS planner.

Solves one planning problem and plots each intermediate step:

  (a) Path finding   the K non-homotopic paths Ray* finds for one agent,
                     drawn with the probability the LP gives to each
  (b) Decomposition  the extended Voronoi cells, coloured by capacity
                     (how many agents a cell accepts at the chosen threshold)
  (c) Timelines      expected number of agents in the most congested cell over
                     time, if everyone takes its shortest path vs. with the LP
  (d) LP solution    the (agent x path) probability matrix

    python 04_dbps_internals.py
    python 04_dbps_internals.py --env pompidou --k 10 --agent 12

Takes ~15 s. Saves the figure to examples/out/04_dbps_internals.png.
"""

from _common import setup, build_dbps_context, plot_obstacles


def arguments(p):
    p.add_argument("--env", default="random30-seed101")
    p.add_argument("--k", type=int, default=5, help="alternative paths per agent")
    p.add_argument("--density", type=float, default=0.4, help="flow density (agents/s)")
    p.add_argument("--threshold", type=float, default=0.15, help="density threshold")
    p.add_argument("--agent", type=int, default=None, help="agent shown in (a) (default: most split one)")


args = setup(__doc__, arguments)

import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from env import *
from sim import *
from sim.control.dbps.functions import build_timelines_from_dublin_curves

context = build_dbps_context(args.env, algo="LP", K=args.k, flow_density=args.density,
                             density_threshold=args.threshold, separation=10.0)
controller = solve_dbps(context)

vor = controller.dbps.vor                       # Extended_voronoi
curves = controller.functions                   # {(agent, k): smoothed path curve}
N, K = controller.N_agents, controller.K_paths
x_lp = np.array([controller.result["solution"][i] for i in range(N)])   # (N, K) probabilities

# Shortest-path baseline on the same candidate paths: all mass on the shortest curve
lengths = np.array([[curves[(i, k)].total_lengths for k in range(K)] for i in range(N)])
x_sp = np.zeros_like(x_lp)
x_sp[np.arange(N), lengths.argmin(axis=1)] = 1.0

# Capacity of each cell, as used by the LP constraints
capacity = vor.get_threshold(np.pi * controller.safety_radius ** 2, controller.density_threshold)

fig, axes = plt.subplots(2, 2, figsize=(13, 12))
(ax_a, ax_b), (ax_c, ax_d) = axes

# ---------------------------------------------------------------- (a) paths
agent = args.agent if args.agent is not None else int(x_lp.max(axis=1).argmin())
plot_obstacles(ax_a, args.env)
cmap = plt.get_cmap("plasma")
for k in np.argsort(x_lp[agent]):               # most probable path drawn last
    pts = curves[(agent, k)].sample(300)
    p = x_lp[agent, k]
    ax_a.plot(pts[:, 0], pts[:, 1], color=cmap(p), lw=1 + 4 * p, zorder=2,
              label=f"path {k}: p={p:.2f}, {lengths[agent, k]:.0f} m")
ax_a.plot(*controller.starts[agent], "go", ms=9, zorder=3)
ax_a.plot(*controller.goals[agent], "r*", ms=13, zorder=3)
ax_a.legend(fontsize=8, loc="lower left")
ax_a.set_title(f"(a) Ray*: {K} non-homotopic paths of agent {agent}")

# ---------------------------------------------------------------- (b) Voronoi
cells = list(vor.cell)
polys = PolyCollection([vor.cell[c]["geometry_coords"] for c in cells],
                       array=np.array([capacity[c] for c in cells]),
                       cmap="Blues", edgecolor="black", linewidth=0.4, zorder=0)
ax_b.add_collection(polys)
plot_obstacles(ax_b, args.env, color="dimgray")
fig.colorbar(polys, ax=ax_b, shrink=0.8, label="cell capacity (agents)")
ax_b.set_title(f"(b) Extended Voronoi decomposition: {len(cells)} cells")

# ---------------------------------------------------------------- (c) timelines
# A timeline lists, for each cell, when each (agent, path) is expected inside it.
timelines = build_timelines_from_dublin_curves(
    voronoi=vor, functions=curves, start_times=controller.start_times, sim_time=0.0,
    nominal_velocity=controller.reference_velocity, dl=3.0, uncertainty=controller.time_uncertainty)


def expected_count(events, x, t_grid):
    """Expected number of agents in a cell over time, for path probabilities x."""
    count, entered = np.zeros_like(t_grid), {}
    for t, i, k, _, status in events:           # events are sorted by time
        if status == 1:
            entered[(i, k)] = t
        elif (i, k) in entered:
            t_in = entered.pop((i, k))
            count += x[i, k] * ((t_grid >= t_in) & (t_grid < t))
    return count


t_grid = np.linspace(min(e[0] for ev, _ in timelines.values() for e in ev),
                     max(e[0] for ev, _ in timelines.values() for e in ev), 1000)
peaks = {c: expected_count(ev, x_sp, t_grid).max() / capacity.get(c, 1)
         for c, (ev, _) in timelines.items() if c in capacity}
cell = max(peaks, key=peaks.get)                # cell the most overloaded by shortest paths
events = timelines[cell][0]
ax_c.plot(t_grid, expected_count(events, x_sp, t_grid), label="shortest paths (SP)", color="tab:red")
ax_c.plot(t_grid, expected_count(events, x_lp, t_grid), label="DBPS (LP)", color="tab:blue")
ax_c.axhline(capacity[cell], color="black", ls="--", label="cell capacity")
ax_c.set_xlabel("time (as seen by the planner)")
ax_c.set_ylabel("expected number of agents")
ax_c.legend()
ax_c.set_title(f"(c) Timeline of the most congested cell (#{cell})")
ax_b.add_collection(PolyCollection([vor.cell[cell]["geometry_coords"]], facecolor="none",
                                   edgecolor="tab:red", linewidth=2.5, zorder=3))

# ---------------------------------------------------------------- (d) LP solution
im = ax_d.imshow(x_lp, aspect="auto", cmap="plasma", vmin=0, vmax=1, interpolation="nearest")
fig.colorbar(im, ax=ax_d, label="probability")
ax_d.set_xlabel("path index k")
ax_d.set_ylabel("agent i")
ax_d.set_title(f"(d) LP solution x[i, k] - {(x_lp.max(axis=1) < 0.99).sum()} of {N} agents split")

fig.suptitle(f"DBPS on '{args.env}': {N} agents, K={K}, threshold={args.threshold}", fontsize=14)
fig.tight_layout()
os.makedirs("out", exist_ok=True)
fig.savefig("out/04_dbps_internals.png", dpi=120, bbox_inches="tight")
print("Saved examples/out/04_dbps_internals.png")
plt.show()
