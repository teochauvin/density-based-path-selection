"""
03 - DBPS quick start: plan, simulate, measure.

The smallest end-to-end run, using the same calls as the experiment pipeline
(simulation/solve.py and simulation/simulate.py):

  1. Context_DBPS   all the parameters of a run
  2. scenario       agents converging from the borders of the map
  3. solve_dbps     K paths per agent + Voronoi decomposition + LP
  4. run_dbps       sample one path per agent and simulate it, with collision
                    avoidance (CDR, ORCA) and without (NOCDR)
  5. metrics        losses of separation and observed overdensity

    python 03_dbps_quickstart.py
    python 03_dbps_quickstart.py --algo SP          # compare with shortest paths
    python 03_dbps_quickstart.py --env pompidou --k 10

Takes ~15 s with the defaults.
"""

from _common import setup, build_dbps_context


def arguments(p):
    p.add_argument("--env", default="random30-seed101")
    p.add_argument("--algo", default="LP", choices=["LP", "ILP", "SP", "PathLength", "Uniform"])
    p.add_argument("--k", type=int, default=5, help="alternative paths per agent")
    p.add_argument("--density", type=float, default=0.4, help="flow density (agents/s)")
    p.add_argument("--threshold", type=float, default=0.15, help="density threshold")


args = setup(__doc__, arguments)

import numpy as np
from env import *
from sim import *

# NOTE: with separation=20, Ray* can find fewer than K paths for some agents,
# which the planner does not support yet: keep separation=10 (as in the paper).
context = build_dbps_context(args.env, algo=args.algo, K=args.k, flow_density=args.density,
                             density_threshold=args.threshold, separation=10.0)
print(f"\n{len(context.scenario.missions)} agents on '{args.env}', {args.algo} with K={args.k}\n")

# --- Plan ---
controller = solve_dbps(context)
result = controller.result
probabilities = np.array([result["solution"][i] for i in sorted(result["solution"])])

# --- Simulate one sample, with and without collision avoidance ---
data = run_dbps(context, controller, samples=1, with_cdr=True, with_nocdr=True)
runs = data["data"]["sample-0"]

# --- Metrics ---
safety_area = np.pi * (context.separation / 2) ** 2
capacity = controller.dbps.vor.get_threshold(safety_area, context.density_threshold)


def measure(positions, actives):
    trajectories, actives = preprocess_positions(positions), preprocess_actives(actives)
    los = los_per_timestep(trajectories, actives, context.separation)
    counts = controller.dbps.vor.compute_count(trajectories, actives)
    od_obs = sum(np.maximum(c - capacity.get(cell, 1), 0).sum() for cell, c in counts.items())
    stuck = get_stucked_agents(trajectories, actives)
    return {
        "losses of separation (nlos)": los[:, 0].sum(),
        "observed overdensity (od_obs)": od_obs,
        "throughput": 1 - stuck[:, -1].sum() / trajectories.shape[0],
    }


print("\n================ Results ================")
print(f"Planner objective          : {result['opt_value']:.1f} "
      f"(length {result['opt_value_distance']:.1f} + overdensity {result['opt_value_slack']:.1f})")
print(f"Agents with a split choice : {(probabilities.max(axis=1) < 0.99).sum()} / {len(probabilities)}")
print(f"Optimisation time          : {controller.optimisation_duration:.2f} s")
print(f"\n{'metric':32s}{'CDR':>10s}{'NOCDR':>10s}")
cdr, nocdr = measure(*runs["cdr"]), measure(*runs["nocdr"])
for key in cdr:
    print(f"{key:32s}{cdr[key]:10.2f}{nocdr[key]:10.2f}")

# --- Plot the flown trajectories ---
traj_view_2d(args.env, context.scenario, runs["cdr"][0], roads=False,
             title=f"{args.algo}, K={args.k} - trajectories with collision avoidance")
