"""
Shared helpers for the examples.

Import this module *before* `env` / `sim`:

    from _common import setup
    args = setup(__doc__)
    from env import *

`setup` makes the examples runnable from any directory, adds a `--no-plot`
flag (non-interactive matplotlib backend, useful on servers / CI), and parses
any extra arguments the example declares.
"""

import argparse
import os
import sys
from pathlib import Path

EXAMPLES_DIR = Path(__file__).resolve().parent
REPO_ROOT = EXAMPLES_DIR.parent
ENV_DIR = REPO_ROOT / "env" / "environments"


def setup(description: str, add_arguments=None) -> argparse.Namespace:
    """Parse arguments, fix the working directory and the matplotlib backend."""

    parser = argparse.ArgumentParser(
        description=description, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--no-plot", action="store_true", help="do not open any window")
    if add_arguments:
        add_arguments(parser)
    args = parser.parse_args()

    # Environments are loaded from "../env/environments/" (relative to the working
    # directory), so the examples always run from inside examples/.
    os.chdir(EXAMPLES_DIR)
    sys.path.insert(0, str(REPO_ROOT))

    if args.no_plot:
        import matplotlib
        matplotlib.use("Agg")

    return args


def plot_obstacles(ax, env_name: str, color: str = "lightgray"):
    """Draw the obstacles of an environment on a matplotlib axis."""

    from env import import_data

    data = import_data(env_name)
    for obs, _ in data["geometries"]:
        ax.fill(obs["x"], obs["y"], color=color, zorder=1)
    b = data["buffer_distance"]
    ax.set_xlim(-b, b)
    ax.set_ylim(-b, b)
    ax.set_aspect("equal")
    return data


def build_dbps_context(env_name: str, algo: str = "LP", K: int = 5,
                       flow_density: float = 0.4, separation: float = 10.0,
                       density_threshold: float = 0.15, duration: float = 400.0,
                       seed: int = 101):
    """
    Build a Context_DBPS and its convergent-flow scenario, exactly like
    simulation/solve.py does for the published experiments.
    """

    from env import square_convergent_flow
    from sim import Context_DBPS

    context = Context_DBPS(
        environment_name=env_name,
        seed=seed,
        flow_density=flow_density,
        K_alternative_paths=K,
        separation=separation,
        density_threshold=density_threshold,
        planning_algorithm=algo,
        max_simulation_duration=duration,
    )
    context.update_id()

    scenario = square_convergent_flow(
        filename=env_name,
        flow_entering_duration=context.flow_entering_duration,
        flow_density=context.flow_density,
        max_time=context.max_simulation_duration,
        agent_types=["UAV"],
        seed=context.seed,
    )
    context.scenario = scenario
    context.environment_identifier = scenario.env_id
    return context
