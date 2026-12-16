import argparse
import pickle
import os
import numpy as np
import sys
import gc

from env import *
from sim import *

import sqlite3
import json
import datetime

_DB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'simulations.db')


class NumpyEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, (np.float32, np.float64)):
            return float(obj)
        if isinstance(obj, (np.int32, np.int64)):
            return int(obj)
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        return super(NumpyEncoder, self).default(obj)


def _process_simulation_run(mode_key, value, sample_id, context, controller):
    """Compute metrics for one CDR or NOCDR sample and insert into the database."""

    positions_raw, actives_raw = value[mode_key]
    trajectories = preprocess_positions(positions_raw)
    actives = preprocess_actives(actives_raw)

    N_agents = trajectories.shape[0]

    los = los_per_timestep(trajectories, actives, context.separation)
    stucked = get_stucked_agents(trajectories, actives)
    throughput = 1 - (np.sum(stucked[:, -1]) / N_agents)

    # od = LP planning slack evaluated on this algorithm's path distribution.
    # For SP (binary x) this equals the actual expected overdensity.
    # For LP it is the minimised residual (0 when LP succeeds).
    od = float(controller.result.get("opt_value_slack") or 0.0)

    # od_obs = observed overdensity: simulation-time agent count excess over LP cell capacity.
    # Uses the same threshold definition as the LP (integer count, packing-ratio scaled).
    safety_area = np.pi * (context.separation / 2) ** 2
    lp_thresholds = controller.dbps.vor.get_threshold(safety_area, context.density_threshold)
    count_dict = controller.dbps.vor.compute_count(trajectories, actives)
    od_obs = 0.0
    for cell_id, counts in count_dict.items():
        cap = lp_thresholds.get(cell_id, 1)
        od_obs += float(np.sum(np.maximum(counts - cap, 0)))

    nlos = float(np.sum(los[:, 0]))
    nlos_int = float(np.sum(los[:, -1]))

    results_data = {"od": od, "od_obs": od_obs, "nlos": nlos, "nlos_int": nlos_int, "throughput": throughput, "opt_duration":controller.optimisation_duration}
    config_data = {
        "collision_avoidance": mode_key.upper(),
        "sample_id": sample_id,
        "parameters": context.as_json()
    }

    try:
        with sqlite3.connect(_DB_PATH, timeout=30) as conn:
            conn.execute('PRAGMA journal_mode=WAL;')
            conn.execute('''
                CREATE TABLE IF NOT EXISTS results (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    date TEXT,
                    algo TEXT,
                    config_json TEXT,
                    metrics_json TEXT
                )
            ''')
            conn.execute(
                'INSERT INTO results (date, algo, config_json, metrics_json) VALUES (?, ?, ?, ?)',
                (
                    datetime.datetime.now().isoformat(),
                    context.planning_algorithm,
                    json.dumps(config_data, cls=NumpyEncoder),
                    json.dumps(results_data, cls=NumpyEncoder),
                )
            )
    except sqlite3.OperationalError as e:
        print(f"DB insert failed after 30s timeout: {e}")


def tmp_metrics(data: Dict, context: Context_DBPS, controller: DBPS_NGVF_Guidance):
    """From simulation data, compute useful metrics and insert in the SQL database."""

    assert data.get("id", None) == context.context_identifier

    for key, value in data["data"].items():
        sample_id = key.split("-")[1]

        if data.get("with_nocdr", False):
            _process_simulation_run("nocdr", value, sample_id, context, controller)

        if data.get("with_cdr", False):
            _process_simulation_run("cdr", value, sample_id, context, controller)


def main():

    parser = argparse.ArgumentParser(description="Exécution de la simulation")
    parser.add_argument("--input", required=True, help="Chemin vers le fichier .pkl (solution)")
    parser.add_argument("--config", required=True, help="Config JSON pour backup")
    parser.add_argument("--tag", required=True)
    parser.add_argument("--samples", type=int, default=10)
    args = parser.parse_args()

    if not os.path.exists(args.input):
        print(f"Error : file {args.input} does not exist.")
        sys.exit(1)

    with open(args.input, "rb") as f:
        context, controller = pickle.load(f)

    try:
        data = run_dbps(context, controller, args.samples, with_cdr=True, with_nocdr=True)
    except Exception as e:
        print(f"Error during run_dbps : {e}")
        sys.exit(1)

    tmp_metrics(data, context, controller)

    del data
    gc.collect()

if __name__ == "__main__":
    pass 
    main()
