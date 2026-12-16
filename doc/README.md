# DBPS: Density-Based Path Selection

This repository holds the research code for **Density-Based Path Selection (DBPS)**, a planning method for multi-agent navigation in congested environments. Each agent gets *K* topologically distinct (non-homotopic) candidate paths. A linear program then assigns a probability to each path so that the expected number of agents in every region of the environment stays below a density threshold. At execution time, agents follow their selected path, and a geometric collision-avoidance algorithm (ORCA or AVOCADO) resolves local conflicts.

The repository includes the simulator, the environment and scenario generators, the large-scale experiment pipeline, and the simulation data behind the published results.

## Table of contents

- [Disclairmer](#disclaimer)
- [Features](#features)
- [Installation and setup](#installation-and-setup)
- [Examples](#examples)
- [Architecture](#architecture)
- [The DBPS algorithm](#the-dbps-algorithm)
- [The simulation pipeline](#the-simulation-pipeline)
- [Context and config files](#context-and-config-files)
- [Simulation data and results](#simulation-data-and-results)
- [Metrics](#metrics)

## Disclaimer

AI tool (Claude Opus 5.5) has been used to help generate, update and maintain the code of this project. The final cleaned up version of the github repository has been generated using AI.  

The codes in `/include/rvo` are built on top of the [RVO2 code](https://github.com/snape/RVO2). We've simply added new features and a python binding (pybind11). The codes in `/include/avocado` are RVO2-inspired C++ implementation of [AVOCADO](https://github.com/dmartinezbaselga/AVOCADO). The codes in `include/raystar` are our C++ implementation of the Raystar algorithm. 

```
@book{van-den-berg-2011,
	author = {Van Den Berg, Jur and Guy, Stephen J. and Lin, Ming and Manocha, Dinesh},
	booktitle = {Springer tracts in advanced robotics},
	month = {1},
	pages = {3--19},
	title = {{Reciprocal N-Body collision avoidance}},
	year = {2011},
	doi = {10.1007/978-3-642-19457-3\{_}1},
	url = {https://doi.org/10.1007/978-3-642-19457-3_1},
}

@article{martinez-baselga-2025,
	author = {Martinez-Baselga, Diego and Sebastián, Eduardo and Montijano, Eduardo and Riazuelo, Luis and Sagüés, Carlos and Montano, Luis},
	journal = {IEEE Transactions on Robotics},
	month = {1},
	pages = {2495--2511},
	title = {{AVOCADO: Adaptive Optimal Collision Avoidance Driven by Opinion}},
	volume = {41},
	year = {2025},
	doi = {10.1109/tro.2025.3552350},
	url = {https://doi.org/10.1109/tro.2025.3552350},
}

@inproceedings{yang-2024,
	author = {Yang, Tong and Huang, Li and Wang, Yue and Xiong, Rong},
	month = {5},
	pages = {16553--16559},
	title = {{Tree-based Representation of Locally Shortest Paths for 2D k-Shortest Non-homotopic Path Planning}},
	year = {2024},
	doi = {10.1109/icra57147.2024.10610073},
	url = {https://doi.org/10.1109/icra57147.2024.10610073},
}
```


## Features

- Generate environments: synthetic obstacle fields, or real urban maps extracted from OpenStreetMap.
- Generate scenarios: random, convergent, crossing, circular or hub-based traffic.
- Plan with DBPS and with three baselines: shortest path, path length and uniform.
- Simulate with geometric collision-avoidance algorithms (ORCA, AVOCADO), with or without conflict resolution.
- Visualise environments, scenarios and trajectories in 2D and 3D.
- Run large parameter sweeps in parallel with `make`, storing every run in SQLite.
- Explore and plot the results in a Jupyter notebook.

## Installation and setup

### 1. System requirements

- Python ≥ 3.13
- A C++17 compiler, CMake ≥ 3.18
- [CGAL](https://www.cgal.org/), needed by the visibility module:

```bash
sudo apt-get install build-essential cmake libcgal-dev
```

### 2. Python environment

```bash
git clone https://github.com/teochauvin/dev-tools.git
cd dev-tools

conda create -n dbps python=3.13
conda activate dbps
pip install -r requirements.txt
pip install -e .          # makes `sim` and `env` importable from anywhere
```

### 3. Build the C++ extensions

The performance-critical parts are written in C++ and exposed to Python through Cython or pybind11. Each library in `include/` builds a shared object (`.so`) that must be copied next to the Python module that imports it:

| Library | Purpose | Build command (run inside the library folder) | Copy the `.so` to |
|---|---|---|---|
| `include/raystar` | *K* shortest non-homotopic paths | `mkdir build && cd build && cmake .. && make -j` | `sim/control/dbps/` |
| `include/visibility` | Visibility queries (CGAL) | `mkdir build && cd build && cmake .. && make -j` | `sim/control/` |
| `include/rvo` | ORCA collision avoidance (RVO2) | `python setup.py build_ext --inplace` | `sim/wrapper/` |
| `include/avocado` | AVOCADO collision avoidance | `python setup.py build_ext --inplace` | `sim/wrapper/` |

Delete the library's `build/` directory before each rebuild. The `.so` files are gitignored because they depend on your platform and Python version.

### 4. Check the installation

```bash
python -c "import env, sim; from sim.control.dbps import dbps; print('OK')"
```

## Examples

The scripts in `examples/` each show one feature of the code, in the order you would use them: build a map, generate traffic, plan with DBPS, look inside the planner, replay a simulation. They run from any directory, take parameters (see `--help`), and accept `--no-plot` to run without opening windows. Figures are saved to `examples/out/`.

| Script | What it shows | Time |
|---|---|---|
| `01_osm_environment.py` | Build an environment from a real city: download buildings and streets from OpenStreetMap, merge and inflate them, export `env/environments/<name>.json`. Includes preset cities; refuses to overwrite an existing map unless `--force` is given. Needs internet. | 10–60 s |
| `02_scenarios.py` | Draw the traffic generators side by side on one map: square convergent flow (the one used in the paper), circular, crossing, opposite, and hubs (hubs only on OSM maps, which have roads). | ~5 s |
| `03_dbps_quickstart.py` | End-to-end DBPS run with the same calls as the pipeline: `Context_DBPS` → `solve_dbps` → `run_dbps` → metrics. Prints overdensity, losses of separation and throughput, with and without collision avoidance. Use `--algo SP` to compare with shortest paths. | ~20 s |
| `04_dbps_internals.py` | One figure per planner step: the *K* paths Ray\* finds for one agent, the Voronoi cells and their capacities, the expected occupancy of the most congested cell (shortest paths vs. LP), and the LP probability matrix. | ~15 s |
| `05_animate.py` | Replay a simulation: agents drawn with their safety disc, red during a loss of separation. `--nocdr` replays without collision avoidance, `--save` writes a gif, `--qt` opens the interactive Vispy/PyQt5 viewer. | ~20 s (+1 min for `--save`) |

```bash
cd examples
python 01_osm_environment.py --city nyc --radius 400 --name my_nyc
python 02_scenarios.py --env my_nyc
python 03_dbps_quickstart.py --env random30-seed101 --algo LP --k 5
python 04_dbps_internals.py --k 10
python 05_animate.py --algo SP --save
```

### DBPS in a few lines

`03_dbps_quickstart.py` is built around this core:

```python
from env import *
from sim import *

context = Context_DBPS(environment_name="random30-seed101", seed=101, flow_density=0.4,
                       K_alternative_paths=5, separation=10.0, density_threshold=0.15,
                       planning_algorithm="LP", max_simulation_duration=400.0)
context.update_id()
context.scenario = square_convergent_flow(filename=context.environment_name,
                                          flow_entering_duration=context.flow_entering_duration,
                                          flow_density=context.flow_density,
                                          max_time=context.max_simulation_duration, seed=context.seed)
context.environment_identifier = context.scenario.env_id

controller = solve_dbps(context)                     # K paths -> Voronoi -> LP
data = run_dbps(context, controller, samples=1, with_cdr=True, with_nocdr=False)
positions, actives = data["data"]["sample-0"]["cdr"]   # (T, N, 2), (T, N)
```

> **Note:** keep `separation=10` (the value used in the published experiments). With the default of 20, Ray\* can find fewer than *K* paths for some agents, and `solve_dbps` then fails.

## Architecture

```
dev-tools/
├── env/                    Environments & scenarios
│   ├── environments/       Pre-built environments (.json): nyc, pompidou, random*-seed101, ...
│   ├── osm_builder/        OpenStreetMap extraction → environment .json
│   ├── random_builder/     Synthetic obstacle fields
│   ├── scenario_builder/   Mission / Scenario dataclasses and traffic generators
│   ├── viewer/             Environment, scenario and trajectory plots
│   └── utils/              Environment loading helpers
├── sim/                    Simulator
│   ├── control/            Velocity controllers
│   │   ├── dbps/           DBPS planner: path finding, Voronoi decomposition, LP/ILP
│   │   ├── curves/         Dubins-like path smoothing
│   │   └── dbps_ngvf_guidance.py   Runtime guidance along the selected path
│   ├── wrapper/            Simulation loop (wrapper_dbps.py) and Context dataclass
│   ├── analyze/            Metrics: losses of separation, overdensity, throughput
│   └── gui/                2D / 3D trajectory visualisation
├── include/                C++ sources of the compiled extensions (see Installation)
├── simulation/             Experiment pipeline (Makefile, configs, solve, simulate, notebook)
├── results/                SQLite databases of the published experiments
├── examples/               Numbered, runnable examples (01 → 05)
├── requirements.txt
└── setup.py
```

Data flows through the modules like this:

```
env (environment + scenario) ─┐
                              ├─► sim.control.dbps (plan: K paths → LP → path distribution)
Context (parameters) ─────────┘                │
                                               ▼
               sim.wrapper.wrapper_dbps (sample paths, simulate with rvo2 / avocado)
                                               │
                                               ▼
                    sim.analyze (metrics) ──► SQLite database ──► analyze.ipynb
```

## The DBPS algorithm

1. **Path finding**: Ray\* (`include/raystar`) computes the *K* shortest paths that belong to distinct homotopy classes, for each agent.
2. **Spatial decomposition**: an extended Voronoi diagram of the obstacles splits free space into cells, and density is measured in each cell (`sim/control/dbps/voronoi/`).
3. **Timelines**: for every (agent, path, cell) triple, the planner computes the time interval during which the agent would occupy the cell. The interval is widened by the time uncertainty.
4. **Optimisation**: an LP (or ILP) assigns a probability `x[i][k]` to each agent's path, minimising path length plus a penalty on density violations. The constraints are:
   - `Σ_k x[i][k] = 1` for every agent;
   - for every cell and time interval, expected agent count ≤ threshold + slack.

   The formulation is in `sim/control/dbps/lp_problem.py` and is solved with PuLP and CBC.
5. **Guidance**: each agent samples one path from its distribution and follows a smoothed version of it, with collision avoidance active.

The pipeline compares four planning algorithms:

| Algorithm | Description |
|---|---|
| `LP` | DBPS: optimised distribution over the *K* paths |
| `SP` | Every agent takes its shortest path |
| `PathLength` | Distribution based on path length only, without density constraints |
| `Uniform` | Uniform distribution over the *K* paths (baseline) |

## The simulation pipeline

Large experiments live in `simulation/` and are orchestrated by its `Makefile`. There are three steps:

1. **Generate configs**: `generate_configs.py` takes the Cartesian product of the parameters to study (flow density, *K*, density threshold, time uncertainty, environment, separation) and writes one JSON file per combination to `configs/generated/`. The file name is its **tag**, for example `dens0.4_thr0.05_k10_u0_envnyc_sep10`.
2. **Solve**: `solve.py` computes the planning solution for each tag and each planning algorithm. It saves the solution to `saved/<tag>/<algo>.pkl`.
3. **Simulate**: `simulate.py` samples the planning distribution `SAMPLES` times (10 by default). Each sample is simulated twice: with collision avoidance (`CDR`) and without it (`NOCDR`). The metrics of every run are appended to `simulations.db`.

```bash
cd simulation
# choose the sweep: edit the function called at the bottom of generate_configs.py
# choose the algorithms: edit PLANNING_ALGOS in the Makefile
make -j8            # run everything; independent tags run in parallel
make archive        # tar the outputs into backups/
make clean          # remove configs/generated, saved/, assets/ and the database
```

`make` resumes where it stopped. Each finished step leaves a `.done` marker in `assets/<tag>/`, and the file `simulation.log` records the duration and peak RAM of every rule. All these outputs are gitignored.

## Context and config files

All parameters that a run shares across processes are gathered in the `Context_DBPS` dataclass (`sim/wrapper/context.py`). A config file holds only the parameters that differ from the defaults. `solve.py` turns it into a `Context_DBPS`.

`simulation/configs/default_dbps.json` is the base config that `generate_configs.py` modifies:

```json
{
    "environment_name": "random10-seed101",
    "seed": 101,
    "time_step": 0.1,
    "separation": 15.0,
    "time_horizon": 10.0,
    "flow_density": 0.6,
    "time_uncertainty": 2.0,
    "density_threshold": 0.5,
    "K_alternative_paths": 20,
    "max_simulation_duration": 1000.0,
    "collision_avoidance_algorithm": "rvo"
}
```

Any other `Context_DBPS` field can be set the same way, for example `nominal_speed`, `max_neighbors` or `planning_algorithm`.

## Simulation data and results

The databases used to produce the results are committed in `results/`:

| File | Environment(s) | Experiment | Rows |
|---|---|---|---|
| `artificial.db` | random10 / 20 / 30-seed101 | Sweep over density, threshold, *K* and uncertainty on synthetic maps | 72,000 |
| `nyc_convergent.db` | nyc | Convergent flow in a realistic urban map | 57,560 |
| `random_sampling_pompidou.db` | pompidou | Random-sampling sweep (*K*, threshold, density) | 9,000 |
| `random_sampling_random30.db` | random30-seed101 | Random-sampling sweep on a synthetic map | 9,000 |
| `opt_computation_time.db` | random10 / 20 / 30-seed101 | LP vs ILP solve time | 1,858 |

Every database has the same `results` table, with one row per simulated sample:

| Column | Content |
|---|---|
| `id`, `date` | Row id and time stamp |
| `algo` | Planning algorithm: `LP`, `SP`, `PathLength` or `Uniform` |
| `config_json` | `{"collision_avoidance": "CDR"/"NOCDR", "sample_id": ..., "parameters": {full Context_DBPS}}` |
| `metrics_json` | The metrics of the run (see [Metrics](#metrics)) |

You can query a database directly:

```python
import sqlite3, json, pandas as pd

df = pd.read_sql("SELECT algo, config_json, metrics_json FROM results",
                 sqlite3.connect("results/artificial.db"))
df = df.join(pd.json_normalize(df.pop("config_json").map(json.loads)))
df = df.join(pd.json_normalize(df.pop("metrics_json").map(json.loads)))
df.groupby(["algo", "parameters.flow_density"])["od_obs"].mean()
```

To reproduce the figures, open `simulation/analyze.ipynb` and set `DB_PATH` to one of the files above.

The intermediate planning solutions (`saved/*.pkl`) are not distributed because they total several GB. Re-running the pipeline regenerates them.

## Metrics

`simulate.py` computes these metrics for every run and stores them in `metrics_json`:

| Key | Meaning |
|---|---|
| `od` | Expected overdensity seen by the planner: the LP slack evaluated on the algorithm's path distribution |
| `od_obs` | Observed overdensity: agents in excess of each Voronoi cell's capacity, summed over cells and time steps |
| `nlos` | Number of losses of separation (pairs closer than `separation`), summed over time steps |
| `nlos_int` | Total intensity of losses of separation |
| `throughput` | Fraction of agents that are not stuck at the end of the simulation |
| `opt_duration` | Time spent in the planning optimisation, in seconds (not recorded in `artificial.db` or `nyc_convergent.db`, which predate it) |
