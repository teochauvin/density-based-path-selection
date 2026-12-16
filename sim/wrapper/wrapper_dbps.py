#!/usr/bin/env python

try:
    from . import avocado, rvo2  # , vrorca
except ImportError:
    print(
        f"One of the simulation module cannot be imported. Please check your .so files. You might compile again to resolve the issue."
    )

from env import *
from ..control import *
from .context import Context_DBPS

from time import time
from typing import List, Tuple, Dict


def solve_dbps(context: Context_DBPS) -> DBPS_NGVF_Guidance:
    """
    From a given simulation context, solve the optimisation problem and returns the controller with solution.

    Parameter:
    ----------
    context: Context_DBPS
        The simulation context.
    """

    starts = []
    targets = []
    start_times = []
    vehicles = []

    # Load environment
    data = import_data(context.environment_name)
    vertices = []

    # debug --
    # env_view_2d(environment_filename)

    # Add each obstacle
    geometries = data["geometries"]
    for obs in geometries:
        coords = list(zip(obs[0]["x"], obs[0]["y"]))
        vertices.append(coords)

    # Set up scenarios
    for i, m in enumerate(context.scenario.missions):
        starts.append(m.start)
        targets.append(m.goal)
        start_times.append(m.instant)
        vehicles.append(m.type)

    print("geometries loaded")

    # debug -- 
    #scenario_view_2d(context.scenario, plot_roads=False, save=True)

    # TODO: DBPS_NGVF_Guidance should use context too
    pv_controller = DBPS_NGVF_Guidance(
        geometries,
        vertices,
        starts=starts,
        goals=targets,
        start_times=start_times,
        reference_speed=context.nominal_speed,
        buffer_size=data["buffer_distance"],
        K_paths=context.K_alternative_paths,
        separation_radius=context.separation / 2,
        density_threshold=context.density_threshold,
        time_uncertainty=context.time_uncertainty,
        method=context.planning_algorithm,
    )

    print("NGVF initialized")

    # Compute paths
    pv_controller.compute_paths(
        simulation_time=0.0, sample_seed=context.seed, solution=pv_controller.solution
    )

    # debug -- Visualize
    # path_view_2d(environment_filename, scenario, pv_controller.paths, roads=False)

    return pv_controller


def run_dbps(
    context: Context_DBPS,
    controller: DBPS_NGVF_Guidance,
    samples: int,
    with_cdr: bool,
    with_nocdr: bool,
) -> Dict:
    """
    Run the simulation of a given context and a precomputed controller.
    The solution can be sampled several times to have statistical results.

    Parameter:
    ----------
    context: Context_DBPS
    controller: DBPS_NGVF_Guidance
    samples: int
    """

    starts = []
    targets = []
    start_times = []
    vehicles = []

    data_out = {
        "id": context.context_identifier,
        "nsamples": samples,
        "with_cdr": with_cdr,
        "with_nocdr": with_nocdr,
        "data": {},
    }

    # Load environment
    data = import_data(context.environment_name)
    vertices = []

    # debug --
    # env_view_2d(environment_filename)

    # Add each obstacle
    geometries = data["geometries"]
    for obs in geometries:
        coords = list(zip(obs[0]["x"], obs[0]["y"]))
        vertices.append(coords)

    # Set up scenarios
    for i, m in enumerate(context.scenario.missions):
        starts.append(m.start)
        targets.append(m.goal)
        start_times.append(m.instant)
        vehicles.append(m.type)

    # Repeat the mission-scenario a given number of time
    for s in range(samples):

        # Reset NGVF parameters
        controller.clear()

        # Compute paths
        controller.compute_paths(
            simulation_time=0.0,
            sample_seed=context.seed + 100000 * s,
            solution=controller.solution,
        )


        # Visualize
        # path_view_2d(environment_filename, scenario, pv_controller.paths, roads=False)

        # with NOCDR (max neighbors = 0) and with/without CDR
        max_neighbors = []
        if with_cdr:
            max_neighbors.append(context.max_neighbors)
        if with_nocdr:
            max_neighbors.append(0)

        for max_n in max_neighbors:

            # t0 = time()

            # Reset paths guiding point
            controller.reset()

            # Init data (positions, etc)
            positions = []
            actives = []
            success = 0

            # Init simulation
            match context.collision_avoidance_algorithm:

                case "avocado":
                    sim = avocado.PyRVOSimulator(
                        timeStep=context.time_step,
                        neighborDist=context.neighbor_distance,
                        maxNeighbors=max_n,
                        timeHorizon=context.time_horizon,
                        timeHorizonObst=context.time_horizon_obstacle,
                        radius=context.separation / 2,
                        maxSpeed=context.nominal_speed,
                    )

                case "rvo":
                    sim = rvo2.PyRVOSimulator(
                        timeStep=context.time_step,
                        neighborDist=context.neighbor_distance,
                        maxNeighbors=max_n,
                        timeHorizon=context.time_horizon,
                        timeHorizonObst=context.time_horizon_obstacle,
                        radius=context.separation / 2,
                        maxSpeed=context.nominal_speed,
                    )

            # Verify environment and simulation are compatible
            if data["env_id"] != context.scenario.env_id:
                raise ValueError(
                    "The id of the environment and scenario are not the same. "
                )

            # Init scenario in simulation
            for i, m in enumerate(context.scenario.missions):
                sim.addAgent(m.start)
                sim.setAgentActiveFlag(i, False)
                sim.setAgentIsArrivedFlag(i, False)

            # Process obstacles
            for obs in geometries:
                coords = list(zip(obs[0]["x"], obs[0]["y"]))
                sim.addObstacle(coords)
            sim.processObstacles()

            # --- Loop ---
            running = True
            while running:

                # Activate agents
                for i in range(sim.getNumAgents()):
                    if (
                        not sim.getAgentActiveFlag(i)
                        and not sim.getAgentIsArrivedFlag(i)
                        and start_times[i] <= sim.getGlobalTime()
                    ):
                        sim.setAgentActiveFlag(i, True)

                # Find the pref velocity for each agent
                for i in range(sim.getNumAgents()):
                    if sim.getAgentActiveFlag(i):
                        pref_velocity = controller.get_preferred_velocity(
                            sim.getAgentPosition(i), i, context.nominal_speed
                        )
                        sim.setAgentPrefVelocity(
                            i, (pref_velocity[0], pref_velocity[1])
                        )

                # Is target reached
                for i in range(sim.getNumAgents()):
                    if sim.getAgentActiveFlag(i) and controller.is_target_reached(
                        sim.getAgentPosition(i), targets[i], tol=context.separation
                    ):
                        sim.setAgentActiveFlag(i, False)
                        sim.setAgentIsArrivedFlag(i, True)
                        success += 1

                # Do RVO2 step
                sim.doStep()

                # Add data
                positions.append(
                    [
                        sim.getAgentPosition(agent_no)
                        for agent_no in range(sim.getNumAgents())
                    ]
                )
                actives.append(
                    [
                        sim.getAgentActiveFlag(agent_no)
                        for agent_no in range(sim.getNumAgents())
                    ]
                )

                # Check end loop
                if (
                    sim.getGlobalTime() > context.scenario.metadata["duration"]
                    or success == sim.getNumAgents()
                ):

                    key = f"sample-{s}"
                    if with_cdr and max_n > 0:  # cdr run
                        data_out["data"].setdefault(key, {})["cdr"] = (
                            positions,
                            actives
                        )

                    if with_nocdr and max_n == 0:  # nocdr run
                        data_out["data"].setdefault(key, {})["nocdr"] = (
                            positions,
                            actives
                        )

                    # Loop outer
                    running = False

            # t1 = time()
            # print(f"DBPS NGVF simulation [DONE] : {(t1-t0)*1000}ms")

    return data_out
