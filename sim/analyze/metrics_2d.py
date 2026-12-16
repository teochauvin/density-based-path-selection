import pandas as pd 
import numpy as np 

from .compute_2d import * 


def build_metrics(id_mission:int,
                  id_iteration:int,
                  trajectories:np.ndarray,
                  actives:np.ndarray,
                  separation:float,
                  time_step:float,
                  speed:float):
    """ 
    Build simulation metrics for 2d simulations, Each metric is computed for each agent.  

    Parameter:
    ----------
    id_mission: int 
        The id of the simulation (environment x scenario) 
    id_iteration: int 
        The id of the iteration (same simulation but different random seed) 
    trajectories: np.ndarray 
        The (N,T,2) raw data of positions. 
    actives: np.ndarray 
        The (N,T) array of active flags. 
    separation: float
        The distance under which two agents are in conflict. 
    time_step: float 
        The simulation time step used to generate those data. 
    speed: float
        The reference speed 
    """

    # --- Parameters ---
    N_agents, N_time_steps, dim = trajectories.shape
    assert speed > 0.0

    # --- Stucked --- 
    stucked = get_stucked_agents(trajectories, actives)

    # --- Lengths --- 
    lengths = compute_lengths(trajectories) 
    lengths_wo_stuck = compute_lengths_wo_stuck(trajectories, stucked) 

    # --- Times --- 
    times = compute_times(actives, time_step)
    times_wo_stuck = compute_times_wo_stuck(actives, stucked, time_step) 

    # --- LoS --- 
    n_los = compute_los_safe(trajectories, actives, separation)
    n_los_wo_stuck = compute_los_wo_stuck(trajectories, actives, stucked, separation) 

    # --- Min separation distances --- 
    min_distances = compute_min_distances(trajectories, actives) 

    # --- Direct lengths (automatically without stucked agents) --- 
    direct_lengths = compute_direct_length(trajectories, stucked)
    direct_times = direct_lengths/speed 

    # --- Ratios (automatically without stucked agents) --- 
    ratio_lengths = lengths/direct_lengths
    ratio_times = times/direct_times 

    # --- Dataframe --- 
    # Compile agent-wise metrics
    df = pd.DataFrame({
        "agent_id": np.arange(N_agents),
        "mission": id_mission,
        "iteration": id_iteration,
        "lengths": lengths,
        "normalized_lengths": ratio_lengths,
        "lengths_wo_stuck": lengths_wo_stuck, 
        "times": times,
        "normalized_times": ratio_times,
        "times_wo_stuck": times_wo_stuck, 
        "stuck": stucked[:, -1],
        "n_los": n_los,
        "n_los_wo_stuck": n_los_wo_stuck,
        "min_los_dist": min_distances
    })

    return df 

def build_metrics_2(id_mission:int,
                  id_iteration:int,
                  repeat:int,
                  trajectories_no_cdr:np.ndarray, 
                  trajectories:np.ndarray,
                  actives_no_cdr:np.ndarray, 
                  actives:np.ndarray,
                  infeasibles:np.ndarray, 
                  separation:float,
                  time_step:float,
                  speed:float,
                  time_horizon:float,
                  time_horizon_obs:float,
                  flow_density:float):
    """
    Build following metrics (designed for ORCA based algorithms): 
    - normalized_lengths
    - normalized_LoS
    - normalized_LoS_Severity 
    - throughput 
    - ratio_empty 

    Parameter:
    ----------
    id_mission: int 
        The id of the mission. 
    id_iteration: int 
        The id of the iteration. 
    repeat:int 
        The repeat number (useful to evaluate sampling) 
    trajectories_no_cdr: np.ndarray
        The trajectories in case no CDR is applied (straight lines at max velocity). 
    trajectories: np.ndarray 
        The trajectories with cdr. 
    actives_no_cdr: np.ndarray
        The array of active agents at each time step. 
    actives: np.ndarray 
        The array of active agents at each time step. 
    infeasibles: np.ndarray 
        The number of infeasible problems over the total number of problems. 
    separation: float 
        The minimal distance between each agent in order to avoid conflict. 
    time_step: float 
        The time step used to generate the simulation. 
    speed: float 
        The reference speed used.
    time_horizon: float 
        The time horizon of ORCA between agents. 
    time_horizon_obs: float 
        The time horizon of ORCA between agents and obstacles. 
    flow_density: float | None
        The flow density of the simulation (number of agents per unit of time entering the simulation area)
        None means the simulation does not rely on flows of agents. 

    Return:
    -------
    A dataframe that contains all computed metrics. 
    """

    # --- Parameters ---
    N_agents, N_time_steps, dim = trajectories.shape
    _, N_time_steps_noCDR, _ = trajectories_no_cdr.shape 
    assert speed > 0.0

    # --- Stucked --- 
    stucked = get_stucked_agents(trajectories, actives)
    mask = ~stucked[:,-1]

    # --- Lengths --- 
    lengths = compute_lengths(trajectories) 
    lengths_no_cdr = compute_lengths(trajectories_no_cdr)

    # --- LoS --- (aggregated over time : T)
    n_los = count_los_per_timestep(trajectories, actives, separation)
    n_los_no_cdr = count_los_per_timestep(trajectories_no_cdr, actives_no_cdr, separation)

    # --- Min separation distances --- 
    min_distances_cdr = compute_min_distances(trajectories, actives) 
    min_distances_no_cdr = compute_min_distances(trajectories_no_cdr, actives_no_cdr) 

    # --- Compute normalized metrics --- 
    normalized_length = np.sum(lengths[mask])/np.sum(lengths_no_cdr[mask])
    normalized_LoS = np.sum(n_los)/np.sum(n_los_no_cdr) 
    normalized_LoS_Severity_cdr = np.clip(1 - (np.min(min_distances_cdr)/separation), 0, 1) 
    normalized_LoS_Severity_no_cdr = np.clip(1 - (np.min(min_distances_no_cdr)/separation), 0, 1) 
    throughput = 1-(np.sum(stucked[:,-1])/N_agents)
    ratio_empty = np.sum(infeasibles[:,0])/np.sum(infeasibles[:,1])

    # --- Dataframe --- 
    # Compile agent-wise metrics
    df = pd.DataFrame({
        "mission": id_mission,
        "iteration": id_iteration,
        "repeat":repeat, 
        "time_horizon":time_horizon, 
        "time_horizon_obs":time_horizon_obs,
        "flow_density": flow_density, 
        "time_step": time_step,
        "separation": separation,
        "normalized_length": normalized_length,
        "normalized_LoS": normalized_LoS,
        "normalized_LoS_Severity_cdr": normalized_LoS_Severity_cdr, 
        "normalized_LoS_Severity_no_cdr": normalized_LoS_Severity_no_cdr,
        "throughput": throughput,
        "ratio_empty": ratio_empty
    }, index=[0])

    return df 

