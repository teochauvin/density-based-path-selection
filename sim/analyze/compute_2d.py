# --- Available functions ---
# compute_lengths
# compute_times
# get_stucked_agents
# compute_pairwise_distance
# compute_los
# compute_lengths_wo_stuck
# compute_times_wo_stuck
# compute_los_wo_stuck
# compute_min_distances

import numpy as np 

def compute_lengths(trajectories:np.ndarray) -> np.ndarray:
    """
    Returns a (N,) array of trajectory lengths. 

    Parameter:
    ----------
    trajectories: np.ndarray 
        The (N,T,2) trajectory array (preprocessed) 
    """

    lengths = np.linalg.norm(np.diff(trajectories, axis=1), axis=-1).sum(axis=-1)
    return lengths 

def compute_times(actives:np.ndarray, time_step:float) -> np.ndarray:
    """ 
    Returns a (N,) array of travel times. 

    Parameter:
    ----------
    actives: np.ndarray 
        The (T,N) array of active agents through time. 
    time_step: float
        The time step value 
    """

    N,T = actives.shape 
    times = np.full((N,), 0.0)
    for t in range(T): 
        times += np.where(actives[:,t] == 1, 1, 0) * time_step
    return times

def get_stucked_agents(trajectories:np.ndarray, actives:np.ndarray, tol:float=1e-3) -> np.ndarray:
    """
    Returns the (N,T) boolean array of stucked agents. 
    Stucked agents are agents that were not able to reach their target destination 
    while not moving. 

    Parameter:
    ----------
    trajectories: np.ndarray 
        The (N,T,2) trajectory array (preprocessed) 
    actives: np.ndarray
        The (T,N) array of active agents through time. 
    tol: float
        The minimum distance to travel during a time step to be considered as a moving entity. 
    """

    not_moving = np.linalg.norm(np.diff(trajectories, prepend=trajectories[:, 0:1, :], axis=1), axis=-1) < tol
    stuck = not_moving & actives  # (N,T)

    return stuck 

def compute_pairwise_distance(trajectories:np.ndarray) -> np.ndarray: 
    """
    Returns the pairwise distance between all agents as an (N,N,T) array. \n

    Parameter:
    ----------
    trajectories: np.ndarray 
        The (N,T,2) trajectory array (preprocessed) 
    """

    pos1 = trajectories[:, np.newaxis, :, :]
    pos2 = trajectories[np.newaxis, :, :, :]
    pairwise_distances = np.linalg.norm(pos1 - pos2, axis=-1)  # (N,N,T)

    return pairwise_distances

def compute_los_safe(trajectories: np.ndarray, actives: np.ndarray, separation: float) -> np.ndarray:
    """
    Memory-efficient LoS computation.
    
    trajectories: (N, T, 2)
    actives: (T, N)
    separation: float
    """
    N, T = actives.shape
    n_los = np.zeros(N, dtype=int)
    
    # Track previous timestep contacts
    prev_close = np.zeros((N, N), dtype=bool)
    
    for t in range(T):
        active_agents = actives[:, t]  # shape (N,)
        idx_active = np.where(active_agents)[0]
        
        # Only compute distances for active agents
        pos = trajectories[idx_active, t, :]  # (n_active, 2)
        n_active = len(idx_active)
        
        if n_active == 0:
            continue
        
        # Pairwise distances for active agents only at timestep t
        diff = pos[:, None, :] - pos[None, :, :]  # (n_active, n_active, 2)
        dist = np.linalg.norm(diff, axis=-1)
        
        # Close contacts
        close = dist < separation
        np.fill_diagonal(close, False)  # ignore self
        
        # Compare with previous timestep to detect new LoS
        for i_local, i_global in enumerate(idx_active):
            for j_local, j_global in enumerate(idx_active):
                if i_local >= j_local:  # only count each pair once
                    continue
                if close[i_local, j_local] and not prev_close[i_global, j_global]:
                    n_los[i_global] += 1
                    n_los[j_global] += 1  # symmetric

        # Update previous timestep matrix
        prev_close.fill(False)
        for ii, ig in enumerate(idx_active):
            for jj, jg in enumerate(idx_active):
                if ii >= jj:
                    continue
                if close[ii, jj]:
                    prev_close[ig, jg] = True
                    prev_close[jg, ig] = True
    
    return n_los

def count_los_per_timestep(trajectories: np.ndarray, actives: np.ndarray, separation: float) -> np.ndarray:
    """
    Count the number of agents involved in at least one loss of separation at each timestep.

    trajectories: (N, T, 2)
    actives: (N, T) boolean array
    separation: float
    returns: (T,) integer array
    """
    N, T = actives.shape
    counts = np.zeros(T, dtype=int)
    sep2 = separation ** 2

    for t in range(T):
        active_agents = actives[:, t]
        idx_active = np.where(active_agents)[0]
        pos = trajectories[idx_active, t, :]
        n_active = len(idx_active)
        if n_active < 2:
            counts[t] = 0
            continue

        diff = pos[:, None, :] - pos[None, :, :]
        dist2 = np.sum(diff**2, axis=-1)
        np.fill_diagonal(dist2, np.inf)  # ignore self

        close = dist2 < sep2
        # Count rows that have at least one True
        counts[t] = np.sum(np.any(close, axis=1))

    return counts

def los_per_timestep(trajectories: np.ndarray, actives: np.ndarray, separation: float) -> np.ndarray:
    """
    Evaluate the number of agents involved in at least one loss of separation at each timestep.

    trajectories: (N, T, 2)
    actives: (N, T) boolean array
    separation: float
    returns: (T,3) float array
    """

    N, T = actives.shape
    res = np.zeros((T,5), dtype=float)
    sep = np.sqrt(separation ** 2) 

    for t in range(T):
        active_agents = actives[:, t]
        idx_active = np.where(active_agents)[0]
        pos = trajectories[idx_active, t, :]
        n_active = len(idx_active)
        if n_active < 2:
            res[t] = 0
            continue

        diff = pos[:, None, :] - pos[None, :, :]
        dist = np.sqrt(np.sum(diff**2, axis=-1)) 
        np.fill_diagonal(dist, np.inf)  # ignore self

        close = dist < sep
        mean = np.mean(np.where(close, 1-dist/separation, 0.0)) 
        std = np.std(np.where(close, 1-dist/separation, 0.0)) 
        maxi = np.max(np.where(close, 1-dist/separation, 0.0))
        counts = np.sum(np.any(close, axis=1))
        sums = np.sum(np.where(close, separation-dist, 0)) 
        res[t] = (counts, mean, std, maxi, sums)

    return res


def compute_lengths_wo_stuck(trajectories:np.ndarray, stucked:np.ndarray) -> np.ndarray:
    """
    Returns a (N,) array of trajectory lengths. 

    Parameter:
    ----------
    trajectories: np.ndarray 
        The (N,T,2) trajectory array (preprocessed) 
    stucked: np.ndarray 
        The (N,T) array of stucked agents 
    """

    lengths = compute_lengths(trajectories) 
    stuck_final_time_step = stucked[:, -1]
    lengths_wo_stuck = np.where(~stuck_final_time_step, lengths, np.nan) 
    
    # ratio_length_wo_stuck = lengths_wo_stuck/min_lengths

    return lengths_wo_stuck

def compute_times_wo_stuck(actives:np.ndarray, stucked:np.ndarray, time_step:float) -> np.ndarray:
    """
    Returns a (N,) array of trajectory times without the influence of stucked agents. 

    Parameter:
    ----------
    actives: np.ndarray 
        The (N,T) active array (preprocessed) 
    stucked: np.ndarray 
        The (N,T) array of stucked agents 
    time_step: float
        The simulation time step. 
    """

    times = compute_times(actives, time_step)
    stuck_final_time_step = stucked[:, -1]
    times_wo_stuck = np.where(~stuck_final_time_step, times, np.nan) 
    
    # ratio_time_wo_stuck = times_wo_stuck/min_times

    return times_wo_stuck 

def compute_los_wo_stuck(trajectories:np.ndarray, actives:np.ndarray, stucked:np.ndarray, separation:float) -> np.ndarray: 
    """
    Returns a (N,) array of trajectory los without the influence of stucked agents. 

    Parameter:
    ----------
    trajectories: np.ndarray 
        The (N,T,2) trajectory array (preprocessed) 
    actives: np.ndarray 
        The (T,N) array of active agents through time.
    stucked: np.ndarray 
        The (N,T) array of stucked agents 
    separation: float 
        The separation under which two agents are in a conflict situation. 
    """

    N,T = actives.shape 

    pairwise_distances = compute_pairwise_distance(trajectories)

    invalid_pair_mask = stucked[:, None, 1:] | stucked[None, :, 1:]  # (N, N, T-1)
    invalid_pair_mask = np.transpose(invalid_pair_mask, (2, 0, 1))  # (T-1, N, N)
    close_contacts = (pairwise_distances - separation < -1.0)  # (N, N, T)
    close_contacts = np.transpose(close_contacts, (2, 0, 1))  # (T, N, N)
    itself = np.eye(N, dtype=bool)[None, :, :]  # (1, N, N)
    active_mask = actives.T[:, None, :] & actives.T[:, :, None]  # (T, N, N)

    close_contacts_no_diag = close_contacts & ~itself & active_mask
    close_contacts_no_diag[0] = False

    starts = (close_contacts_no_diag[1:] == True) & (close_contacts_no_diag[:-1] == False)  # (T-1, N, N)
    starts = starts & ~invalid_pair_mask  # (T-1, N, N)
    count = np.sum(starts, axis=0)  # (N, N)
    n_los_wo_stuck = np.sum(count, axis=0)  # (N,) 

    return n_los_wo_stuck

def compute_min_distances(trajectories: np.ndarray, actives: np.ndarray) -> np.ndarray: 
    """ 
    Compute minimum pairwise distance reached by each agent 
    over the entire trajectory, considering only active timesteps.

    Parameters
    ----------
    trajectories : np.ndarray
        The (N,T,2) trajectory array (preprocessed). 
    actives : np.ndarray 
        The (N,T) boolean array of active agents. 

    Returns
    -------
    np.ndarray
        Array of shape (N,) containing the minimum distance 
        observed for each agent (inf if the agent was never 
        simultaneously active with another). 
    """
    N, T = actives.shape
    
    # Initialize with infinities
    min_distances = np.ones(N, dtype=float) * np.inf
    
    for t in range(T):
        idx_active = np.where(actives[:, t])[0]
        n_active = len(idx_active)
        
        if n_active <= 1:
            continue
        
        pos = trajectories[idx_active, t, :]  # (n_active, 2)
        
        # Compute pairwise distances
        diff = pos[:, None, :] - pos[None, :, :]  # (n_active, n_active, 2)
        dist = np.linalg.norm(diff, axis=-1)  # (n_active, n_active)
        
        # Mask out self-distances
        np.fill_diagonal(dist, np.inf)
        
        # Get the minimum distance for each active agent at this timestep
        min_t = np.min(dist, axis=1)  # (n_active,)
        
        # Update global minima
        min_distances[idx_active] = np.minimum(min_distances[idx_active], min_t)
    
    return min_distances

def compute_direct_length(trajectories:np.ndarray, stucked:np.ndarray):
    """
    Returns the direct flight lengths for each non stucked agents. 

    Parameter:
    ---------
    trajectories: np.ndarray
        The (N,T,2) trajectory array (preprocessed). 
    stucked: np.ndarray 
        The (N,T) array of stucked agents 
    """

    stuck_final_time_step = stucked[:, -1]
    direct_lengths = np.linalg.norm(trajectories[:, 0] - trajectories[:, -1], axis=1)  
    direct_lengths_wo_stuck = np.where(~stuck_final_time_step, direct_lengths, np.nan) 

    return direct_lengths_wo_stuck






