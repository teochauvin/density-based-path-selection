import numpy as np 
from typing import List, Tuple

def preprocess_positions(positions:List) -> np.ndarray: 
    """
    Build a (N,T,2) array that contains all positions during time.
    """

    trajectories = np.asarray(positions)
    trajectories = trajectories.transpose((1,0,2))
    
    return trajectories 

def preprocess_levels(levels:List) -> np.ndarray:
    """
    Build a (N,T) array that contains all positions during time.
    """

    lvl = np.asarray(levels)
    return lvl 

def preprocess_actives(actives:List):
    """
    Build a (N,T) boolean array that contains active agents at each time step.
    """

    actives = np.asarray(actives) 
    actives = actives.transpose((1,0))
    
    return actives

def preprocess_infeasible_ratios(infeasible_ratios:List): 
    """
    Build a (N,2) array that contains the infeasible ratios of each agent. 
    """

    if len(infeasible_ratios) > 0:
        return np.array(infeasible_ratios)
    else:
        return None
