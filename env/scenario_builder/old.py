import numpy as np 
import random 
import math 

from typing import List 

from env import * 
from .definition import Mission, Scenario

def circular_flow(
                filename:str,
                flow_entering_duration:int, 
                flow_density:float, 
                deviation_angle_max:float, 
                max_time:float,
                agent_types:List[str]=["UAV"], 
                seed:int=101) -> Scenario: 
    """
    Initialize a convergent circular flow mission in which the agents appear at random times (following a Poisson law) 
    around a virtual circle. The environment is the empty environment. 

    Parameter:
    ----------
    filename: str
        The environment filename. 
    flow_entering_duration: float
        The duration in which agents are entering the simulation. 
    flow_density: float
        The poisson law parameter (number of agent that are added to the simulation each second) 
    deviation_angle_max: float 
        The deviation angle from the rayon. 
    max_time:float
        The maxximum simulation duration. 
    non_cooperative_ratio: float 
        The proportion of agent that will not deconflict 
    seed: int
        The random generator seed 
    
    Return:
    -------
    A scenario: Scenario
    """

    np.random.seed(seed)

    # Load the environment data 
    data = import_data(filename)

    missions = []
    buffer_size = data["buffer_distance"]
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"]
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"]
    max_time = max_time
    bounds = (xmin, ymin, xmax, ymax)

    # Compute start times, start and goal positions 
    T = flow_entering_duration     
    t = []
    current_time = 0.0

    while current_time < T:
        delta = np.random.exponential(1.0 / flow_density)
        current_time += delta
        if current_time < T:
            t.append(current_time)

    t = np.array(t)
    population_size = len(t)
    start_radius = np.random.uniform(low = 0.90*buffer_size, high= 0.95*buffer_size, size=(population_size))
    start_angle = np.random.uniform(low = 0.0, high= 2*np.pi, size=(population_size))  
    start_p = start_radius[:, np.newaxis]*np.array([np.cos(start_angle), np.sin(start_angle)]).T

    deviations = np.random.uniform(low=-2*deviation_angle_max, high=2*deviation_angle_max, size=(population_size)) 
    end_angle = start_angle - np.pi + deviations
    end_p = start_radius[:, np.newaxis]*np.array([np.cos(end_angle), np.sin(end_angle)]).T

    # Build missions and scenario 
    missions = []
    for i in range(population_size):
        try:
            start = (start_p[i,0], start_p[i,1])
            goal = (end_p[i,0], end_p[i,1]) 

            missions.append(Mission(
                start=start,
                goal=goal,
                # instant=random.uniform(0, max_time),
                instant=t[i], 
                type=random.choice(agent_types),
            ))
        except RuntimeError as e:
            print(f"Warning: {e}. Trajectoire ignorée.")
            continue

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": population_size})

        

        
