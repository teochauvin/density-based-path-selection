from dataclasses import dataclass
from typing import List, Tuple, Dict, Any
import random
import numpy as np
import math

from ..utils import * 
from .definition import Mission, Scenario




def verbose(scenario:Scenario):
    """ Print the value of scenario """

    string = "\n=====|VERBOSE SCENARIO|=====\n\n"
    for m in scenario.missions: 
        string += f"{m.type} : from {m.start} to {m.goal} at {m.instant};\n" 
    string += "================\n\n"
    string += f"env: {scenario.env_id}\n"
    string += "metadata:\n"  
    for k,v in scenario.metadata.items(): 
        string += f"{str(k)} : {str(v)};\n"

    print(string)




def build_empty_convergent_scenario(
        n_agents:int=10, 
        max_time:float=500.0, 
        agent_types:List[str]=["UAV"], 
        radius:float=50.0, 
        sync:bool=False, 
        seed:int=101) -> Scenario:
    """
    Generates a valid scenario in which agents start at random positions on a circle. \n
    Goal positions are at the opposite side of the circle. \n
    Every agent start following uniform law [0, max_time/2] \n
    To make them all start at the same time sync=True. \n
    Assume the environment is "empty". \n

    Parameter:
    ----------
        n_agents: int
            Number of agents
        max_time: float
            Max duration (s)
        agent_types: str
            Agent vehicle types
        radius: float
            The radius of the circle. 
        sync: bool 
            The synchronous flag. 
        seed:int
            The random seed. 
    """

    random.seed(seed) 

    # Load the environment data 
    filename = "empty" 
    data = import_data(filename)

    missions = []
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"]
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"]
    bounds = (xmin, ymin, xmax, ymax)

    for _ in range(n_agents):
        try:
            angle = random.uniform(0, 2*math.pi)
            start = (radius*math.cos(angle), radius*math.sin(angle))
            goal = (radius*math.cos(angle+math.pi), radius*math.sin(angle+math.pi))

            missions.append(Mission(
                start=start,
                goal=goal,
                instant=random.uniform(0, max_time/2) if not sync else 0.0,
                type=random.choice(agent_types),
            ))
        except RuntimeError as e:
            print(f"Warning: {e}. Trajectoire ignorée.")
            continue

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": len(missions)}
    )

def build_convergent_scenario(
        filename:str, 
        n_agents:int=10, 
        max_time:float = 500.0, 
        agent_types: List[str] = ["UAV"],
        margin:float = 50.0,
        sync:bool = False, 
        seed:int = 101
        ) -> Scenario: 
    """
    Generates a valid scenario where every agent starts at random position around the obstacles. They 
    all have convergent trajectories, aiming the center of the environment. 
    Uniform start time. 

    Parameter:
    ----------
        filename: str
            The environment filename 
        n_agents: int
            Number of agents
        max_time: float
            Max duration (s)
        agent_types: str
            Agent vehicle types
        margin: float
            The margin outside the environment in which agents can start and arrive. 
        sync: bool
            True if all agents should start at the same time. 
        seed: int 
            The random seed. 

    Return:
    -------
        Scenario

    """

    random.seed(seed)

    # Load the environment data 
    data = import_data(filename)

    missions = []
    buildings = data["geometries"]
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"]
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"]
    bounds = (xmin, ymin, xmax, ymax)

    for _ in range(n_agents):
        try:
            start = find_valid_point_outside_buffer(buildings, bounds, margin)
            goal = inverse(start, buildings)

            missions.append(Mission(
                start=start,
                goal=goal,
                instant=random.uniform(0, max_time) if not sync else 0.0,
                type=random.choice(agent_types),
            ))
        except RuntimeError as e:
            print(f"Warning: {e}. Trajectoire ignorée.")
            continue

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": len(missions)}
    )

def build_random_scenario(
        filename: str,  
        n_agents: int = 10,
        max_time: float = 500.0,
        agent_types: List[str] = ["UAV"],
        seed:float = 1509
    ) -> Scenario:
    """
    Generates a valid random scenario over a given environment file. 
    Random start and goal positions on roads. 
    Uniform start time. 

    Parameter:
    ----------
        filename: str
            The environment filename 
        n_agents: int
            Number of agents
        max_time: float
            Max duration (s)
        agent_types: str
            Agent vehicle types

    Return:
    -------
        Scenario
    """

    # Set the random seed 
    random.seed(seed) 

    # Load the environment data 
    data = import_data(filename)

    missions = []
    buildings = data["geometries"]
    roads = data["roads"]
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"] 
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"] 
    bounds = (xmin, ymin, xmax, ymax)

    for _ in range(n_agents):
        try:
            start = find_valid_point(buildings, roads, bounds)
            goal = find_valid_point(buildings, roads, bounds)
            missions.append(Mission(
                start=start,
                goal=goal,
                instant=random.uniform(0, max_time),
                type=random.choice(agent_types),
            ))
        except RuntimeError as e:
            print(f"Warning: {e}. Trajectoire ignorée.")
            continue

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": len(missions)}
    )

def opposite_traffic(
                filename:str,
                flow_entering_duration:int, 
                flow_density:float, 
                deviation_angle_max:float, 
                max_time:float,
                agent_types:List[str]=["UAV"], 
                seed:int=101) -> Scenario: 
    """
    Initialize two opposite flows (left->right and right -> left) missions in which the agents appear at random times (following a Poisson law) 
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
    start_y = np.random.uniform(low = ymin, high= ymax, size=(population_size))
    start_x = np.random.choice([xmin, xmax], size=(population_size))
    start_p = np.stack((start_x, start_y), axis=1)

    end_y = np.random.uniform(low = ymin, high= ymax, size=(population_size))
    end_p = np.stack((-np.sign(start_x)*(buffer_size+100), end_y), axis=1)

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

def cross_traffic(
    filename: str,
    flow_entering_duration: float,
    flow_density: float,
    deviation_angle_max: float,
    max_time: float,
    agent_types: List[str] = ["UAV"],
    seed: int = 101
) -> Scenario:
    """
    Initialize four perpendicular traffic flows (left→right, right→left, bottom→top, top→bottom).
    Agents are spawned randomly (Poisson process) along the borders of a square environment and
    head toward the opposite side, with a small angular deviation if specified.

    Parameters
    ----------
    filename : str
        Environment filename.
    flow_entering_duration : float
        Duration (seconds) during which agents enter the simulation.
    flow_density : float
        Average number of new agents entering per second (Poisson rate λ).
    deviation_angle_max : float
        Maximum angular deviation from the straight direction (in radians).
    max_time : float
        Maximum simulation duration.
    agent_types : list[str]
        Possible agent types to assign randomly.
    seed : int
        Random generator seed.

    Returns
    -------
    Scenario
        The generated scenario containing missions and metadata.
    """

    np.random.seed(seed)
    random.seed(seed)

    # Load environment data
    data = import_data(filename)
    buffer_size = data["buffer_distance"]
    xmin, xmax = -buffer_size, buffer_size
    ymin, ymax = -buffer_size, buffer_size
    bounds = (xmin, ymin, xmax, ymax)

    # Compute random spawn times (Poisson process)
    T = flow_entering_duration
    spawn_times = []
    current_time = 0.0

    while current_time < T:
        delta = np.random.exponential(1.0 / flow_density)
        current_time += delta
        if current_time < T:
            spawn_times.append(current_time)
    spawn_times = np.array(spawn_times)

    population_size = len(spawn_times)
    if population_size == 0:
        raise RuntimeError("No agents generated: decrease 'flow_density' or increase 'flow_entering_duration'.")

    missions = []
    sides = np.random.choice(["left", "right", "bottom", "top"], size=(population_size,)) 
    index = 0

    for i in range(population_size):
        t = spawn_times[index]
        index += 1

        # Define start & goal
        if sides[i] == "left":
            start = np.array([xmin, np.random.uniform(ymin, ymax)])
            goal = np.array([xmax + 100, start[1]])
            base_dir = np.array([1.0, 0.0])
        elif sides[i] == "right":
            start = np.array([xmax, np.random.uniform(ymin, ymax)])
            goal = np.array([xmin - 100, start[1]])
            base_dir = np.array([-1.0, 0.0])
        elif sides[i] == "bottom":
            start = np.array([np.random.uniform(xmin, xmax), ymin])
            goal = np.array([start[0], ymax + 100])
            base_dir = np.array([0.0, 1.0])
        else:  # top
            start = np.array([np.random.uniform(xmin, xmax), ymax])
            goal = np.array([start[0], ymin - 100])
            base_dir = np.array([0.0, -1.0])

        # Apply deviation angle if desired
        if deviation_angle_max > 0:
            angle = np.random.uniform(-deviation_angle_max, deviation_angle_max)
            rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
            dir_vec = rot @ base_dir
            goal = start + dir_vec * (2 * buffer_size + 200)

        missions.append(Mission(
            start=tuple(start),
            goal=tuple(goal),
            instant=t,
            type=random.choice(agent_types)
        ))

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={
            "env_filename": filename,
            "duration": max_time,
            "n_agents": len(missions),
            "pattern": "cross_traffic"
        }
    )

def square_convergent_flow(
                filename:str,
                flow_entering_duration:int, 
                flow_density:float, 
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
    
    # The buffer distance includes the safety margin by construction. These lines removes the safety margins for some reasons. 
    # TODO: remove the safelty margin parameter in the json file (useless)
    # safe_margin = data["safe_margin"]
    # xmin, xmax = -data["buffer_distance"]+safe_margin, data["buffer_distance"]-safe_margin
    # ymin, ymax = -data["buffer_distance"]+safe_margin, data["buffer_distance"]-safe_margin

    xmin, xmax = -data["buffer_distance"], data["buffer_distance"]
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"]

    max_time = max_time
    bounds = (xmin, ymin, xmax, ymax)

    # Compute start times, start and goal positions 
    T = flow_entering_duration     
    spawn_times = []
    current_time = 0.0

    while current_time < T:
        delta = np.random.exponential(1.0 / flow_density)
        current_time += delta
        if current_time < T:
            spawn_times.append(current_time)

    spawn_times = np.array(spawn_times)
    population_size = len(spawn_times)


    # start_radius = np.random.uniform(low = 0.90*buffer_size, high= 0.95*buffer_size, size=(population_size))
    # start_angle = np.random.uniform(low = 0.0, high= 2*np.pi, size=(population_size))  
    # start_p = start_radius[:, np.newaxis]*np.array([np.cos(start_angle), np.sin(start_angle)]).T

    sides = np.random.choice(["left", "right", "bottom", "top"], size=(population_size,)) 
    index = 0

    for i in range(population_size):
        t = spawn_times[index]
        index += 1

        # Define start & goal
        if sides[i] == "left":
            start = np.array([xmin, np.random.uniform(ymin, ymax)])
            goal = -start #np.array([xmax + safe_margin, start[1]])
            base_dir = np.array([1.0, 0.0])
        elif sides[i] == "right":
            start = np.array([xmax, np.random.uniform(ymin, ymax)])
            goal = -start #np.array([xmin - safe_margin, start[1]])
            base_dir = np.array([-1.0, 0.0])
        elif sides[i] == "bottom":
            start = np.array([np.random.uniform(xmin, xmax), ymin])
            goal = -start #np.array([start[0], ymax + safe_margin])
            base_dir = np.array([0.0, 1.0])
        else:  # top
            start = np.array([np.random.uniform(xmin, xmax), ymax])
            goal = -start #np.array([start[0], ymin - safe_margin])
            base_dir = np.array([0.0, -1.0])

        # Apply deviation angle if desired
        # if deviation_angle_max > 0:
        #     angle = np.random.uniform(-deviation_angle_max, deviation_angle_max)
        #     rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        #     dir_vec = rot @ base_dir
        #     goal = start + dir_vec * (2 * buffer_size + 200)

        missions.append(Mission(
            start=tuple(start),
            goal=tuple(goal),
            instant=t,
            type=random.choice(agent_types)
        ))

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": population_size})

def hubs(filename:str,
        n_hubs:int, 
        flow_entering_duration:int, 
        flow_density:float, 
        max_time:float,
        agent_types:List[str]=["UAV"], 
        seed:int=101) -> Scenario: 
    """
    Initialize a scenario in which agents starts either evenely on the environment or in a hub. Agents that
    starts on the environment are targeting hubs (IN) and those who start in hubs are targeting evenly distributed locations (OUT)

    Parameter:
    ----------
    filename: str
        The environment filename 
    n_hubs: int 
        The number of hubs to consider 
    flow_entering_duration:int 
        The start time span 
    flow_density: float 
        The flow density (how many agents start per unit of time) 

    max_time: float 
        The max time simulation 
    agent_types: List[str] 
        The agents vehicle types
    seed: int 
        Random seed 
    """

    np.random.seed(seed)

    # Load the environment data 
    data = import_data(filename)

    missions = []
    buffer_size = data["buffer_distance"]
    safe_margin = data["safe_margin"]
    xmin, xmax = -data["buffer_distance"]+safe_margin, data["buffer_distance"]-safe_margin
    ymin, ymax = -data["buffer_distance"]+safe_margin, data["buffer_distance"]-safe_margin
    nodes:dict = data["roads"]["nodes"] #dict list (2)
    max_time = max_time
    bounds = (xmin, ymin, xmax, ymax)

    # TODO: check if the nodes lie in free space 
    hub_descriptor = [*nodes.values()]
    start_times = [] 
    ids = np.random.choice(np.arange(len(hub_descriptor), dtype=np.int32), size=n_hubs, replace=False)
    
    # Find start times for all hubs 
    for i in range(n_hubs): 

        T = flow_entering_duration     
        current_time = 0.0

        while current_time < T:
            delta = np.random.exponential(1.0 / flow_density)
            current_time += delta
            if current_time < T:
                start_times.append(current_time)

    start_times = np.array(start_times)
    population_size = len(start_times)

    # Find departure and arrival hubs for each agent 
    for i in range(population_size): 
        mission_ids = np.random.choice(ids, size=2, replace=False)
        departure_id, arrival_id = mission_ids[0], mission_ids[1]
        start = hub_descriptor[departure_id]
        goal = hub_descriptor[arrival_id]
        t = start_times[i]

        missions.append(Mission(
            start=tuple(start),
            goal=tuple(goal),
            instant=t,
            type=random.choice(agent_types)
        ))

    return Scenario(
        missions=missions,
        env_id=data.get("env_id", "unknown"),
        metadata={"env_filename": filename, "duration": max_time, "n_agents": population_size})

        