
from .voronoi.voronoi import Extended_voronoi
from ..curves.dubins_like import Dubins_Like_Curves

import numpy as np 
import math 
from matplotlib import pyplot as plt 
import time 

def compute_lengths(paths) -> np.ndarray:
    """ Compute all paths lengths. """ 

    lengths = []

    for path in paths: 

        # None case 
        if np.any([x is None for x in path]): 
            lengths.append(1e16) #1e16 is a big M to avoid using this path value during optimisation process
            continue 
        
        # Normal path case 
        l = 0 
        for p in range(len(path)-1): 
            # l += np.linalg.norm(path[p]-path[p+1])
            l += math.sqrt((path[p][0] - path[p+1][0])**2 + (path[p][1] - path[p+1][1])**2)
        lengths.append(np.round(l,5)) 

    return np.asarray(lengths)

def build_intervals_data(sequences:dict) -> dict:
    """
    Build the data required for timelines computations. 

    Parameter:
    ----------
    sequences: dict 
        The sequences are the mapping id_agent -> the list of k paths crossed regions and intersection points. 

    Return:
    -------
    dict 
    """

    data = {}

    # for each agent i 
    for i, seq in sequences.items(): 

        # For each path k 
        for k in range(len(seq)): 

            # Get sequence stored data 
            (region_path, routing_points) = seq[k] 

            tmp_ik = {}
            distance = 0

            # For each segment in the path 
            for l in range(len(routing_points)): 
                path_segment = np.asarray(routing_points[l])

                # For each intersection point in the segment 
                for m in range(len(path_segment)-1): 

                    # Add the distance 
                    d = distance + np.linalg.norm(path_segment[m]-path_segment[m+1])

                    # Make sure there is only one interval for (agent i, path k) 
                    if region_path[l][m] in tmp_ik.keys(): 
                        _,_,d1,_ = tmp_ik[region_path[l][m]] 
                        tmp_ik[region_path[l][m]] = (i, k, d1, d) 
                    else: 
                        tmp_ik[region_path[l][m]] = (i, k, distance, d)

                    distance = d  

            # Add to data dict 
            for r, v in tmp_ik.items(): 
                data.setdefault(r, []).append(v)

    return data 

### REWRITE INTERVAL / TIMELINES 
# A timeline is :
# mappin {region -> (tl, agent)}
# tl is a list of events 
# An event is (distance, agent_id (i), path_id (k), angle (?), 1/-1) 1 : event_on, -1 : event_off 
# Sort tls on expected traveled distances 

def build_timelines_from_dublin_curves(voronoi:Extended_voronoi, 
                                        functions:dict, 
                                        start_times:np.ndarray, 
                                        sim_time:float, 
                                        nominal_velocity:float,
                                        dl:float,
                                        uncertainty:float=4.0):
    """
    Build timelines (time interval of presence) for a set of Dubins Like curves representing paths over an extended voronoi diagram. 
    A timeline is : mappin {region -> (tl, agent)}
    An event is (distance, agent_id (i), path_id (k), angle (?), 1/-1) 1 : event_on, -1 : event_off \n
    
    voronoi: The voronoi graph \n
    functions: the curves (dubins like) \n
    start_times: starting times of each agent \n
    sim_time: the actual simulation time \n
    nominal_velocity: the nominal velocity used to estimate traveld distance through time \n
    dl: the sampling granularity
    uncertainty: the uncertainety time span
    """

    t0 = time.time()

    timelines = {}
    events = {}

    # --- Locate trajectory points to find presence intervals --- 
    for (agent_id, path_id), curve in functions.items(): 
        
        curve:Dubins_Like_Curves = curve    
        length = curve.total_lengths
        n_samples = int(length//dl)

        # Samples the curve  
        samples = curve.sample(n_samples) 

        # Distance offset at the begining of the simulation 
        distance_offset = np.maximum(start_times[agent_id] - sim_time, 0) / nominal_velocity

        # Locate points, filtering None (points outside all cells)
        raw_locations = [voronoi.locate(point) for point in samples]
        regions = np.array([r if r is not None else -1 for r in raw_locations], dtype=int)

        # Compute changes in the integer sequence
        indices = np.where(np.diff(regions) != 0)[0] + 1
        distances = indices*dl/nominal_velocity
        values = regions[indices]

        # The events
        # events is a mapping {region -> list of in/out events on this region}
        # distances[i] is in seconds (indices*dl/velocity). uncertainty is also in seconds.
        # Do NOT multiply uncertainty by velocity — that would subtract meters from seconds.
        for i in range(len(distances)-1):
            event_on = (distances[i] + distance_offset - uncertainty, agent_id, path_id, 0.0, 1)
            event_off = (distances[i+1] + distance_offset + uncertainty, agent_id, path_id, 0.0, -1)
            events.setdefault(values[i], []).append(event_on)
            events.setdefault(values[i], []).append(event_off)

    
    # --- For all regions, extract agents and sort events ---
    for region, event_list in events.items():

        agents = []
        # Use a counter to handle duplicate (agent, path) pairs robustly
        # without relying on float equality for the angle field
        active: dict[tuple, int] = {}

        event_list.sort(key=lambda x: x[0])

        for event in event_list:
            _, id_agent, k, angle, status = event
            key = (id_agent, k, angle)
            if status == 1:
                active[key] = active.get(key, 0) + 1
            else:
                count = active.get(key, 0)
                if count > 1:
                    active[key] = count - 1
                else:
                    active.pop(key, None)
            agents.append(list(active.keys()))

        timelines[region] = (event_list, agents)

    t1 = time.time()
    print(f"Timelines computed [OK] -> {(t1-t0)*1000}ms")

    return timelines

def build_timelines_from_trajectories(voronoi:Extended_voronoi, 
                                    all_paths:dict, 
                                    paths_ids:list,
                                    start_times:np.ndarray, 
                                    sim_time:float, 
                                    nominal_velocity:float,
                                    dl:float):
    """
    Build timelines (time interval of presence) for a set of observed trajectories representing paths over an extended voronoi diagram. 
    A timeline is : mappin {region -> (tl, agent)}
    An event is (distance, agent_id (i), path_id (k), angle (?), 1/-1) 1 : event_on, -1 : event_off \n
    
    voronoi: The voronoi graph \n
    all_paths: all the agent paths \n
    paths_ids: selected paths \n 
    start_times: starting times of each agent \n
    sim_time: the actual simulation time \n
    nominal_velocity: the nominal velocity used to estimate traveld distance through time \n
    dl: the sampling granularity
    """

    timelines = {}
    events = {}

    # --- Locate trajectory points to find presence intervals --- 
    for agent_id, value in all_paths.items(): 
        
        # Get the actual trajectory 
        path_id = paths_ids[agent_id]
        trajectory = value[path_id][0]  

        # Distance offset at the begining of the simulation
        distance_offset = np.maximum(start_times[agent_id] - sim_time, 0) / nominal_velocity

        # Locate points, filtering None (points outside all cells)
        raw_locations = [voronoi.locate(point) for point in trajectory]
        regions = np.array([r if r is not None else -1 for r in raw_locations], dtype=int)

        # Compute changes in the integer sequence
        indices = np.where(np.diff(regions) != 0)[0] + 1
        distances = indices*dl/nominal_velocity
        values = regions[indices]

        # The events 
        # events is a mapping {region -> list of in/out events on this region} 
        for i in range(len(distances)-1): 
            event_on = (distances[i] + distance_offset, agent_id, path_id, 0.0, 1) 
            event_off = (distances[i+1] + distance_offset, agent_id, path_id, 0.0, -1) 
            events.setdefault(values[i], []).append(event_on) 
            events.setdefault(values[i], []).append(event_off) 

    
    # --- For all regions, extract agents and sort events ---
    for region, event_list in events.items():

        agents = []
        active: dict[tuple, int] = {}

        event_list.sort(key=lambda x: x[0])

        for event in event_list:
            _, id_agent, k, angle, status = event
            key = (id_agent, k, angle)
            if status == 1:
                active[key] = active.get(key, 0) + 1
            else:
                count = active.get(key, 0)
                if count > 1:
                    active[key] = count - 1
                else:
                    active.pop(key, None)
            agents.append(list(active.keys()))

        timelines[region] = (event_list, agents)

    return timelines

def timelines_query(timelines:dict, 
                    region_id:int,
                    agent_id:int,
                    path_id:int,
                    status:int):
    """
    Search for a given event inside a timeline. 
    """

    try: 
        events, agents = timelines[region_id]

        for c, event in enumerate(events): 
            d, i, k, angle, s = event 
            if i == agent_id and path_id == k and s == status: 
                return d, agents[c]
    except: 
        return None 
      

      




        