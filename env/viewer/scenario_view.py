from matplotlib import pyplot as plt 

from ..utils import * 
from ..scenario_builder import Scenario

def scenario_view_2d(scenario:Scenario,
            plot_roads:bool=True, 
            margin:float=50.0,
            save:bool=False):
    """ 
    Show a 2D representation of the environment. 
    Using matplotlib. 

    Parameters:
    -----------
    scenario: Scenario
        The scenario object
    margin: float 
        The margin around the osmnx buffer (optional)
    """

    # Associated environment filename (default:empty)
    filename = scenario.metadata.get("env_filename", "empty") 

    # Load data 
    data = import_data(filename) 

    # Parameters (centered on (0,0))
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"] 
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"] 
    default_height = data["height"] 
    name = data["city"] 

    # Init figure 
    plt.figure(figsize=(10,10)) 

    # Plot obstacles 
    for obs, _ in data["geometries"]: 
        plt.fill(obs["x"], obs["y"], "lightgray") 

    # Plot roads
    if plot_roads: 
        for e in data["roads"]["edges"]: 
            id1, id2 = e[0], e[1]
            n1 = data["roads"]["nodes"][str(id1)] 
            n2 = data["roads"]["nodes"][str(id2)] 

            plt.plot([n1[0], n2[0]], [n1[1], n2[1]], "black", alpha=0.5, linewidth=0.5) 

    # Plot nodes 
        for v in data["roads"]["nodes"].values(): 
            plt.scatter(v[0], v[1], alpha=0.5, s=1, color="red")

    # Plot start positions 
    for m in scenario.missions:  
        plt.scatter(m.start[0], m.start[1], color="blue", marker="+")
        plt.scatter(m.goal[0], m.goal[1], color="red", marker="+")
        plt.plot([m.start[0], m.goal[0]], [m.start[1], m.goal[1]], "--", color="black", linewidth=0.5)
    
    plt.xlim((xmin-2*margin, xmax+2*margin)) 
    plt.ylim((ymin-2*margin, ymax+2*margin)) 
    plt.title(f"(2D) Scenario : {name}")

    if save: plt.savefig("debug.png")
    plt.show() 
    
