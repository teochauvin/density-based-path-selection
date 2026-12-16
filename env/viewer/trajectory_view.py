import matplotlib.pyplot as plt 
from typing import Tuple, List 

from ..utils import * 
from env import Scenario

import numpy as np 
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Circle


def path_view_2d(filename:str,
                scenario:Scenario, 
                path:List[List[Tuple[float, float]]], 
                margin:float=50.0,
                bounds:tuple[float, float, float, float]=None,
                roads:bool = True):
    """
    Show a 2D representation of the environment and the paths. 
    Using matplotlib. 

    Parameters:
    -----------
    filename: str
        The json file with environment data. 
    path: list[tuple[float, float]] 
        The 2d trajectories of each agent 
    margin: float 
        The margin around the osmnx buffer (optional)
    """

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
    if roads: 
        for e in data["roads"]["edges"]: 
            id1, id2 = e[0], e[1]
            n1 = data["roads"]["nodes"][str(id1)] 
            n2 = data["roads"]["nodes"][str(id2)] 

            plt.plot([n1[0], n2[0]], [n1[1], n2[1]], "black") 

        # Plot nodes 
        for v in data["roads"]["nodes"].values(): 
            plt.scatter(v[0], v[1], color="red")

    # Preprocess trajectories 
    for p in path: 
        traj = np.asarray(p) 
        plt.plot(traj[:,0], traj[:,1], color="blue") 

    for m in scenario.missions:  
        plt.scatter(m.start[0], m.start[1], color="blue", marker="+")
        plt.scatter(m.goal[0], m.goal[1], color="red", marker="+")

    if filename == "empty": 
        plt.xlim((np.min(path[:,:,0]), np.max(path[:,:,0])))
        plt.ylim((np.min(path[:,:,1]), np.max(path[:,:,1])))
    elif bounds: 
        plt.xlim((bounds[0], bounds[2])) 
        plt.ylim((bounds[1], bounds[3])) 
    else: 
        plt.xlim((xmin-margin, xmax+margin)) 
        plt.ylim((ymin-margin, ymax+margin)) 
    plt.title(f"(2D) Environment : {name}")
    plt.show() 






def traj_view_2d(filename:str,
                scenario:Scenario, 
                trajectories:List[List[Tuple[float, float]]], 
                margin:float=50.0,
                bounds:tuple[float, float, float, float]=None,
                title:str = "", 
                roads:bool = True):
    """ 
    Show a 2D representation of the environment and the . 
    Using matplotlib. 

    Parameters:
    -----------
    filename: str
        The json file with environment data. 
    trajectories: list[tuple[float, float]] 
        The 2d trajectories of each agent 
    margin: float 
        The margin around the osmnx buffer (optional)
    """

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
    if roads: 
        for e in data["roads"]["edges"]: 
            id1, id2 = e[0], e[1]
            n1 = data["roads"]["nodes"][str(id1)] 
            n2 = data["roads"]["nodes"][str(id2)] 

            plt.plot([n1[0], n2[0]], [n1[1], n2[1]], "black") 

        # Plot nodes 
        for v in data["roads"]["nodes"].values(): 
            plt.scatter(v[0], v[1], color="red")

    # Preprocess trajectories 
    t = np.asarray(trajectories)
    n = scenario.metadata["n_agents"]
    for i in range(n):
        plt.plot(t[:, i, 0], t[:,i, 1], color="blue") 

    for m in scenario.missions:  
        plt.scatter(m.start[0], m.start[1], color="blue", marker="+")
        plt.scatter(m.goal[0], m.goal[1], color="red", marker="+")

    if bounds: 
        plt.xlim((bounds[0], bounds[2])) 
        plt.ylim((bounds[1], bounds[3])) 
    else: 
        plt.xlim((xmin-margin, xmax+margin)) 
        plt.ylim((ymin-margin, ymax+margin)) 
    plt.title(f"(2D) Environment : {name} - {title}")
    plt.show() 
    



import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D
from typing import List, Tuple

def traj_view_3d(filename: str,
                 scenario: 'Scenario', 
                 trajectories: List[List[Tuple[float, float]]], 
                 levels: List[List[int]],
                 margin: float = 50.0,
                 bounds: tuple[float, float, float, float] = None,
                 title: str = "", 
                 roads: bool = True):
    """ 
    Affiche une représentation 3D de l'environnement et des trajectoires.
    L'axe Z représente les niveaux (levels) multipliés par la hauteur de couche.
    """

    # 1. Chargement et configuration des données
    data = import_data(filename) 
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"] 
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"] 
    layer_height = data.get("layer_height", 10.0) # Hauteur entre deux niveaux
    name = data.get("city", "Unknown") 

    fig = plt.figure(figsize=(12, 10))
    ax = fig.add_subplot(111, projection='3d')

    # 2. Dessiner les obstacles (en 3D)
    # On dessine les polygones au sol (z=0) ou extrudés si nécessaire
    for obs, _ in data["geometries"]: 
        # Pour une vraie 3D, on peut dessiner le polygone à z=0
        ax.add_collection3d(plt.fill(obs["x"], obs["y"], color="lightgray", alpha=0.5)[0], zs=0)

    # 3. Dessiner les routes (au niveau du sol z=0)
    if roads: 
        for e in data["roads"]["edges"]: 
            n1 = data["roads"]["nodes"][str(e[0])] 
            n2 = data["roads"]["nodes"][str(e[1])] 
            ax.plot([n1[0], n2[0]], [n1[1], n2[1]], [0, 0], color="black", linewidth=0.5, alpha=0.7) 

    # 4. Traitement des trajectoires (X, Y, Z)
    # trajectories[step][agent] -> (x, y)
    # levels[step][agent] -> int
    t_np = np.asarray(trajectories) # Shape: (steps, n_agents, 2)
    l_np = np.asarray(levels)       # Shape: (steps, n_agents)
    
    n_agents = scenario.metadata["n_agents"]
    
    for i in range(n_agents):
        x = t_np[:, i, 0]
        y = t_np[:, i, 1]
        z = l_np[:, i] * layer_height  # Conversion niveau -> altitude réelle
        
        # Tracer la ligne de trajectoire
        line = ax.plot(x, y, z, label=f'Agent {i}', linewidth=2)
        color = line[0].get_color()

        # Marquer le point de départ et d'arrivée en 3D
        ax.scatter(x[0], y[0], z[0], color=color, marker='o', s=20)
        ax.scatter(x[-1], y[-1], z[-1], color='red', marker='x', s=30)

    # 5. Missions (Start/Goal)
    for m in scenario.missions:
        # On suppose que les missions commencent au niveau défini ou au sol
        start_z = m.start_level * layer_height if hasattr(m, 'start_level') else 0
        goal_z = m.goal_level * layer_height if hasattr(m, 'goal_level') else 0
        
        ax.scatter(m.start[0], m.start[1], start_z, color="blue", marker="+", s=100, label="Start")
        ax.scatter(m.goal[0], m.goal[1], goal_z, color="red", marker="+", s=100, label="Goal")

    # 6. Paramétrage des axes et limites
    if bounds: 
        ax.set_xlim(bounds[0], bounds[2])
        ax.set_ylim(bounds[1], bounds[3])
    else: 
        ax.set_xlim(xmin - margin, xmax + margin)
        ax.set_ylim(ymin - margin, ymax + margin)
    
    # Ajuster l'échelle Z pour qu'on voit bien les changements de niveau
    max_level = np.max(l_np) if l_np.size > 0 else 1
    ax.set_zlim(0, (max_level + 1) * layer_height)

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Altitude / Levels')
    
    plt.title(f"3D Environment: {name}\n{title}")
    
    # Optionnel : enlever les doublons de la légende
    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles))
    # ax.legend(by_label.values(), by_label.keys(), loc='upper left')

    plt.show()



def animate_trajectories_2d(filename:str, 
                            trajectories: np.ndarray, 
                            actives:np.ndarray, 
                            radius:float, 
                            interval: int = 10,
                            roads:bool = False,
                            save:bool = False,
                            name_mp4:str ="default"):
    """
    Animate trajectories of multiple agents using matplotlib.
    
    Parameter:
    ----------
    filename: str
        The environment json file.
    trajectories : np.ndarray
        Shape (N, T, 2). N agents, T timesteps, (x,y) coords.
    actives: np.ndarray
        Shape (N, T)
    radius: float 
        The separation radius. 
    interval : int
        Delay between frames in ms.
    roads: bool 
        True if the roads have to be plotted.
    save: bool 
        True to save as a mp4 file 
    name_mp4:str 
        The name of the mp4 file. 
    """
    N, T, _ = trajectories.shape

    # Load data 
    data = import_data(filename) 

    # Parameters (centered on (0,0))
    xmin, xmax = -data["buffer_distance"], data["buffer_distance"] 
    ymin, ymax = -data["buffer_distance"], data["buffer_distance"] 
    default_height = data["height"] 
    name = data["city"] 
    
    # Init figure 
    fig, ax = plt.subplots(figsize=(8,8))
    ax.set_aspect("equal")
    
    # Set plot limits
    all_x = trajectories[:, :, 0]
    all_y = trajectories[:, :, 1]
    ax.set_xlim(all_x.min() - 1, all_x.max() + 1)
    ax.set_ylim(all_y.min() - 1, all_y.max() + 1)

    # One line per agent
    lines = [ax.plot([], [], lw=1)[0] for _ in range(N)]

    # One circle per agent
    circles = [Circle((0, 0), radius=radius, facecolor="red", alpha=0.6) for _ in range(N)]
    for c in circles:
        ax.add_patch(c)

    # Set title
    title = ax.set_title("iteration : ")

    def init():
        # Plot obstacles 
        for obs, _ in data["geometries"]: 
            plt.fill(obs["x"], obs["y"], "lightgray") 

        # Plot roads
        if roads: 
            for e in data["roads"]["edges"]: 
                id1, id2 = e[0], e[1]
                n1 = data["roads"]["nodes"][str(id1)] 
                n2 = data["roads"]["nodes"][str(id2)] 

                plt.plot([n1[0], n2[0]], [n1[1], n2[1]], "black") 

            # Plot nodes 
            for v in data["roads"]["nodes"].values(): 
                plt.scatter(v[0], v[1], color="red")

        for line in lines:
            line.set_data([], [])
        for c in circles:
            c.center = (np.nan, np.nan)
        return lines + circles

    def update(frame):
        title.set_text(f"iteration : {frame}")
        for i, line in enumerate(lines):
            if actives[i,frame]: 
                line.set_data(trajectories[i, :frame+1, 0], trajectories[i, :frame+1, 1])
                circles[i].center = trajectories[i, frame, 0], trajectories[i, frame, 1]
                circles[i].set_visible(True)   # make sure it's visible
            else:
                circles[i].set_visible(False)  # hide the circle

        return lines + circles 

    ani = animation.FuncAnimation(
        fig, update, frames=T, init_func=init,
        blit=False, interval=interval, repeat=True
    )
    plt.show()
    
    # TODO: change the default name
    if save: ani.save(f"out/{name_mp4}.mp4", writer="ffmpeg", fps=1000//interval, dpi=150)
    return ani





