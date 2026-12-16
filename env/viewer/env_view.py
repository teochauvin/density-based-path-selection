from matplotlib import pyplot as plt 

from ..utils import * 

def env_view_2d(filename:str,
            margin:float=50.0):
    """ 
    Show a 2D representation of the environment. 
    Using matplotlib. 

    Parameters:
    -----------
    filename: str
        The json file with environment data. 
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
    for e in data["roads"]["edges"]: 
        id1, id2 = e[0], e[1]
        n1 = data["roads"]["nodes"][str(id1)] 
        n2 = data["roads"]["nodes"][str(id2)] 

        plt.plot([n1[0], n2[0]], [n1[1], n2[1]], "black") 

    # Plot nodes 
    for v in data["roads"]["nodes"].values(): 
        plt.scatter(v[0], v[1], color="red")

    plt.xlim((xmin-margin, xmax+margin)) 
    plt.ylim((ymin-margin, ymax+margin)) 
    plt.title(f"(2D) Environment : {name}")
    plt.savefig("tmp") 
    