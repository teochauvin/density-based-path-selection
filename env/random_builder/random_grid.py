
import uuid
import numpy as np 
import json
# do not forgot to do : env_id = uuid.uuid4().hex


def regular_grid(seed:int, 
                 buffer_size:float, 
                 block_size:float,
                 name:str):
    """
    Generates a obstacle free regular grid road network. 

    Parameter:
    ----------
    seed: int 
        The random seed used
    buffer_size: float 
        The buffer size is the half of the square environent side length.
    block_size : float 
        The length of each edge 
    name: str
        The environment human-friendly name.
    """
    
    np.random.seed(seed) 
    env_id = uuid.uuid4().hex 

    nodes = {} # id (int) -> coords (list float)
    edges = [] # list id (list int)

    # N is the number of nodes along one side of the grid.
    N = int((buffer_size*2 - 40.0) // block_size) 
    x0, y0 = -buffer_size + 20, -buffer_size + 20 

    # set up nodes 
    for i in range(N): 
        for j in range(N): 
            x, y = x0 + i*block_size, y0 + j*block_size
            node_id = i*N + j
            nodes[node_id] = [x,y] 

    # set up edges 
    for i in range(N):
        for j in range(N):
            current_node_id = i * N + j
            
            # 1. Connect to the node on the right (horizontal edge)
            # Check if j is not the last column
            if j < N - 1:
                right_node_id = i * N + (j + 1)
                # Add the edge in both directions for an undirected network
                edges.append([current_node_id, right_node_id])
                edges.append([right_node_id, current_node_id])

            # 2. Connect to the node below (vertical edge)
            # Check if i is not the last row
            if i < N - 1:
                bottom_node_id = (i + 1) * N + j
                # Add the edge in both directions
                edges.append([current_node_id, bottom_node_id])
                edges.append([bottom_node_id, current_node_id])

    # The function typically needs to return the generated network structure
    roads = {"nodes":nodes, "edges":edges}

    json_data = {
        "env_id": env_id,
        "N_objects": 0,
        "city": name,
        "buffer_distance": buffer_size,
        "height": 20,
        "geometries": [],
        "water": [],
        "roads": roads,
    }

    # Write to file
    with open(f"env/environments/{name}.json", 'w') as f:
        json.dump(json_data, f, indent=4)

def maze_grid(X_size:int, Y_size:int, block_size:float):  
    pass 

def haxagonal_grid(): 
    pass 

