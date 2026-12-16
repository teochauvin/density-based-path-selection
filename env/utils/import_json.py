import json 
from typing import List, Dict, Tuple

def import_data(filename:str) -> Dict: 
    """
    Import data from a json evironnment file. 

    Parameter:
    ----------
    filename: str 
        The json environment file. 
    """
 
    with open(f"../env/environments/{filename}.json") as f: 
        data = json.load(f)

    return data 

def import_geometries(filename:str) -> Tuple[List, List]:
    """
    Import geometries data directly. 
    Vertices and heights. 

    Parameter:
    ----------
    filename: str
        The json environment file.
    """

    with open(f"../env/environments/{filename}.json") as f: 
        data = json.load(f)

    geometries = data["geometries"]
    vertices, heights = [], [] 

    for geom in geometries: 
        coords = geom[0] 
        height = geom[1] 

        vertices.append(list(zip(coords["x"], coords["y"]))) 
        heights.append(height) 

    return vertices, heights 

 