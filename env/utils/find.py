from shapely.geometry import Point, Polygon, LineString
from typing import Tuple, List, Dict
import random 

def point_in_polygon(
        point: Tuple[float, float], 
        polygon: List[Tuple[float, float]]
    ) -> bool:
    """Checks if a point belongs to a polygon. """

    shapely_point = Point(point)
    shapely_polygon = Polygon(polygon)

    return shapely_polygon.contains(shapely_point)

def point_on_road(
        point: Tuple[float, float], 
        roads: Dict, 
        tolerance: float = 2.0
    ) -> bool:
    """
    Checks if a point is close to a road within a tolerance radius. 
    NOTE: Roads are 2D objects. 

    Parameter:
    ----------
        point: tuple[float, float] 
            (x,y) coordinates. 
        roads: dict 
            Roads is a dictionnary of nodes and edges. 
        tolerance: Distance maximale pour considérer qu'un point est sur une route.
    """

    point = Point(point)
    for edge in roads["edges"]:
        id1, id2 = edge[0], edge[1]
        line = LineString((roads["nodes"][str(id1)], roads["nodes"][str(id2)]))
        if line.distance(point) < tolerance:
            return True
        
    return False

def inverse(
        point:Tuple[float, float], 
        buildings:List):
    """ Checks if the opposite is safe"""

    opposite_point = (-point[0], -point[1])
    if not any(point_in_polygon(opposite_point, list(zip(building[0]["x"], building[0]["y"]))) for building in buildings): 
        return opposite_point
    
    raise RuntimeError(f"Opposite point inside an obstacle")

def find_valid_point(buildings: List, roads: Dict, bounds:Tuple[float,float,float,float], max_attempts: int = 100) -> Tuple[float, float]:
    """
    Find a valid point. 

    Parameter:
    ----------
        buildings: list
            List of geometries (buildings/static obstacles)
        roads: dict
            Dictionnary of road network (nodes, edges).
        bounds: tuple[float, float, float, float]
            The xmin ymin xmax ymax values. 
        max_attempts: int
            Maximum number of attemps to find a valid point. 

    Return:
    -------
        (x,y) coordinate of a valid point. 

    Raise:
    ------
        RuntimeError: No point found. 
    """

    # Env bounds 
    x_min, x_max = bounds[0], bounds[2]
    y_min, y_max = bounds[1], bounds[3]

    for _ in range(max_attempts):
        x, y = random.uniform(x_min, x_max), random.uniform(y_min, y_max)
        point = (x, y)

        # Vérifie que le point n'est pas dans un bâtiment
        in_building = any(point_in_polygon(point, list(zip(building[0]["x"], building[0]["y"]))) for building in buildings)
        if in_building:
            continue

        # Vérifie que le point est sur une route
        if point_on_road(point, roads):
            return point

    raise RuntimeError(f"Impossible de trouver un point valide après {max_attempts} tentatives.")

def find_valid_point_outside_buffer(
        buildings: List, 
        bounds:Tuple[float,float,float,float], 
        margin:float=50, 
        max_attempts: int = 100) -> Tuple[float, float]:
    """
    Find a valid point. 

    Parameter:
    ----------
        buildings: list
            List of geometries (buildings/static obstacles)
        bounds: tuple[float, float, float, float]
            The xmin ymin xmax ymax values. 
        margin: float
            The size of the area in which the agents can start and arrive. 
        max_attempts: int
            Maximum number of attemps to find a valid point. 

    Return:
    -------
        (x,y) coordinate of a valid point. 

    Raise:
    ------
        RuntimeError: No point found. 
    """

    # Env bounds 
    x_min, x_max = bounds[0], bounds[2]
    y_min, y_max = bounds[1], bounds[3]

    for _ in range(max_attempts):
        x_right, y_right = random.uniform(x_max, x_max+margin), random.uniform(y_min, y_max)
        x_left, y_left = random.uniform(x_min-margin, x_min), random.uniform(y_min, y_max)
        x_top, y_top = random.uniform(x_min, x_max), random.uniform(y_max, y_max+margin)
        x_bottom, y_bottom = random.uniform(x_min, x_max), random.uniform(y_min-margin, y_min)

        point_right = (x_right, y_right)
        point_left = (x_left, y_left)
        point_top = (x_top, y_top)
        point_bottom = (x_bottom, y_bottom)

        point = random.choice([point_right, point_left, point_top, point_bottom])

        # Vérifie que le point n'est pas dans un bâtiment
        in_building = any(point_in_polygon(point, list(zip(building[0]["x"], building[0]["y"]))) for building in buildings)
        if in_building:
            continue

        return point

    raise RuntimeError(f"Impossible de trouver un point valide après {max_attempts} tentatives.")