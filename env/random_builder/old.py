from shapely.geometry import Polygon
import numpy as np
import uuid
import math 
import json 

def generate_non_overlapping_polygons_environment(N_obstacles:int, 
                                    seed:int, 
                                    safety_margin:float,
                                    buffer_size:float,
                                    shrink_factor:float, 
                                    default_height:float,
                                    name:str,
                                    max_attempts=10000) -> None:
    """
    Generates N non-overlapping polygons within a bounded plane.
    
    Parameter:
    ----------
    N_obstacles: int
        The number of obstacles to generate.
    seed: int
        The random generation seed.
    safety_margin: float
        The safety margin around agents.
    buffer_size: float
        The buffer size is the half of the square environent side length.
    shrink_factor: float 
        A number between 0 and 1 to change obstacle size. 
    name: str
        The environment human-friendly name.
    max_attempts: int
        The maximum number of attempts to generate a valid polygon.
    
    """

    np.random.seed(seed) 
    env_id = uuid.uuid4().hex
    
    # obstacle radius 
    r = shrink_factor*buffer_size*math.sqrt(1/(np.pi*N_obstacles))

    def generate_random_polygon(center, size=.0, num_sides=4):
        """Generates a random convex polygon around a center point. (CCW order)"""

        angle_step = 2*np.pi / num_sides
        angles = [i * angle_step for i in range(num_sides)]
        points = [
            (center[0] + size * np.cos(angles[i]), center[1] + size * np.sin(angles[i])) for i in range(len(angles))
            ]
        points.append((center[0] + size * np.cos(angles[0]), center[1] + size * np.sin(angles[0])))
        return Polygon(points)  

    geometries = []
    polygons = []
    attempts = 0
    
    while len(geometries) < N_obstacles and attempts < max_attempts:

        # Generate random center within bounds
        radius = np.random.uniform(0,buffer_size*0.75-r)
        theta = np.random.uniform(0, 2*math.pi)

        x = math.cos(theta)*radius
        y = math.sin(theta)*radius
        
        # Create a random polygon (change num_sides for complexity)
        new_polygon = generate_random_polygon(center=(x, y), size=r, num_sides=np.random.randint(3, 6))
        
        # Check for intersection with existing polygons
        if not any(new_polygon.buffer(safety_margin).intersects(p) for p in polygons): #buffer(safety_margin)
            polygons.append(new_polygon)

            # I add some noise to avoid too rgular polygons 
            # (geometry problem with the first horizontal sweepline) - decomposition methods 
            coords = np.array(new_polygon.exterior.coords[:-1])
            coords += np.random.uniform((1e-6, 1e-6), (1e-5, 1e-6), size=(len(coords), 2)) 

            height = default_height
            c = {"x": list(coords[:, 0]), "y": list(coords[:, 1])}
            geometries.append((c, height))
            
        attempts += 1

    
    # Placeholders 
    water_bodies = [] 
    nodes, edges = {}, [] 
    roads = {"nodes":nodes, "edges":edges}

    json_data = {
        "env_id": env_id,
        "N_objects": N_obstacles,
        "city": name,
        "buffer_distance": buffer_size,
        "safe_margin" : 30.0, 
        "height": default_height,
        "geometries": geometries,
        "water": water_bodies,
        "roads": roads,
    }

    # Write to file
    with open(f"env/environments/{name}.json", 'w') as f:
        json.dump(json_data, f, indent=4)

