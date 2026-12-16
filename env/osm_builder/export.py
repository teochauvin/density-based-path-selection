from shapely.geometry import Point, MultiPolygon, Polygon, box
import geopandas as gpd
import json
import uuid


def export_as_environment_json(
        gdf: gpd.GeoDataFrame, 
        filename: str, 
        buffer_distance: float,
        height: float = 20.0,
        nodes: dict = {}, 
        edges: list = [],
        city: str ="Gotham City"):
    """
    Exports the GeoDataFrame as an environment JSON file.
    """

    # Get env id 
    env_id = uuid.uuid4().hex
    
    # # Build geometries with heights 
    # geometries = [] 
    # for _, row in gdf.iterrows():
    #     geom = row['geometry']
    #     if isinstance(geom, (Polygon, MultiPolygon)):
    #         x,y = geom.exterior.coords.xy
    #         x,y = list(x), list(y)
    #         coords = {"x":x, "y":y}
    #         geometries.append((coords, height))
    # N_objects = len(geometries)

    # sanity check  
    def is_ccw(x, y):
        """Retourne True si le polygone est en CCW, False sinon."""
        S = 0.0
        n = len(x)
        for i in range(n):
            j = (i + 1) % n
            S += x[i] * y[j] - x[j] * y[i]
        return S > 0

    # Build geometries with heights
    geometries = []
    for _, row in gdf.iterrows():
        geom = row['geometry']
        if hasattr(geom, 'exterior'): 
            if isinstance(geom, (Polygon, MultiPolygon)):
                x, y = geom.exterior.coords.xy
                x, y = list(x), list(y)
                if not is_ccw(x, y):
                    x, y = x[::-1], y[::-1] 
                coords = {"x": x[:-1], "y": y[:-1]}
                geometries.append((coords, height))
                
            elif isinstance(geom, MultiPolygon):
                for poly in geom.geoms:
                    x, y = poly.exterior.coords.xy
                    x, y = list(x), list(y)
                    if not is_ccw(x, y):
                        x, y = x[::-1], y[::-1]
                    coords = {"x": x[:-1], "y": y[:-1]}
                    geometries.append((coords, height))

    N_objects = len(geometries)

    # Real buffer distance + margin 
    margin = 30.0
    minx, miny, maxx, maxy = gdf.total_bounds
    max_coord = max(maxx, maxy, -minx, -miny) 
    real_buffer_distance = max(buffer_distance, max_coord) + margin 

    # Placeholders 
    water_bodies = [] 
    roads = {"nodes":nodes, "edges":edges}

    json_data = {
        "env_id": env_id,
        "N_objects": N_objects,
        "city": city,
        "buffer_distance": int(real_buffer_distance),
        "safe_margin":margin, 
        "height": height,
        "geometries": geometries,
        "water": water_bodies,
        "roads": roads,
    }

    # Write to file
    with open(f"env/environments/{filename}", 'w') as f:
        json.dump(json_data, f, indent=4)
    
    print(f"Environment JSON exported to {filename} with {N_objects} objects.")
    
   