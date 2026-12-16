import osmnx as ox
from shapely.geometry import Point, MultiPolygon, Polygon, box
import geopandas as gpd
import requests
import os 

from .utils import _meters_to_latlon


"""
NOTE: gather OSM specific data. 
"""


## TODO: Solve issues for topograpy get/load 
# Not needed right now 
'''def get_topography(
        reference_point:tuple[float, float], 
        buffer_distance:float = 1000.0,
        filename:str="default") -> tuple[np.ndarray, np.ndarray, np.ndarray]: 
    """
        Returns the topography (elevation) in a requested area around a reference point. \\
        One major issue is that the approximation made is not the same as OpenSM request. 
    """
    
    lat, lon = reference_point.lat, reference_point.lon
    
    # Change the approx. 
    lat_min, lon_min = _meters_to_latlon(lat, lon, -buffer_distance)
    lat_max, lon_max = _meters_to_latlon(lat, lon, buffer_distance)

    # Construct the OpenTopography API URL
    api_url = "https://portal.opentopography.org/API/globaldem"
    request_params = {
        'demtype': 'SRTMGL1',  
        'south':lat_min,
        'east':lon_max,
        'west':lon_min, 
        'north':lat_max,
        'outputFormat': 'GeoTIFF', 
        'API_Key': 'e38baccddfcc5990e87ec1257f880dbc' # REMOVE: this is my personnal API key 
    }

    # Make the request to OpenTopography
    response = requests.get(api_url, params=request_params)

    # Check if the request was successful 
    # (see Open Topography website and documentation)
    if response.status_code == 200:

        # Write down the file (not necessary I think)
        with open(f"save/topography_{filename}.tif", "wb") as f:
            f.write(response.content)

        print("Topograpy data collected from Open Topography.")

    else:
        print(f"Error: {response.status_code}, {response.text}")


    # Load the file 
    with rasterio.open(f"save/topography_{filename}.tif") as src:

        # Read the elevation data
        elevation = src.read(1)  # First band (elevation)
        transform = src.transform  # Affine transform for geographic coordinates

        # Mask invalid (no-data) values
        elevation = np.ma.masked_invalid(elevation)

        # Generate grid coordinates
        rows, cols = elevation.shape
        x = np.linspace(0, cols - 1, cols)
        y = np.linspace(0, rows - 1, rows)

        x, y = np.meshgrid(x, y)  # Create a 2D grid of x and y coordinates
        x, y = rasterio.transform.xy(transform, y, x, offset="center")

        x = np.array(x).reshape(rows, cols)  # Reshape x to match elevation shape
        y = np.array(y).reshape(rows, cols) 

    return x, y, elevation'''

'''def load_topography(filename:str): 
    """ Load a .tif file. """ 

    # Load the file 
    with rasterio.open(f"save/topography_{filename}.tif") as src:

        # Read the elevation data
        elevation = src.read(1)  # First band (elevation)
        transform = src.transform  # Affine transform for geographic coordinates

        # Mask invalid (no-data) values
        elevation = np.ma.masked_invalid(elevation)

        # Generate grid coordinates
        rows, cols = elevation.shape
        x = np.linspace(0, cols - 1, cols)
        y = np.linspace(0, rows - 1, rows)

        x, y = np.meshgrid(x, y)  # Create a 2D grid of x and y coordinates
        x, y = rasterio.transform.xy(transform, y, x, offset="center")

        x = np.array(x).reshape(rows, cols)  # Reshape x to match elevation shape
        y = np.array(y).reshape(rows, cols) 

    return x, y, elevation'''

def get_buildings_dataframe(
        reference_point:tuple[float, float], 
        buffer_distance:float = 1000.0, 
        merge_distance:float = 5.0, 
        default_height:float = 15.0) -> gpd.GeoDataFrame: 
    """ Returns the requested features on site. (buildings only) """

    lon, lat = reference_point[1], reference_point[0]
    lat_min, lon_min = _meters_to_latlon(lat, lon, -buffer_distance)
    lat_max, lon_max = _meters_to_latlon(lat, lon, buffer_distance)
    area = box(lon_min, lat_min, lon_max, lat_max) 

    # Retrieve buildings within the buffer
    tags = {
        "building": True, "building:part":True  
    }
    buildings = ox.features_from_polygon(area, tags)

    return buildings

def get_buildings_from_local_ign(reference_point, buffer_dist=500):
    lat, lon = reference_point
    pnt = gpd.GeoDataFrame(geometry=[gpd.points_from_xy([lon], [lat])[0]], crs="EPSG:4326").to_crs(epsg=2154)
    search_area = pnt.buffer(buffer_dist)
    bbox = tuple(search_area.total_bounds)

    base_path = '/home/tfsw/Downloads/BDTOPO_3-5_TOUSTHEMES_SHP_LAMB93_D075_2025-12-15/BDTOPO/1_DONNEES_LIVRAISON_2025-12-00073/BDT_3-5_SHP_LAMB93_D075_ED2025-12-15/BATI'
    file_path = os.path.join(base_path, 'BATIMENT.shp') 

    try:
        gdf = gpd.read_file(file_path, bbox=bbox)
        print(f"Succès ! {len(gdf)} bâtiments chargés.")
    except Exception as e:
        print(f"Erreur de lecture : {e}")
        gdf = gpd.read_file(file_path, layer='batiment', bbox=bbox)
    
    return gdf.to_crs(epsg=4326)

def get_ign_buildings_fixed(reference_point, buffer_meters=500):
    lat, lon = reference_point
    
    # 1. Créer un buffer précis en mètres (Lambert-93)
    poussiere_point = gpd.GeoDataFrame(geometry=[gpd.points_from_xy([lon], [lat])[0]], crs="EPSG:4326")
    poussiere_point = poussiere_point.to_crs(epsg=2154)
    buffer = poussiere_point.buffer(buffer_meters).total_bounds
    
    # Coordonnées pour la BBOX IGN (xmin, ymin, xmax, ymax)
    xmin, ymin, xmax, ymax = buffer

    # 2. URL de la Géoplateforme (nouvelle infrastructure IGN 2024-2026)
    url = "https://data.geopf.fr/wfs/ows"
    params = {
        "service": "WFS",
        "version": "2.0.0",
        "request": "GetFeature",
        "typename": "BDTOPO_V3:batiment",
        "outputFormat": "application/json",
        "srsname": "EPSG:2154",
        "bbox": f"{xmin},{ymin},{xmax},{ymax},urn:ogc:def:crs:EPSG::2154"
    }

    response = requests.get(url, params=params)
    if response.status_code == 200:
        gdf = gpd.read_file(response.text)
        return gdf.to_crs(epsg=4326)
    else:
        print(f"Erreur API : {response.status_code}")
        return gpd.GeoDataFrame()

def get_network(reference_point:tuple[float, float], buffer_distance:float):
    """ Returns the network of roads from OSM. """

    lon, lat = reference_point[1], reference_point[0]
    lat_min, lon_min = _meters_to_latlon(lat, lon, -buffer_distance)
    lat_max, lon_max = _meters_to_latlon(lat, lon, buffer_distance)
    area = box(lon_min, lat_min, lon_max, lat_max) 

    # Get the graph 
    G = ox.graph_from_polygon(area, network_type="drive")

    return G

def get_water(reference_point:tuple[float, float], buffer_distance:float) -> gpd.GeoDataFrame: 
    """ Returns the water bodies informations. """

    lon, lat = reference_point.lon, reference_point.lat
    lat_min, lon_min = _meters_to_latlon(lat, lon, -buffer_distance)
    lat_max, lon_max = _meters_to_latlon(lat, lon, buffer_distance)
    area = box(lon_min, lat_min, lon_max, lat_max) 
    
    # Get water features
    water_bodies = ox.features_from_polygon(area, tags={"natural": "water", "waterway": True, "landuse": "reservoir"})
    
    # Filter polygons and multipolygons
    water_bodies = water_bodies[water_bodies.geom_type.isin(["Polygon", "MultiPolygon"])]
    water_bodies = water_bodies.reset_index(drop=True)

    # Intersection 
    area_gdf = gpd.GeoDataFrame(geometry=[area], crs=water_bodies.crs)
    water_in_area = gpd.overlay(water_bodies, area_gdf, how="intersection")

    return water_in_area




