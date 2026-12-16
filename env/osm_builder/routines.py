import osmnx as ox
import geopandas as gpd
import numpy as np
from pyproj import CRS, Transformer

from .extract import * 
from .preprocess import * 
from .plot import * 

def extract_and_preprocess(
        reference_point: tuple[float, float],
        buffer_distance: float = 1000.0,
        inflation_buffer: float = 5.0, 
        merge_distance: float = 10.0, 
        default_height: float = 15.0,
        plot:bool=False): 
    """Extracts, processes, and returns building geometries in meters with the reference_point as origin (0, 0)."""

    # Get raw building features 
    building_features = get_buildings_dataframe(reference_point, buffer_distance, merge_distance, default_height) 
    # building_features = get_overture_buildings(reference_point, buffer_distance)
    
    # building_features = get_ign_buildings_fixed(reference_point, buffer_distance)

    # local only for paris 
    # building_features = get_buildings_from_local_ign(reference_point, buffer_distance)

    gdf = remove_statistical_outliers(building_features, method="std")
    gdf_origin = gdf.copy()

    if plot: 
        plot_gdf(gdf_origin)

    # Inflate each geometry 
    gdf = inflate_buildings(gdf, inflation_buffer, "bevel", resolution=16)

    # Assign heights 
    gdf = assign_heights(gdf, default_height)

    # Convexify 
    gdf = convexify_polygons(gdf)

    if plot: 
        plot_gdf(gdf)

    # Merge nearby buildings
    gdf = merge_nearby_buildings(gdf, merge_distance)

    # Remove holes
    gdf = remove_holes_from_gdf(gdf)

    gdf = merge_overlapping_buildings(gdf) 

    # Convex + merge until no changes
    changed = True 
    while changed:
        old_gdf = gdf.copy() 
        
        gdf = merge_overlapping_buildings(gdf) 
        gdf = convexify_polygons(gdf)

        # if plot: 
        #     plot_gdf(gdf)

        changed = not np.all(old_gdf.geometry.geom_equals_exact(gdf.geometry, tolerance=1e-6))

    if plot: 
        plot_gdf(gdf)

    # Simplify geometry 
    gdf["geometry"] = gdf["geometry"].simplify(tolerance=1e-5, preserve_topology=True)

    # Automatically pick UTM zone for the reference point
    lat, lon = reference_point
    utm_crs = CRS.from_user_input(f"+proj=utm +zone={int((lon + 180) // 6) + 1} +datum=WGS84 +units=m +no_defs")
    gdf = gdf.to_crs(utm_crs)
    gdf_origin = gdf_origin.to_crs(utm_crs)

    # Compute offset of reference point in UTM
    transformer = Transformer.from_crs("EPSG:4326", utm_crs, always_xy=True)
    origin_x, origin_y = transformer.transform(lon, lat)

    # Shift all geometries so that reference_point becomes (0, 0)
    gdf["geometry"] = gdf["geometry"].translate(-origin_x, -origin_y)
    gdf_origin["geometry"] = gdf_origin["geometry"].translate(-origin_x, -origin_y)

    print("DONE: Geometry data collected from Open Street Map, projected to meters, origin centered.")

    if plot: 
        plot_real_vs_simplified(gdf_origin, gdf)

    return gdf

def get_network_and_preprocess(
        gdf: gpd.GeoDataFrame,
        reference_point: tuple[float, float],
        buffer_distance: float = 1000.0,
        merge_distance: float = 10.0): 
    """Extracts and preprocesses the road network within a specified buffer distance around a reference point."""

    lon, lat = reference_point[1], reference_point[0]

    # Get the road network
    network_G = get_network(reference_point, buffer_distance)

    # Convert to GeoDataFrame
    nodes, edges = ox.graph_to_gdfs(network_G, nodes=True, edges=True)

    utm_crs = CRS.from_user_input(f"+proj=utm +zone={int((lon + 180) // 6) + 1} +datum=WGS84 +units=m +no_defs")
    transformer = Transformer.from_crs("EPSG:4326", utm_crs, always_xy=True)
    origin_x, origin_y = transformer.transform(lon, lat)

    # Step 2: Project and shift
    nodes = nodes.to_crs(utm_crs)
    edges = edges.to_crs(utm_crs)
    gdf = gdf.to_crs(utm_crs)  # Ensure buildings are in same CRS!

    nodes['geometry'] = nodes['geometry'].translate(-origin_x, -origin_y)
    edges['geometry'] = edges['geometry'].translate(-origin_x, -origin_y)

    # Remove nodes and edges that crosses obstacles 
    nodes = nodes[~nodes.geometry.within(gdf.unary_union)]
    edges = edges[~edges.geometry.intersects(gdf.unary_union)]
    
    nodes_ids = nodes.index.tolist()
    nodes_coordinates = nodes.geometry.apply(lambda geom: (geom.x, geom.y)).tolist()
    nodes_dict = {node_id: coord for node_id, coord in zip(nodes_ids, nodes_coordinates)}
    edges_list = [(u, v) for u, v, k in edges.index]

    print("DONE: Road network data collected from Open Street Map.")

    return nodes_dict, edges_list


def extract_and_preprocess_layer(
        reference_point: tuple[float, float],
        buffer_distance: float = 1000.0,
        inflation_buffer: float = 5.0, 
        merge_distance: float = 10.0, 
        intersection_height:float = 100.0,
        plot:bool=False): 
    """Extracts, processes, and returns building geometries in meters with the reference_point as origin (0, 0)."""

    # Get raw building features 
    building_features = get_buildings_dataframe(reference_point, buffer_distance, merge_distance, 10.0) 
    # building_features = get_overture_buildings(reference_point, buffer_distance)
    # building_features = get_ign_buildings_fixed(reference_point, buffer_distance)

    # 2. Cleanup: Convert strings to numeric (handling 'm' and errors)
    gdf = building_features
    gdf['h_est'] = pd.to_numeric(gdf['height'].astype(str).str.replace('m', ''), errors='coerce')
    levels = pd.to_numeric(gdf['building:levels'], errors='coerce')
    gdf['h_est'] = gdf['h_est'].fillna(levels * 3.0)

    # 3. FILTRE ANTI-SOUTERRAIN
    # On définit ce qui est considéré comme souterrain pour l'exclure des calculs de hauteur
    def is_underground(row):
        # On vérifie la balise location
        if row.get('location') == 'underground':
            return True
        # On vérifie si le layer est négatif (ex: -1, -2)
        layer = row.get('layer')
        try:
            if layer is not None and float(layer) < 0:
                return True
        except:
            pass
        return False

    # On marque les objets souterrains
    gdf['underground'] = gdf.apply(is_underground, axis=1)

    # 4. Séparation (en excluant le souterrain des "parties")
    parents = gdf[gdf['building'].notna() & gdf['building:part'].isna()].copy()

    # Pour les parties, on ne garde que celles qui ne sont PAS souterraines
    children = gdf[gdf['building:part'].notna()].copy()

    # 5. Jointure Spatiale (Méthode id_unique)
    parents['id_unique'] = parents.index
    parents_geo = parents[['id_unique', 'geometry']].copy()
    parents_geo['geometry'] = parents_geo.geometry.buffer(0.000001)

    joined = children.sjoin(parents_geo, predicate='intersects', how='left')

    # 6. Agrégation
    if 'id_unique' in joined.columns:
        max_heights = joined.groupby('id_unique')['h_est'].max()
        parents['height_final'] = parents.index.map(max_heights)
    else:
        parents['height_final'] = None

    parents['height_final'] = parents['height_final'].fillna(parents['h_est'])

    # 7. Filtre de sécurité supplémentaire (Capacité physique)
    # Si un bâtiment dépasse 1000m (plus que Burj Khalifa), c'est probablement une erreur ou des pieds
    parents = parents[parents['height_final'] < 1000]
    tall_buildings = parents[(parents['height_final'] > intersection_height) & (parents['underground'] == False)]
    # tall_buildings = parents[parents['underground'] == False]

    # This creates an interactive HTML map in your browser/notebook
    map_interactive = tall_buildings[['geometry', 'height_final', 'layer']].explore(
        column='height_final', 
        cmap='viridis',
        tooltip=['height_final', 'layer'], 
    )
    map_interactive.save("singapour.html")


    gdf = remove_statistical_outliers(tall_buildings, method="std")
    gdf_origin = gdf.copy()

    if plot: 
        plot_gdf(gdf_origin)

    # Inflate each geometry 
    gdf = inflate_buildings(gdf, inflation_buffer, "bevel", resolution=16)

    # Assign heights 
    gdf = assign_heights(gdf, 10.0)

    # Convexify 
    gdf = convexify_polygons(gdf)

    if plot: 
        plot_gdf(gdf)

    # Merge nearby buildings
    gdf = merge_nearby_buildings(gdf, merge_distance)

    # Remove holes
    gdf = remove_holes_from_gdf(gdf)

    gdf = merge_overlapping_buildings(gdf) 

    # Convex + merge until no changes
    changed = True 
    while changed:
        old_gdf = gdf.copy() 
        
        gdf = merge_overlapping_buildings(gdf) 
        gdf = convexify_polygons(gdf)

        # if plot: 
        #     plot_gdf(gdf)

        changed = not np.all(old_gdf.geometry.geom_equals_exact(gdf.geometry, tolerance=1e-6))

    if plot: 
        plot_gdf(gdf)

    # Simplify geometry 
    gdf["geometry"] = gdf["geometry"].simplify(tolerance=1e-5, preserve_topology=True)

    # Automatically pick UTM zone for the reference point
    lat, lon = reference_point
    utm_crs = CRS.from_user_input(f"+proj=utm +zone={int((lon + 180) // 6) + 1} +datum=WGS84 +units=m +no_defs")
    gdf = gdf.to_crs(utm_crs)
    gdf_origin = gdf_origin.to_crs(utm_crs)

    # Compute offset of reference point in UTM
    transformer = Transformer.from_crs("EPSG:4326", utm_crs, always_xy=True)
    origin_x, origin_y = transformer.transform(lon, lat)

    # Shift all geometries so that reference_point becomes (0, 0)
    gdf["geometry"] = gdf["geometry"].translate(-origin_x, -origin_y)
    gdf_origin["geometry"] = gdf_origin["geometry"].translate(-origin_x, -origin_y)

    print("DONE: Geometry data collected from Open Street Map, projected to meters, origin centered.")

    if plot: 
        plot_real_vs_simplified(gdf_origin, gdf)

    return gdf
