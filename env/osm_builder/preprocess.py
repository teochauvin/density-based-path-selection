from shapely.geometry import Point, MultiPolygon, Polygon, box
from shapely.geometry import JOIN_STYLE
import geopandas as gpd
import pandas as pd
from shapely.geometry import JOIN_STYLE
import geopandas as gpd


# MANAGE DATA 
def convexify_geometry(geom):
    """ 
        convexify_geometry relies on shapely library to create a convex instance of a polygon. \\ 
        For a Polygon, return its convex hull. Might not be completely optimal. \\
        For a MultiPolygon, apply convex hull to each individual Polygon. \\
        If it's not a Polygon or MultiPolygon, return it as is.
    """

    if isinstance(geom, Polygon):
        return geom.convex_hull
    elif isinstance(geom, MultiPolygon):
        convex_polygons = [polygon.convex_hull for polygon in geom.geoms]
        return MultiPolygon(convex_polygons)
    else: 
        return geom
    
def convexify_polygons(gdf):
    """ convexify_polygons apply the convexify_geometry on a set of polygons. """
    gdf["geometry"] = gdf["geometry"].apply(convexify_geometry)
    return gdf

def assign_heights(buildings_gdf, default_height=20): 
    """ 
        From the buidling_gdfs geo-dataframes, assign height data of each buidling. \\
        If the data is not available, assigns a default value. 
    """
    
    # The empty case 
    if buildings_gdf.empty:
        print("No buildings to merge.")
        return buildings_gdf
    
    # Determine the height column or assign default
    if "height" in buildings_gdf.columns:
        buildings_gdf.loc[:, "height"] = pd.to_numeric(buildings_gdf["height"], errors="coerce")
    elif "building:levels" in buildings_gdf.columns:
        buildings_gdf.loc[:, "height"] = pd.to_numeric(buildings_gdf["building:levels"], errors="coerce") * 3  # Approx. 3m per level
    else:
        buildings_gdf.loc[:, "height"] = default_height

    # Replace NaN values in height with the default value
    buildings_gdf["height"] = buildings_gdf["height"].fillna(default_height).infer_objects(copy=False)

    # Remove NaN values from 'height' column and group by height (should never happen) 
    buildings_gdf = buildings_gdf.dropna(subset=['height'])

    return buildings_gdf

def merge_nearby_buildings(buildings_gdf, merge_distance:float=5.0) -> gpd.GeoDataFrame:
    """
        merge_nearby_buidlings returns a new dataframe with merged buildings. \\ 
        Two buldings are merges if they are close enough and have the same height. \\
        Approx. meters to degrees (see: README.md : coordinate systems)
    """

    # The empty case 
    if buildings_gdf.empty:
        print("No buildings to merge.")
        return buildings_gdf

    # Convert merge_distance to degrees (approximation, suitable for small areas)
    distance_in_degrees = merge_distance / 111320  # Approx. meters to degrees

    # Reproject to a projected CRS for accurate buffering
    # Using EPSG:3395 (World Mercator)
    buildings_gdf = buildings_gdf.to_crs(epsg=3395)  

    # Store merged geometries in a list
    merged_geometries = []

    # Group by height
    # for height, group in buildings_gdf.groupby('height'):
    group = buildings_gdf

    # Buffer the geometries to merge nearby buildings
    buffered = group.geometry.buffer(distance_in_degrees)

    # Merge the buffered geometries using union_all() instead of unary_union
    merged_geometry = buffered.union_all()

    # Optional: Remove the buffer to restore original geometry sizes
    # merged_geometry = merged_geometry.buffer(-distance_in_degrees)

    # Add the merged geometry to the list
    merged_geometries.append({
        'height': 20.0,
        'geometry': merged_geometry
    })

    # Create a new GeoDataFrame with the merged geometries
    merged_gdf = gpd.GeoDataFrame(merged_geometries, geometry='geometry', crs=buildings_gdf.crs)

    # Reproject back to the original CRS if needed
    # Assuming original CRS is WGS84 (EPSG:4326)
    merged_gdf = merged_gdf.to_crs(epsg=4326)  

    return merged_gdf

def _remove_holes(geometry):
    """
        remove_holes returns a shapely geometry (Polygon, MultiPolygon) without holes. \\ 
        For polygons : keeps only the exterior ring.  \\ 
        For multi polygons : recreate each polygon without holes. \\ 
        Otherwise it returns the original geometry object. 
    """

    # The empty case 
    if geometry.is_empty:
        return geometry

    # Remove holes 
    if geometry.geom_type == "Polygon":
        return Polygon(geometry.exterior)
    elif geometry.geom_type == "MultiPolygon":
        return MultiPolygon([Polygon(p.exterior) for p in geometry.geoms])
    
    else:
        return geometry
    
def remove_holes_from_gdf(gdf:gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """ 
        remove_holes_from_gdf removes the holes of all polygons describred in a geo dataframe. \\ 
        It returns the modified dataframe. 
    """
    gdf["geometry"] = gdf["geometry"].apply(_remove_holes)
    return gdf

def inflate_buildings(
    gdf: gpd.GeoDataFrame,
    buffer_meters: float,
    join_style: str = "mitre",  # Options: "round", "mitre", "bevel"
    resolution: int = 16
) -> gpd.GeoDataFrame:
    """
    Inflates building polygons by a buffer distance in meters, automatically handling CRS reprojection.

    Parameters:
        gdf (gpd.GeoDataFrame): GeoDataFrame with building geometries.
        buffer_meters (float): Distance to inflate polygons in meters.
        join_style (str): 'round', 'mitre', or 'bevel' for corner handling.
        resolution (int): Resolution of buffer curve.

    Returns:
        gpd.GeoDataFrame: New GeoDataFrame with inflated geometries (same CRS as input).
    """
    if gdf.crs is None:
        raise ValueError("GeoDataFrame must have a defined CRS.")

    # Store original CRS
    original_crs = gdf.crs

    # Project to a metric CRS (Web Mercator)
    gdf_projected = gdf.to_crs(epsg=3857)

    # Map join_style string to shapely enum
    style_map = {
        "round": JOIN_STYLE.round,
        "mitre": JOIN_STYLE.mitre,
        "bevel": JOIN_STYLE.bevel
    }

    if join_style not in style_map:
        raise ValueError(f"Invalid join_style '{join_style}'. Must be one of {list(style_map.keys())}.")

    # Apply buffer
    gdf_projected["geometry"] = gdf_projected.buffer(
        buffer_meters,
        resolution=resolution,
        join_style=style_map[join_style]
    )

    # Reproject back to original CRS
    inflated_gdf = gdf_projected.to_crs(original_crs)
    return inflated_gdf

def remove_statistical_outliers(
        gdf: gpd.GeoDataFrame,
        method: str = "quantile",  # Options: "quantile", "std", "iqr"
        threshold: float = 0.1      # Depends on method
    ) -> gpd.GeoDataFrame:
    """
    Removes geometries that are statistically small based on area.

    Parameters:
        gdf (GeoDataFrame): Input building footprints.
        method (str): Statistical method ("quantile", "std", or "iqr").
        threshold (float): Threshold parameter:
            - If "quantile": buildings below this quantile are removed (e.g., 0.1).
            - If "std": buildings below mean - threshold × std are removed.
            - If "iqr": buildings below Q1 - threshold × IQR are removed.

    Returns:
        GeoDataFrame: Filtered geometries.
    """
    if gdf.crs is None:
        raise ValueError("GeoDataFrame must have a defined CRS.")
    
    gdf_proj = gdf.to_crs(epsg=3857)
    gdf_proj["area"] = gdf_proj.geometry.area

    areas = gdf_proj["area"]

    if method == "quantile":
        q = areas.quantile(threshold)
        filtered = gdf_proj[areas >= q]
    elif method == "std":
        cutoff = areas.mean() - threshold * areas.std()
        filtered = gdf_proj[areas >= cutoff]
    elif method == "iqr":
        Q1 = areas.quantile(0.25)
        Q3 = areas.quantile(0.75)
        IQR = Q3 - Q1
        cutoff = Q1 - threshold * IQR
        filtered = gdf_proj[areas >= cutoff]
    else:
        raise ValueError("Method must be one of: 'quantile', 'std', 'iqr'.")

    return filtered.drop(columns="area").to_crs(gdf.crs)

def merge_overlapping_buildings(gdf: gpd.GeoDataFrame) -> gpd.GeoDataFrame:
    """
    Merge overlapping building polygons into single geometries.

    Parameters:
        gdf (GeoDataFrame): Input building geometries.

    Returns:
        GeoDataFrame: Merged building footprints.
    """
    if gdf.crs is None:
        raise ValueError("GeoDataFrame must have a defined CRS.")

    # Use unary_union to merge all overlapping polygons
    merged_geom = gdf.unary_union

    # Re-wrap as GeoDataFrame
    if merged_geom.geom_type == 'Polygon':
        merged = gpd.GeoDataFrame(geometry=[merged_geom], crs=gdf.crs)
    else:
        # If MultiPolygon, explode into individual rows
        merged = gpd.GeoDataFrame(geometry=list(merged_geom.geoms), crs=gdf.crs)

    return merged.reset_index(drop=True)