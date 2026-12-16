from matplotlib import pyplot as plt 
import geopandas as gpd
import matplotlib.patches as mpatches

""" 
NOTE: Debug purpose only 
"""

def plot_gdf(gdf: gpd.GeoDataFrame, road_network:tuple=None): 
    """ 
    Plot a GeoDataFrame containing polygon geometries.
    
    Parameters:
        gdf (gpd.GeoDataFrame): GeoDataFrame with Polygon or MultiPolygon geometries.
        road_network (tuple, optional): A tuple containing road network nodes and edges to plot on top of the polygons.
    """
    fig, ax = plt.subplots(figsize=(10, 10))

    # The obstacle geometries
    gdf.plot(ax=ax, edgecolor='black', facecolor='lightblue')

    # If road network is provided, plot it
    if road_network:
        nodes, edges = road_network
        # Plot nodes
        for node, data in nodes.items():
            ax.plot(data[0], data[1], 'ro')

        for edge in edges:
            u,v = edge[:2]
            x = [nodes[u][0], nodes[v][0]]
            y = [nodes[u][1], nodes[v][1]]
            ax.plot(x, y, 'k-')

    ax.set_title("Polygon Map")
    ax.set_xlabel("Longitude")
    ax.set_ylabel("Latitude")
    ax.set_aspect('equal')  # maintain aspect ratio
    plt.grid(True)
    plt.tight_layout()
    plt.show()
    plt.savefig("tmp")


def plot_real_vs_simplified(gdf_origin, gdf_simplified): 
    """
    Plots both original and simplified buildings representations with a legend. 
    """
    fig, ax = plt.subplots(figsize=(10, 10))

    # Plot original as a light background layer
    gdf_origin.plot(ax=ax, edgecolor='blue', alpha=0.3, facecolor='lightblue', linewidth=1)
    
    # Plot simplified on top with a stronger outline
    gdf_simplified.plot(ax=ax, edgecolor='green', alpha=0.6, facecolor='none', linewidth=2)

    # Manually create legend handles
    orig_patch = mpatches.Patch(color='lightblue', label='Original Geometry', alpha=0.5)
    simp_patch = mpatches.Patch(edgecolor='green', facecolor='none', label='Simplified Geometry')
    ax.legend(handles=[orig_patch, simp_patch])

    ax.set_title("Original vs. Simplified Geometry Comparison")
    ax.set_xlabel("Longitude")
    ax.set_ylabel("Latitude")
    ax.set_aspect('equal')
    plt.grid(True, linestyle='--', alpha=0.6)
    plt.tight_layout()
    plt.show()