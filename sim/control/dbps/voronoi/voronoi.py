
from scipy.spatial import Voronoi, ConvexHull
from shapely.geometry import Point, Polygon, MultiPolygon, GeometryCollection, LineString
from shapely.ops import unary_union
from scipy.stats import multivariate_normal

from shapely.strtree import STRtree

import numpy as np
from shapely.geometry import Point, Polygon
from scipy.stats import multivariate_normal
from scipy.spatial import KDTree

import sys 
import numpy as np
import matplotlib.pyplot as plt

""" NOTE: 
Issues: 
- With external site points, some obstacles are not taken into account. We need site points near the edges. 
- With polygon vertices 
"""

# --- Utility Functions ---
def remove_almost_collinear_points(coords, tolerance=1e-4):
    """
    Simplifies a polygon by removing vertices that are approximately collinear.

    Parameters:
        coords (list of tuples): List of (x, y) coordinates of the polygon.
        tolerance (float): Numerical tolerance to consider points collinear.

    Returns:
        list of tuples: Simplified polygon coordinates.
    """
    
    def area_of_triangle(p1, p2, p3):
        # Compute twice the signed area of the triangle formed by points p1, p2, p3
        return abs((p1[0] * (p2[1] - p3[1]) +
                    p2[0] * (p3[1] - p1[1]) +
                    p3[0] * (p1[1] - p2[1])) / 2.0)

    if len(coords) < 3:
        return coords

    simplified_coords = [coords[0]]

    for i in range(1, len(coords) - 1):
        p1 = simplified_coords[-1]
        p2 = coords[i]
        p3 = coords[i + 1]

        if area_of_triangle(p1, p2, p3) > tolerance:
            simplified_coords.append(p2)

    simplified_coords.append(coords[-1])
    return simplified_coords

def find_segment(r1:list[int], r2:list[int]) -> list:
    """ 
    Finds the common edge (segment of vertices) between two regions represented 
    by their vertex IDs (r1 and r2). 
    """
    for i in range(len(r1)-1): 
        a,b = r1[i], r1[i+1] 
        # Check in both forward and backward direction
        if (a in r2 and b in r2): 
            return [a,b]
    return []

def validate_obstacle_polygon(obs_data):
    """
    Checks and validates the shape and geometric integrity of a potential obstacle polygon.

    Parameters:
        obs_data: The data representing the obstacle vertices (expected to be a NumPy array).

    Returns:
        A tuple: (is_valid: bool, validated_polygon: Polygon or None, reason: str)
    """
    
    # 1. Check data type
    if not isinstance(obs_data, np.ndarray):
        return False, None, "Input is not a NumPy array."
    
    # 2. Check dimensionality (must be N rows, 2 columns)
    if obs_data.ndim != 2 or obs_data.shape[1] != 2:
        return False, None, f"Array dimension is incorrect (expected N, 2, got {obs_data.shape})."
        
    # 3. Check minimum vertices
    if obs_data.shape[0] < 3:
        return False, None, f"Polygon has fewer than 3 vertices ({obs_data.shape[0]})."

    # 4. Attempt Shapely Polygon creation and check validity
    p = None
    try:
        # Create Polygon. Shapely handles the explicit LinearRing closure internally.
        p = Polygon(obs_data)
    except Exception as e:
        # Catches common errors like if coordinates are not numbers
        return False, None, f"Failed to create Shapely Polygon: {e}"

    if p is None or p.is_empty:
        return False, None, "Polygon is empty or could not be constructed."
        
    if not p.is_valid:
        # Invalid polygons are often self-intersecting (e.g., figure-eight shape).
        return False, None, f"Polygon is geometrically invalid (e.g., self-intersecting or internal ring issue). Invalidity reason: {p.explain_validity()}"
        
    return True, p, "Valid Polygon"





class Extended_voronoi: 
    """ 
    Extended Voronoi Diagram with Bounding Box and Obstacle Handling.

    This class computes a Voronoi diagram where each cell represents the 
    free space closest to a given site, within a defined bounding box and 
    excluding obstacle regions. It handles infinite regions by bounding 
    them and addresses non-connex components resulting from obstacle intersection.

    Accessible Data Structures:
    - self.cell: dict (cell_id -> geometry_coords, area, etc.)
    - self.sites: dict (cell_id -> coordinates)
    - self.vertices: dict (vertex_id -> vertex_coordinate)
    - self.neighbors: dict (cell_id -> list of neighbor cell ids)
    - self.edges: dict ((cell_id_1, cell_id_2) -> (vertex_id_1, vertex_id_2) of the shared edge)
    - self.non_connex_union: MultiPolygon (stores all non-main components for repair)
    """

    def __init__(self, bbox:tuple[float, float, float, float], obstacles_geometry): 
        """
        Initializes the Voronoi structure with bounding box and obstacles.

        Parameters:
            bbox (tuple[float, float, float, float]): (xmin, xmax, ymin, ymax) of the bounding box.
            obstacles_geometry: List of numpy arrays, each defining a polygon obstacle.
        """
        
        # Bounding box 
        self.bbox = bbox 
        xmin, xmax, ymin, ymax = self.bbox 
        self.box = Polygon([[xmin, ymin], [xmin, ymax], [xmax, ymax], [xmax, ymin]]) 

        # Obstacles 
        self.obstacles = obstacles_geometry

        # Compute an inflated convex hull of obstacles for area calculation (area is weighted by this hull)
        self.convex_hull = self._compute_inflated_hull(self.obstacles, distance=50.0) 

        # FIX: Pre-calculate the unified obstacle geometry for robust subtraction
        self.total_obstacle_union = self._create_total_obstacle_union()

        # Data initialization 
        self.cell = {}
        self.sites = {}
        self.vertices = {}
        self.neighbors = {}
        self.edges = {}
        self.non_connex_union = MultiPolygon() 

        # kdtree 
        self.spatial_index = None 
        self.spatial_index_poly = None

    def __repr__(self):
        chaine = "Extended_voronoi instance with neighbors:\n"
        for k,v in self.neighbors.items(): 
            chaine += f"  Cell {k} neighbors: {v}\n"
        return chaine 

    # --- Geometric and Area Utilities ---
    def _compute_inflated_hull(self, obstacles: list[np.ndarray], distance: float) -> Polygon:
        """
        Computes an inflated convex hull surrounding all obstacles. Used 
        to define the region for cell area calculation.
        """
        
        # Filter for valid obstacles (2D array, at least 3 points)
        valid_points = []
        for obs in obstacles:
            if isinstance(obs, np.ndarray) and obs.ndim == 2 and obs.shape[0] >= 3:
                valid_points.append(obs)
        
        if not valid_points:
            # If no valid obstacles, return the bounding box as the default hull
            return self.box 

        points = np.vstack(valid_points)

        # Compute the convex hull using scipy
        hull = ConvexHull(points)
        hull_points = points[hull.vertices]
        
        # Create a Shapely polygon from the convex hull
        hull_polygon = Polygon(hull_points)
        
        # Optionally buffer (inflate)
        if distance != 0.0:
            hull_polygon = hull_polygon.buffer(distance)
        
        return hull_polygon
        
    def area_within_distance(self, polygon: Polygon, vertex: tuple, distance: float) -> float:
        """
        Computes the area of the polygon that is within a given distance from a vertex.
        (Currently unused in the final cell area calculation, but provided in original.)
        """
        vertex_point = Point(vertex)
        circle = vertex_point.buffer(distance)
        intersection = polygon.intersection(circle)
        return intersection.area
    
    def integrate_gaussian_over_polygon(self, polygon: Polygon, mu: tuple, sigma: float, num_samples=100000):
        """
        Computes the integral of a Gaussian function over a polygon using Monte Carlo integration.
        (Currently unused in the final cell area calculation, but provided in original.)
        """
        minx, miny, maxx, maxy = polygon.bounds
        xs = np.random.uniform(minx, maxx, num_samples)
        ys = np.random.uniform(miny, maxy, num_samples)
        points = np.vstack((xs, ys)).T
        inside = np.array([polygon.contains(Point(p)) for p in points])
        points_in_poly = points[inside]
        rv = multivariate_normal(mean=mu, cov=[[sigma**2, 0], [0, sigma**2]])
        pdf_values = rv.pdf(points_in_poly)
        area_bbox = (maxx - minx) * (maxy - miny)
        integral_estimate = area_bbox * (np.sum(pdf_values) / num_samples)
        return integral_estimate

    # --- Core Voronoi Computation ---
    def _bounded_vor(self, points: np.ndarray, radius=None) -> tuple:
        vor = Voronoi(points)
        
        # On initialise avec des None pour garantir que l'index i 
        # corresponde toujours au point i
        new_regions = [None] * len(points)
        new_regions_coords = [None] * len(points)
        
        new_vertices = vor.vertices.tolist()
        center = points.mean(axis=0)
        
        if radius is None:
            radius = np.ptp(points, axis=0).max() * 10

        all_ridges = {}
        for (p1, p2), (v1, v2) in zip(vor.ridge_points, vor.ridge_vertices):
            all_ridges.setdefault(p1, []).append((p2, v1, v2))
            all_ridges.setdefault(p2, []).append((p1, v1, v2))

        for p1 in range(len(points)):
            region_idx = vor.point_region[p1]
            vertices_indices = vor.regions[region_idx]
            site_p1 = points[p1]

            # Si le point est dégénéré, on met une liste vide au lieu de "continue"
            # pour ne pas décaler les indices
            if region_idx < 0 or not vertices_indices or p1 not in all_ridges:
                new_regions[p1] = []
                new_regions_coords[p1] = np.array([])
                continue

            new_region = [v for v in vertices_indices if v >= 0]

            # Reconstruction des sommets infinis
            for p2, v1, v2 in all_ridges[p1]:
                if v2 < 0: v1, v2 = v2, v1
                if v1 >= 0: continue

                t = points[p2] - site_p1
                t_unit = t / np.linalg.norm(t)
                n = np.array([-t_unit[1], t_unit[0]])

                # Direction sortante par rapport au centre des deux sites
                midpoint_sites = (site_p1 + points[p2]) / 2
                direction = n if np.dot(n, midpoint_sites - center) > 0 else -n
                
                far_point = vor.vertices[v2] + direction * radius
                new_region.append(len(new_vertices))
                new_vertices.append(far_point.tolist())

            # Tri CCW ancré sur le site
            coords = np.array([new_vertices[v] for v in new_region])
            angles = np.arctan2(coords[:, 1] - site_p1[1], coords[:, 0] - site_p1[0])
            
            # On trie et on assigne à l'index EXACT p1
            sorted_indices = np.argsort(angles)
            final_region = np.array(new_region)[sorted_indices].tolist()
            
            new_regions[p1] = final_region
            new_regions_coords[p1] = np.array(new_vertices)[final_region]

        return new_regions, new_vertices, vor.points, new_regions_coords
    
    # --- Cell Refinement and Repair (Obstacles and Non-Connex Components) ---
    def _create_total_obstacle_union(self) -> GeometryCollection:
        """
        Creates a single unified MultiPolygon/GeometryCollection representing 
        the total forbidden space from all individual obstacles.
        """
        obstacle_geometries = []
        
        for obs in self.obstacles:
            is_valid, p, reason = validate_obstacle_polygon(obs)
            
            if is_valid:
                obstacle_geometries.append(p)
            else:
                # OPTIONAL: You can print or log the reason for skipping an obstacle
                print(f"Skipping obstacle due to validation error: {reason}")
                pass
        
        if not obstacle_geometries:
            return GeometryCollection() 

        return unary_union(obstacle_geometries)

    def _intersect_and_refine_cells(self, sites: np.ndarray, new_regions_coords: list[np.ndarray]) -> list[np.ndarray]:
        """
        Intersects each Voronoi region with the bounding box and subtracts 
        the TOTAL obstacle geometry (self.total_obstacle_union) in a single step.
        
        NOTE: This version removes all aggressive buffering/cleaning to revert to 
        the base geometric operations.
        """
        
        tmp:list[Polygon] = [] # Memory for already processed non-connex components

        for i, region_coord in enumerate(new_regions_coords):

            # 1. Bounding box intersection
            # No buffer cleaning here
            poly = Polygon(region_coord).intersection(self.box)
            site_i = sites[i] 
            point = Point(site_i[0], site_i[1]).buffer(1e-7)

            # Check for validity after intersection with box
            if not poly.is_valid or poly.is_empty:
                new_regions_coords[i] = [] 
                continue

            # 2. Obstacle subtraction (Single difference)
            
            # Perform the single difference operation against the UNIFIED obstacle geometry
            if not self.total_obstacle_union.is_empty and poly.intersects(self.total_obstacle_union):
                poly = poly.difference(self.total_obstacle_union)
            
            # Check after difference
            if not poly.is_valid or poly.is_empty:
                new_regions_coords[i] = [] 
                continue


            # 3. Handle MultiPolygon/GeometryCollection (non-connex components)
            if isinstance(poly, (MultiPolygon, GeometryCollection)):
                
                # We still need to call unary_union, but without buffer, 
                # to convert GeometryCollection into MultiPolygon/Polygon if possible.
                # It might also help to merge components that are EXACTLY touching.
                poly = unary_union(poly.geoms)
                
                # Check the new type after unary_union
                if isinstance(poly, (MultiPolygon, GeometryCollection)):

                    # for g in poly.geoms: 
                    #     coords = np.array([p for p in (g.exterior.coords)]) 
                    #     plt.plot(coords[:,0], coords[:,1], alpha=1, color="blue") 
                    #     plt.scatter(site_i[0], site_i[1], s=10, alpha=1, color="red")
                    # plt.show()
                    
                    found_main = False
                    for k in range(len(poly.geoms)):
                        component = poly.geoms[k]
                        if point.intersects(component):
                        # if component.distance(point) < 1e-7:
                            # Main component (contains the site)
                            new_regions_coords[i] = [p for p in component.exterior.coords] 
                            found_main = True
                        else: 
                            # Non-connex component
                            is_already_in_list = any(component.equals(p) for p in tmp)
                            if not is_already_in_list:
                                tmp.append(component)
                                self.non_connex_union = self.non_connex_union.union(component)

                    if not found_main:
                        print("ISSUE : no main component identified")
                        new_regions_coords[i] = []
                
                elif poly.is_valid and not poly.is_empty:
                    new_regions_coords[i] = [p for p in poly.exterior.coords]

                else:
                    new_regions_coords[i] = []


            # 4. Single Polygon case (the main component)
            elif poly.is_valid and not poly.is_empty:
                new_regions_coords[i] = [p for p in poly.exterior.coords]
            
            # 5. Empty case
            else:
                new_regions_coords[i] = []


        return new_regions_coords

    def _repair_non_connex_components(self, sites: np.ndarray, new_regions_coords: list[np.ndarray]):
        """
        Assigns the non-connex components (which are currently unassigned regions) 
        to their closest main Voronoi cells.
        """
        tolerance = 1e-7
        non_connex_neighbors = {}
        corrected_new_regions_coords = new_regions_coords.copy()
        
        # 1. Map non-connex components to neighboring main cells
        non_connex_geoms = self.non_connex_union.geoms if isinstance(self.non_connex_union, (MultiPolygon, GeometryCollection)) else [self.non_connex_union]

        # for g in non_connex_geoms: 
        #     coords = np.array([p for p in (g.exterior.coords)]) 
        #     plt.plot(coords[:,0], coords[:,1], "blue") 
        # plt.show()

        for j, z in enumerate(non_connex_geoms):
            z_buffered = z.buffer(tolerance)
            for cell_id, region_coord in enumerate(new_regions_coords):
                region_poly = Polygon(region_coord)
                region_poly_buffered = region_poly.buffer(tolerance)

                if z_buffered.intersects(region_poly_buffered):
                    non_connex_neighbors.setdefault(j, []).append(cell_id)

        # 2. Sub-Voronoi decomposition and merging
        mods = {} # Store (cell_id, unified_polygon) for final updates
        
        for j, z in enumerate(non_connex_geoms):
            if j not in non_connex_neighbors: continue # Skip if no neighbors found

            neighbors = non_connex_neighbors[j]
            subset_site = sites[neighbors]
            
            # Add dummy points if fewer than 4 sites (required for scipy.spatial.Voronoi)
            if len(subset_site) < 4:
                N = 4 - len(subset_site)
                xmin, xmax, ymin, ymax = self.bbox
                rng = np.random.default_rng(seed=abs(hash(str(subset_site.tobytes()))) % (2**31))
                dummy_points = rng.uniform(low=(5*xmax, 5*xmax), high=(6*xmax, 6*xmax), size=(N, 2))
                subset_site = np.vstack([subset_site, dummy_points])

            # Compute bounded Voronoi for the subset of sites
            subvor_regions, subvor_vertices, subvor_sites, subvor_region_coords = self._bounded_vor(subset_site) 
            # self._debug_plot(subvor_region_coords, subvor_sites, "final", save=False)

            # Intersect sub-Voronoi cells with the non-connex component (z)
            for i, region_coords in enumerate(subvor_region_coords):
                poly = Polygon(region_coords)
                poly = z.intersection(poly)
                if poly.area > 0: 
                    subvor_region_coords[i] = [p for p in poly.exterior.coords]

            # Unify sub-cells with their corresponding main cells
            for i, sub_region in enumerate(subvor_region_coords): 
                sub_cell = Polygon(sub_region).buffer(tolerance)
                subcell_site = subvor_sites[i] 

                for cell_id in neighbors: 
                    cell_site = sites[cell_id]

                    # Match sites based on coordinates (assuming sub_sites correspond to main sites)
                    if np.linalg.norm(subcell_site - cell_site) < tolerance:

                        cell = Polygon(new_regions_coords[cell_id]).buffer(tolerance)
                        union = sub_cell.union(cell)

                        # if isinstance(union, MultiPolygon):
                        #     for g in union.geoms: 
                        #         coords = np.array([p for p in (g.exterior.coords)]) 
                        #         print(g)
                        #         plt.fill(coords[:,0], coords[:,1], alpha=0.4) 

                        #union = union.buffer(-1e-9) # Clean buffer operation
                        if isinstance(union, Polygon):
                            if cell_id in mods.keys():
                                last_union:Polygon = mods[cell_id] 
                                mods[cell_id] = last_union.union(union) 
                            else: 
                                mods[cell_id] = union
                        else: 
                            print("MULTI POLYGON ISSUE !")
                        

            #plt.show()
                  
        # Apply updates
        for (cell_id, union) in mods.items(): 
            corrected_new_regions_coords[cell_id] = np.array([p for p in union.exterior.coords])

       

        return corrected_new_regions_coords

    # --- Build Functions ---

    def build_voronoi(self, points:np.ndarray, save:bool=False, debug:bool=True) -> None:
        """ 
        The main function to build the extended, bounded, and obstacle-aware Voronoi diagram.

        points: (N,2) array. Site points. (N>=4 recommended for stability)
        save: bool. Save figures (if debug=True).
        debug: bool. Plot intermediate and final steps.
        """ 

        # 1. Compute Bounded Voronoi
        new_regions, new_vertices, sites, new_regions_coords = self._bounded_vor(points)
        if debug: self._debug_plot(new_regions_coords, sites, "bounded", False, save) 

        # 2. Intersect with Bounding Box and Obstacles
        new_regions_coords = self._intersect_and_refine_cells(sites, new_regions_coords)
        if debug: self._debug_plot(new_regions_coords, sites, "nc", True, save)

        # 3. Repair Non-Connex Components
        corrected_new_regions_coords = self._repair_non_connex_components(sites, new_regions_coords)
        if debug: self._debug_plot(corrected_new_regions_coords, sites, "final", save=save)

        # 4. Store Final Data
        self._store_data(sites, corrected_new_regions_coords)

    def build_simple_voronoi(self, points:np.ndarray, save:bool=False, debug:bool=True) -> None:
        """ 
        Builds a simple bounded Voronoi diagram without obstacle subtraction or non-connex component repair.
        """ 
        new_regions, new_vertices, sites, new_regions_coords = self._bounded_vor(points)
        if debug: self._debug_plot(new_regions_coords, sites, "bounded", False, save) 
        self._store_data(sites, new_regions_coords, simple=True)

    def _store_data(self, sites: np.ndarray, final_regions_coords: list[np.ndarray], simple: bool = False) -> None:
        # Reset records
        self.cell = {}
        self.sites = {}
        self.vertices = {}
        self.neighbors = {}
        self.edges = {}

        # 1. Initialize Cell and Site Records
        for id_cell, cell_coords in enumerate(final_regions_coords):
            simplified_coords = remove_almost_collinear_points(cell_coords)
            if len(simplified_coords) < 3: 
                continue
                
            polygon = Polygon(simplified_coords)
            intersection = polygon.intersection(self.convex_hull)

            # ... dans ta boucle de _store_data ...
            polygon = Polygon(simplified_coords)
            self.cell[id_cell] = {
                "site_id" : id_cell, 
                "geometry_ids" : [], 
                "geometry_coords" : simplified_coords,
                "area" : intersection.area if not simple else polygon.area
            }

            self.sites[id_cell] = sites[id_cell]
        self.sites["all"] = np.asarray(sites)

        # 2. Map Vertices and Store IDs using KDTree
        all_coords_list = []
        cell_point_counts = []
        
        # On aplatit tout pour traiter en bloc
        for id_cell in self.cell:
            coords = self.cell[id_cell]["geometry_coords"]
            all_coords_list.extend(coords)
            cell_point_counts.append((id_cell, len(coords)))

        if not all_coords_list:
            return

        all_coords_arr = np.array(all_coords_list)
        tolerance = 1e-7
        
        # Create KDTree and remove redundants
        full_tree = KDTree(all_coords_arr)
        groups = full_tree.query_ball_tree(full_tree, r=tolerance)

        # Unique Id association
        v_id_counter = 0
        
        node_to_unique = np.full(len(all_coords_arr), -1, dtype=int)
        
        for i, group in enumerate(groups):
            if node_to_unique[i] == -1: # Si ce point n'a pas encore d'ID unique
                node_to_unique[group] = v_id_counter
                self.vertices[v_id_counter] = all_coords_arr[i]
                v_id_counter += 1

        # Redistribution des IDs dans les cellules
        cursor = 0
        for id_cell, count in cell_point_counts:
            self.cell[id_cell]["geometry_ids"] = node_to_unique[cursor : cursor + count].tolist()
            cursor += count

        # 3. Simplify Geometry IDs and Coordinates
        for id_cell, cell in self.cell.items(): 
            geo = cell["geometry_ids"] 
            if not geo: continue 
                
            # Suppression des doublons consécutifs (ex: [1, 2, 2, 3, 1] -> [1, 2, 3, 1])
            L = [geo[i] for i in range(len(geo)) if i == 0 or geo[i] != geo[i-1]]
            
            cell["geometry_ids"] = L 
            cell["geometry_coords"] = np.array([self.vertices[i] for i in L])

        # 4. Store Neighbors and Edges
        for i, region_1 in self.cell.items():
            r1_ids = region_1["geometry_ids"]
            for j, region_2 in self.cell.items(): 
                if i < j:
                    shared_v = find_segment(r1_ids, region_2["geometry_ids"])
                    if shared_v: 
                        self.neighbors.setdefault(i, []).append(j) 
                        self.neighbors.setdefault(j, []).append(i) 
                        self.edges[(i, j)] = (shared_v[0], shared_v[1])

        # 5. Initialize the KDTree for efficient location queries
        self.polygons_list = []
        self.poly_to_cell_id = []

        for id_cell, cell in self.cell.items():
            poly = Polygon(cell["geometry_coords"])
            self.polygons_list.append(poly)
            self.poly_to_cell_id.append(id_cell)

        # L'index spatial STRtree est très performant et supporte le pickle
        self.spatial_index_poly = STRtree(self.polygons_list)

    # --- Request Functions ---

    def get_neighbor(self, region_id:int) -> list[int]: 
        """ Returns the list of region neighbors. """
        return self.neighbors.get(region_id, [])
    
    def get_edges(self, region_id:int) -> list: 
        """ Returns the list of edges associated to a region (vertex IDs). """
        return [self.edges[(region_id, n)] for n in self.get_neighbor(region_id)]
    
    def get_edges_coordinates(self, region_id:int) -> list: 
        """ Returns the edges coordinates associated to a region. """
        return [(self.vertices[v1], self.vertices[v2]) for v1, v2 in self.get_edges(region_id)]

    def locate(self, query_point: tuple[float, float]) -> int | None:
        from shapely.geometry import Point
        p = Point(query_point)
        indices = self.spatial_index_poly.query(p, predicate="intersects")

        if indices.size > 0:
            return int(self.poly_to_cell_id[indices[0]])

        return None


    def get_crossed_regions(self, start: np.ndarray, end: np.ndarray):
        """
        Traces the regions (Voronoi cells) crossed by a straight-line path from `start` to `end`.
        Returns the points of intersection and the sequence of crossed region IDs.
        
        The complex geometric ray tracing logic for segment intersections is maintained.
                """
        # The complex path-finding logic is preserved here.

        # Parameters
        epsilon = 1e-6
        max_iter = 1000

        # Initialize
        start_site_id = self.locate(start)
        end_site_id = self.locate(end)

        region_crossed = [start_site_id]
        point_of_interest = [start]
        current_region = start_site_id

        segment_path = LineString([start, end])

        count = 0

        while current_region != end_site_id and count < max_iter:
            neighbors = self.get_neighbor(current_region)

            found_next = False
            dmin = np.inf
            nmin = None
            poi = None

            for n in neighbors:
                if n in region_crossed:
                    continue

                a, b = self.edges.get((current_region, n), (None, None))
                if a is None or b is None: continue # Should not happen if data is stored correctly

                p1, p2 = self.vertices[a], self.vertices[b]

                edge_segment = LineString([p1, p2])
                intersection = segment_path.intersection(edge_segment)

                if not intersection.is_empty and intersection.geom_type == 'Point':
                    # Exact intersection
                    p = np.array([intersection.x, intersection.y], dtype=np.float32)

                    point_of_interest.append(p)
                    region_crossed.append(n)
                    current_region = n
                    found_next = True
                    break
                else:
                    # Fallback: keep closest edge point as candidate
                    for p in (p1, p2):
                        d = segment_path.distance(Point(p))
                        if d < dmin:
                            dmin = d
                            poi = p
                            nmin = n

            # Use fallback if no intersection was detected
            if not found_next and nmin is not None:
                if dmin < epsilon: 
                    point_of_interest.append(np.array(poi, dtype=np.float32))
                    region_crossed.append(nmin)
                    current_region = nmin
                else:
                    # Reraise the original error with more context
                    raise RuntimeError(
                        f"Could not find valid transition from current region {current_region} "
                        f"to end site region {end_site_id}; geometry likely problematic. The crossed regions are {region_crossed}. The start-end couple is {start}-{end}"
                    )

            count += 1

        if count >= max_iter:
            raise RuntimeError("Exceeded maximum number of iterations while traversing regions.")

        point_of_interest.append(end)

        return point_of_interest, region_crossed

    def get_threshold(self, area:float, thr_factor:float=1.0) -> dict:
        """ 
        Calculates the maximum number of agents that can 'fill' a Voronoi region 
        based on the region's area relative to a typical agent area. 
        It uses the disk packing ratio ($\pi/\sqrt{12}$) for estimation. 
        """

        packing_ratio = np.pi/np.sqrt(12)
        thresholds = {}
        for cell_id, data in self.cell.items(): 
            zone_area = data["area"]
            # Max 1 is always accepted
            thresholds[cell_id] = max(
                np.floor(packing_ratio * (zone_area / area) * thr_factor), 1) 
        
        return thresholds

    def compute_density(self, agent_area, trajectories: np.ndarray, actives: np.ndarray):
        num_agents, num_steps, _ = trajectories.shape
        counts = {id_cell: np.zeros(num_steps) for id_cell in self.cell.keys()}
        density_per_cell = {id_cell: agent_area / self.cell[id_cell]["area"] for id_cell in self.cell.keys()}

        for t in range(num_agents):
            active = actives[t]
            for step in range(num_steps):
                if not active[step]:
                    continue
                cell_id = self.locate(trajectories[t, step])
                if cell_id is not None and cell_id in counts:
                    counts[cell_id][step] += density_per_cell[cell_id]

        return counts

    def compute_count(self, trajectories: np.ndarray, actives: np.ndarray):
        """Returns agent count per Voronoi cell per timestep.

        Same structure as compute_density but accumulates integer counts rather
        than area fractions — intended for overdensity metrics that compare
        directly against the LP capacity thresholds from get_threshold().
        """
        num_agents, num_steps, _ = trajectories.shape
        counts = {id_cell: np.zeros(num_steps) for id_cell in self.cell.keys()}

        for t in range(num_agents):
            active = actives[t]
            for step in range(num_steps):
                if not active[step]:
                    continue
                cell_id = self.locate(trajectories[t, step])
                if cell_id is not None and cell_id in counts:
                    counts[cell_id][step] += 1.0

        return counts

    def count(self, trajectories:np.ndarray, weights:np.ndarray):
        """ Returns the density of each voronoi cell through time. """

        def locate_trajectory(trajectory:np.ndarray): 
            return [self.locate(p) for p in trajectory]
        
        cell_ids = [locate_trajectory(trajectory) for trajectory in trajectories] 

        count = {}
        for cell_id in self.cell.keys(): 
            count[cell_id] = np.zeros(trajectories.shape[1]) 

        for k, presence_list in enumerate(cell_ids): 
            
            s = np.array(presence_list) 
            diffs = np.diff(s) 
            non_null = np.where(diffs != 0)[0]

            if len(non_null)>0:
                first_move = non_null[0]+1 
                last_move = non_null[-1]
            else: 
                first_move = 0
                last_move = len(s)

            for i, cell_id in enumerate(presence_list): 
                if last_move > i >= first_move: 
                    count[cell_id][i] += weights[k]

        return count 


    # --- Plotting Functions ---

    # (Plotting functions are mostly preserved for visualization)

    def plot(self): 
        """ Plots the final extended Voronoi diagram. """
        plt.figure(figsize=(10,10))
        
        xmin, xmax, ymin, ymax = self.bbox
        xl, yl = xmax - xmin, ymax - ymin
        
        for obs in self.obstacles: 
            plt.fill(obs[:,0], obs[:,1], color="gray", alpha=0.6)
        
        for id_cell, cell in self.cell.items():
            data = cell["geometry_coords"]
            plt.fill(*zip(*data), alpha=0.4)
            plt.plot(self.sites[id_cell][0], self.sites[id_cell][1], 'ro', markersize=3)

        x, y = self.convex_hull.exterior.xy
        plt.fill(x, y, facecolor="red", edgecolor="black", alpha=0.2, label="Convex Hull")

        plt.title("Extended Voronoi Diagram")
        plt.axis('equal')
        plt.xlim((xmin-xl/100,xmax+xl/100))
        plt.ylim((ymin-yl/100,ymax+yl/100))
        plt.xlabel("X")
        plt.ylabel("Y")
        plt.show()

    def _debug_plot(self, cells:list, sites:list, suffix:str, plot_non_connex:bool=False, save:bool=False): 
        """ Debug plotting function for intermediate steps. """ 
        plt.figure(figsize=(10,10))
        
        xmin, xmax, ymin, ymax = self.bbox
        xl, yl = xmax - xmin, ymax - ymin
        
        for cell in cells:
            plt.fill(*zip(*cell), alpha=0.4)
            plt.plot(*zip(*cell), "black")

        # Plot obstacles (optional, depends on self.obstacles structure)
        # for obs in self.obstacles: 
        #    plt.fill(obs[:,0], obs[:,1],"gray", alpha=0.6) 

        plt.plot(sites[:, 0], sites[:, 1], 'ro', markersize=3)

        if plot_non_connex: 
            non_connex_geoms = self.non_connex_union.geoms if isinstance(self.non_connex_union, (MultiPolygon, GeometryCollection)) else [self.non_connex_union]
            for p in non_connex_geoms: 
                if not p.is_empty:
                    polygon = p.exterior.coords
                    plt.fill(*zip(*polygon), alpha=0.4, color="red", hatch="//") 
                    plt.plot(*zip(*polygon), color="black")

        plt.title(f"Voronoi Diagram - {suffix}")
        plt.axis('equal')
        plt.xlim((xmin-xl/100,xmax+xl/100))
        plt.ylim((ymin-yl/100,ymax+yl/100))
        plt.xlabel("X")
        plt.ylabel("Y")

        if save: 
            # Placeholder for saving
            pass
        else: 
            plt.show()
