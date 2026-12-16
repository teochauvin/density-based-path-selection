import numpy as np 
from itertools import islice
import networkx as nx
import seaborn as sns
import pandas as pd
from time import time

# from . import cgal_triangulation_pybind as ct
from .functions import * 
from .lp_problem import * 
from .plots import dbps_plot_solution

from .. import visibility  # relative import 
from . import raystar_py

def plot_visibility_graph(vg, obstacles=None, path=None, figsize=(8,8), show=True):
    """
    Plot visibility graph and obstacles.
    
    Parameters:
        vg: VisibilityGraph object with .vertices and .adjacency
        obstacles: list of polygons (each polygon is list of (x,y) tuples)
        figsize: figure size
        show: whether to call plt.show()
    """
    fig, ax = plt.subplots(figsize=figsize)
    
    # Plot obstacles
    if obstacles is not None:
        for poly in obstacles:
            xs, ys = zip(*poly)
            ax.fill(xs + (xs[0],), ys + (ys[0],), color='lightgray', alpha=0.5)

    if path is not None: 
        for i in range(len(path)-1): 
            plt.plot([path[i][0], path[i+1][0]], [path[i][1], path[i+1][1]], "red")
     
    # Plot edges of the visibility graph
    n = len(vg.vertices)
    for i in range(n):
        for j in range(i+1, n):
            if vg.adjacency[i][j] < float('inf'):
                x0, y0 = vg.vertices[i].x, vg.vertices[i].y
                x1, y1 = vg.vertices[j].x, vg.vertices[j].y
                ax.plot([x0, x1], [y0, y1], color='blue', linewidth=0.8, alpha=0.7)
    
    # Plot vertices
    xs = [v.x for v in vg.vertices]
    ys = [v.y for v in vg.vertices]
    ax.scatter(xs, ys, color='red', s=20, zorder=5)
    
    ax.set_aspect('equal')
    ax.grid(True)
    if show:
        plt.show()

def as_nx_graph(vg):

    vgraph = nx.DiGraph() 

    n = len(vg.vertices)
    for i in range(n):
        vgraph.add_node(i, point=np.array((vg.vertices[i].x, vg.vertices[i].y)))

        for j in range(i+1, n):
            if vg.adjacency[i][j] < float('inf'):
                x0, y0 = vg.vertices[i].x, vg.vertices[i].y
                x1, y1 = vg.vertices[j].x, vg.vertices[j].y
                d = math.sqrt((x0-x1)**2 + (y0-y1)**2) 

                vgraph.add_edge(i,j, weight=d) 
                vgraph.add_edge(j,i, weight=d)  

    return vgraph 

class DBPS: 
    """
        Density Based Path Selection that uses GeoFences as a way to navigate through the environment. 
    """

    def __init__(self, 
                obstacle_coords:list[np.ndarray],
                non_inflated_obstacles: list[np.ndarray], 
                vertices:np.ndarray,
                start_points: np.ndarray, 
                goal_points:np.ndarray,
                start_times: np.ndarray,  
                nominal_velocity:float,
                buffer_size:float,
                time_uncertainty:float
                ):
        """ 
            Instanciate a DBPS class. 

            Attribute:
            ----------
            obstacle_coords : list np.ndarray
                The environment obstacle coordinates in which the simulation takes place.
            non_inflated_obstacles : list np.ndarray 
                The environment non inflated coordinates in which the simulation takes place.
            vertices : np.ndarray
                The vertices of the obstacles.
            start_points: np.ndarray
                The array of starting positions. 
            goal_points : np.ndarray
                The goal points of the agents.
            start_times: np.ndarray 
                Estimated departure time for each agent. 
            nominal_velocity: float
                The reference velocity value. 
            buffer_size : float
                The buffer size of the environment. 
        """

        self.goals = goal_points
        self.obstacles = obstacle_coords
        self.non_inflated_obstacles = non_inflated_obstacles
        self.start_times = start_times
        self.starts = start_points
        self.nominal_velocity = nominal_velocity
        self.buffer_size = buffer_size
        self.C = 100
        self.time_uncertainty = time_uncertainty

        # Init the voronoi diagram 
        t0 = time()
        self.vor = Extended_voronoi((-buffer_size, buffer_size, -buffer_size, buffer_size), self.non_inflated_obstacles)
        self.vor.build_voronoi(vertices, save=False, debug=False) 
        t1 = time()
        print(f"Voronoi decomposition [OK] -> {(t1-t0)*1000}ms")
        #self.vor.plot()

        # --- Get the triangular decomposition 
        # self.td = TriangularDec(self.non_inflated_obstacles, buffer_size, -buffer_size, buffer_size, -buffer_size) 
        # print("Triangular decomposition [OK]") 
        # self.td.plot()

        # --- Temporary : get the visibility graph 
        # self.v_graph = visibility.build_visibility_graph(self.non_inflated_obstacles, 0.5)
        # plot_visibility_graph(self.v_graph, self.non_inflated_obstacles, [])
        # print("vg computed")

    def find_paths_on_vgraph(self, agents, N_agents, K_paths):
        """
        Docstring for find_paths_on_vgraph
        
        :param self: Description
        :param agents: Description
        :param N_agents: Description
        :param K_paths: Description
        """

        # Initialize the K paths and associated lengths 
        all_paths = {} 
        all_funnels = {}
        all_unsorted_paths = {}
        all_orientations = {}
        lengths = np.zeros(shape=(N_agents, K_paths)) 

        # The original vgraph 
        vgraph = as_nx_graph(self.v_graph)
        n = len(vgraph.nodes)
        
        # --- Find the paths ---
        for local_id, id_agent in enumerate(agents):
            
            # Tmp list 
            found_paths = [] 
            found_orientations = []

            # Estimated start time, start and goal (missions)
            start_time = self.start_times[id_agent]
            s = self.starts[id_agent] 
            g = self.goals[id_agent]

            # add start and goal nodes 
            vgraph.add_node(n+2*local_id, point=s) 
            vgraph.add_node(n+2*local_id+1, point=g)

            # add edges 
            for node, data in vgraph.nodes(data=True): 
                point = data['point']
                if node < n and visibility.is_visible(point, s, self.non_inflated_obstacles): 
                    d = math.sqrt((s[0]-point[0])**2 + (s[1]-point[1])**2) 
                    vgraph.add_edge(n+2*local_id, node, weight=d) # start point

                if node < n and visibility.is_visible(point, g, self.non_inflated_obstacles): 
                    d = math.sqrt((g[0]-point[0])**2 + (g[1]-point[1])**2) 
                    vgraph.add_edge(node, n+2*local_id+1, weight=d) # goal point

            # Yen's algorithm version through nx. O(KN^3)
            paths_ids = list(islice(nx.shortest_simple_paths(vgraph, n+2*local_id, n+2*local_id+1, weight='weight'), K_paths))

            # --- Find the shorest path in each funnel associated to the current agent --- 
            for k, p in enumerate(paths_ids): 
                real_path = [vgraph.nodes[id]['point'] for id in p]
                found_paths.append(np.array(real_path)) 
  

            # Store found paths  
            all_unsorted_paths[local_id] = found_paths

            # Compute the lengths of each path and store them 
            l = compute_lengths(found_paths) 
            lengths[local_id, :] = l

            # Store paths with their respective lenghts and sort on lenghts 
            all_paths[local_id] = list(zip(found_paths, l))                 
            # all_funnels[local_id] = list(zip(paths_ids, l))                 
            # all_orientations[local_id] = list(zip(found_orientations, l))   
            all_paths[local_id] = sorted(all_paths[local_id], key=lambda x: x[1])
            # all_funnels[local_id] = sorted(all_funnels[local_id], key=lambda x: x[1])
            # all_orientations[local_id] = sorted(all_orientations[local_id], key=lambda x:x[1])
            lengths.sort(axis=1)

        return all_paths, all_funnels, all_unsorted_paths, all_orientations, lengths 

    # RAYSTAR VERSION 
    def find_paths_raystar(self, agents, N_agents, K_paths):
        """
        Computes, for each agent, the K non homotopic shortest paths using Ray*. 

        Parameter:
        ----------
        agents: np.ndarray
            The array of considered agents 
        N_agents: int 
            The number of agents in the agents array. 
        K_paths: int 
            The number of desired paths 

        Return
        ------
        all_paths: dict : local_id:int-> paths:list[np.ndarray]
            The K sorted paths of each agents. 
        orientations: dict : local_id:int -> orientations list[np.ndarray] 
            The orientations of each paths 
        
        """

        t0 = time()

        all_paths = {} 
        all_orientations = {}
        lengths = np.zeros(shape=(N_agents, K_paths)) 

        # Map 
        map = raystar_py.PyMap(self.obstacles) 
        snpp_solver = raystar_py.PySNPP_Solver() 

        # --- Find the paths ---
        for local_id, id_agent in enumerate(agents):
            
            # Tmp list 
            found_paths = [] 
            found_orientations = []

            # Estimated start time, start and goal (missions)
            start_time = self.start_times[id_agent]
            s = self.starts[id_agent] 
            g = self.goals[id_agent]

            snpp_solver.compute(map, s, g, K_paths)
            found_paths = snpp_solver.get_paths() 
            found_orientations = snpp_solver.get_left_turns()

            print("[RAYSTAR] size comparison : ", len(found_paths), len(found_orientations))

            # Compute the lengths of each path and store them 
            l = compute_lengths(found_paths) 
            lengths[local_id, :] = l

            all_paths[local_id] = sorted(zip(found_paths, l), key=lambda x: x[1])
            all_orientations[local_id] = sorted(zip(found_orientations, l), key=lambda x: x[1])

        lengths.sort(axis=1)

        t1 = time()
        print(f"Alternative paths computed : method RAYSTAR [OK] -> {(t1-t0)*1000}ms")

        return all_paths, all_orientations, lengths

    def optimize(self,
                agents:np.ndarray,
                all_paths:dict,
                all_orientations:dict,
                lengths:np.ndarray,
                available_paths:np.ndarray,
                functions:dict,
                sim_time:float,
                separation:float,
                thr:float,
                N_agents:int,
                K_paths:int,
                method:str = "LP",
                plot:bool = False):
        """
        Compute the solution of the optimisation problems. 

        Parameter:
        ----------
        sim_time:float 
            The simulation reference time (s)
        separation:float
            The separation between two agents
        thr:float 
            The capacity threshold to consider on each cell
        K_paths:int 
            The number of path for each agent
        method:str
            The optimisation problem to solve (LP, ILP, etc.)
        """

        # The new code to generate timelines
        timelines = build_timelines_from_dublin_curves(
            voronoi=self.vor, 
            functions=functions, 
            start_times=self.start_times, 
            sim_time=sim_time, 
            nominal_velocity=self.nominal_velocity, 
            dl=3.0,
            uncertainty=self.time_uncertainty)

        # --- Threshold ---
        # The number of agents accepted in each voronoi region. 
        safety_area = np.pi*separation**2
        thresholds = self.vor.get_threshold(safety_area, thr)

        # --- Find the solution of the optimisation problem --- 
        try: 

            # All the optimisation problem variants 
            # Solution is the matrix (agent, paths) 
            # The optimal value is the cost value at optimum. 

            t0 = time()

            if method == "LP":
                solution, opt_value = LP_problem_unconstrained(N_agents, K_paths, timelines, thresholds, lengths, self.C)
            elif method == "ILP":
                solution, opt_value = ILP_problem_unconstrained(N_agents, K_paths, timelines, thresholds, lengths, self.C) 
            elif method == "Uniform": 
                solution, opt_value = uniform_problem(N_agents, K_paths, available_paths, timelines, thresholds, lengths, self.C)
            elif method == "PathLength": 
                solution, opt_value = path_length_problem(N_agents, K_paths, available_paths, timelines, thresholds, lengths, self.C)
            elif method == "SP": 
                solution, opt_value = shortest_path_problem(N_agents, K_paths, available_paths, timelines, thresholds, lengths, self.C)

            # Not sure to keep them 
            elif method == "LPslack":
                solution, opt_value = LP_slack_problem(N_agents, K_paths, timelines, thresholds, lengths, self.C)
            elif method == "ILPslack":
                solution, opt_value = ILP_slack_problem(N_agents, K_paths, timelines, thresholds, lengths, self.C) 
            elif method == "ILPpolarization":
                solution, opt_value = ILP_problem_polarization(N_agents, K_paths, timelines, thresholds, lengths, self.C)
            else: 
                raise ValueError("Unknown method for optimization. " \
                "Choose between 'LP', 'ILP', 'LPslack', 'ILPslack', 'Uniform' or 'PathLength'.")

            t1 = time() 
            print(f"Optimisation problem solved : method {method} [OK] -> {(t1-t0)*1000}ms") 
            
            # Solution post-processing
            matrix = np.asarray(solution)
            matrix = np.where(matrix < 0, 0, matrix) 

            # Evaluate solution
            total_cost, distance_cost, slack_cost = evaluate_solution(matrix, lengths, thresholds, timelines, self.C)

            # Change local ids to global ids
            # NOTE: Local ids and global ids are the same in this version.
            # The code remains because I'm still considering to change how it works 
            # to consider agents have limited knowledge of what will happen next
            # in term of flight plans (who's gonna start and from what position ?) 

            solution_dict = {}
            for local_id, id_agent in enumerate(agents):
                solution_dict[id_agent] = matrix[local_id,:].tolist()

            path_dict = {}
            for local_id, id_agent in enumerate(agents):
                path_dict[id_agent] = all_paths[local_id]

            orientation_dict = {} 
            for local_id, id_agent in enumerate(agents): 
                orientation_dict[id_agent] = all_orientations[local_id]

            # funnel_dict = {} 
            # for local_id, id_agent in enumerate(agents): 
            #     funnel_dict[id_agent] = all_funnels[local_id]

            if plot:
                dbps_plot_solution(
                    path_dict,
                    solution_dict,
                    opt_value,
                    self.obstacles,
                    np.empty(shape=(0, 2)),
                    self.starts,
                    self.goals,
                    self.buffer_size)


            # make sure impossible paths have pro
            N,K = matrix.shape

            # Write result 
            result = {
                "K_paths": K_paths, 
                # "funnels":funnel_dict,
                "paths": path_dict, 
                "orientations" : orientation_dict, 
                "thr": thr, 
                "solution": solution_dict, 
                "opt_value": total_cost,
                "opt_value_distance": distance_cost,
                "opt_value_slack": slack_cost,
                "density_thresholds" : thr
            }

            return result
            
        except Exception as e: 

            # Print error 
            print("Error: ",e)

            # Write result 
            result = {
                "K_paths": K_paths, 
                # "funnels": {}, 
                "paths": None, 
                "orientations": None, 
                "thr": thr, 
                "solution": None, 
                "opt_value": None,
                "opt_value_distance": None,
                "opt_value_slack": None,
                "thresholds" : thresholds
            }

            return result
        
    # ================================== PLOT FUNCTIONS ===========================================
    def plot_funnels(self, funnels):

        plt.figure(figsize=(10, 10))
        for fun in funnels: 
            for z in fun: 
                RT, LT, LB, RB = self.faces[z]["geo"] 

                # Plot trapezoid
                plt.fill([RT[0], LT[0], LB[0], RB[0], RT[0]], 
                         [RT[1], LT[1], LB[1], RB[1], RT[1]], 
                         alpha=0.2, edgecolor='black', linewidth=0.5)
                
            for obs in self.obstacles: 
                plt.fill(obs[:,0], obs[:,1], color='black', alpha=0.5, edgecolor='black', linewidth=0.5)

            plt.show()

    def plot_paths(self, paths:dict):
        """ PLot found paths""" 

        for obs in self.obstacles: 
            plt.fill(obs[:,0], obs[:,1], color='black', alpha=0.5, edgecolor='black', linewidth=0.5)

        # plot them all 
        # for agent_id, value in paths.items(): 
        #     for path, l in value: 
        #         plt.plot(path[:,0], path[:,1], "red", alpha=0.8, linewidth=1.0) 

        
        # just last id 
        value = paths[len(paths)-1] 
        for path, l in value: 
            plt.plot(path[:,0], path[:,1], "red", alpha=0.8, linewidth=1.0)
        plt.show() 







