from .pv_controller import PreferredVelocityController
from . import visibility  # relative import
from .dbps import *
from .curves import *

from typing import List, Tuple, Dict
import math
from time import time 
import numpy as np
from matplotlib import pyplot as plt
from dataclasses import dataclass


def solve_quartic(a, b, c, d, e):
    return np.roots([a, b, c, d, e])


@dataclass
class Solution:
    K_paths: int
    N_agents: int
    paths: Dict  # key : (i,k) -> value : dubins curve
    funnels: List
    orientations: List
    solutions: List
    thresholds: float


class DBPS_NGVF_Guidance(PreferredVelocityController):
    """
    Computes the solution using DBPS algorithm.
    Guidance through Normalized GVF algorithm over C2 curves.
    """

    def __init__(
        self,
        geometries: List,
        vertices: List,
        starts: List[Tuple[float, float]],
        goals: List[Tuple[float, float]],
        start_times: List[float],
        reference_speed: float,
        buffer_size: float,
        K_paths: int,
        separation_radius: float,
        density_threshold: float,
        time_uncertainty: float,
        method: str = "LP",
    ):
        """
        DOCME
        """

        # --- Init ---
        inflated_geometry = visibility.inflate_geometry(
            [list(zip(geom[0]["x"], geom[0]["y"])) for geom in geometries],
            2*separation_radius + 1e-5,
        )
        self.obstacles: List[np.ndarray] = [
            np.asarray(geom) for geom in inflated_geometry
        ]
        self.non_inflated_obstacles: list[np.ndarray] = [
            np.asarray(list(zip(geom[0]["x"], geom[0]["y"]))) for geom in geometries
        ]
        self.vertices = np.array(
            [pt for sublist in vertices for pt in sublist], dtype=float
        )
        self.starts = np.asarray(starts)
        self.goals = np.asarray(goals)
        self.start_times = np.asarray(start_times)
        self.reference_velocity = reference_speed
        self.buffer_size = buffer_size
        self.safety_radius = separation_radius
        self.K_paths = K_paths
        self.N_agents = len(starts)
        self.density_threshold = density_threshold
        self.method = method

        self.dbps = None
        self.time_uncertainty = time_uncertainty

        self.optimisation_duration = 0.0 

        # memory
        self.paths = []
        self.paths_ids = []
        self.orientations = []
        self.selected_funnels = []
        self.memory = {}
        self.result = None
        self.solution = None

        # GVF
        self.w = {}
        self.functions = {}
    
    def __repr__(self): 
        print("\nDBPS NGVF Controller") 
        
    def compute_paths(
        self, simulation_time: float, sample_seed: int, solution: Solution = None
    ):
        """
        Find the path for each agent.

        Parameter:
        ----------
        simulation_time: float
            The variable that represents the time in the simulation reference frame.
        solution: Solution
            If a solution has already been computed, you can reuse it instead of solving the optimisation problem.
        """

        # Set the sample seed
        np.random.seed(sample_seed)

        # No solution, run the optimization problem
        if not solution:

            # Initilize Density Based Paths Selector
            self.dbps = DBPS(
                self.obstacles,
                self.non_inflated_obstacles,
                self.vertices,
                self.starts,
                self.goals,
                self.start_times,
                self.reference_velocity,
                self.buffer_size,
                self.time_uncertainty,
            )

            print("DBPS initialized")

            agents = np.arange(self.N_agents)
            N_agents = agents.shape[0]
            available_paths = np.zeros(shape=(self.N_agents, self.K_paths))

            # Get paths from planning
            # planning = self.dbps.find_paths(agents, self.N_agents, self.K_paths)
            # planning = self.dbps.find_paths_on_vgraph(agents, self.N_agents, self.K_paths)
            # all_paths, all_funnels, all_unsorted_paths, all_orientations, lengths = planning

            all_paths, all_orientations, lengths = self.dbps.find_paths_raystar(
                agents, self.N_agents, self.K_paths
            )

            print("Alternative paths found")

            # --- Check which paths are actually available ---
            for local_id, id_agent in enumerate(agents):
                for k in range(self.K_paths):
                    if np.any([x is None for x in all_paths[local_id][k][0]]):
                        available_paths[id_agent, k] = 0
                    else:
                        available_paths[id_agent, k] = 1

            # plans
            # self.plot_plan_agent_i(all_paths)
            # self.plot_planning(all_paths)

            # Get curves
            self.compute_curves(all_paths, all_orientations)
            # self.plot_curves()

            print("Curves computed")

            # Solve the optimization problems (on curves)
            t0 = time()
            self.result = self.dbps.optimize(
                agents,
                all_paths,
                all_orientations,
                lengths,
                available_paths,
                self.functions,
                simulation_time,
                self.safety_radius,
                self.density_threshold,
                self.N_agents,
                self.K_paths,
                method=self.method,
            )
            t1 = time()
            self.optimisation_duration = t1-t0 

            print("Optimization done")

            # --- DEBUG: plot sampling based methods data
            # self.dbps.compare_method_by_sampling(sim_time, self.safety_radius, self.density_threshold, self.K, debug=False)

            # Save the sampled planning informations
            self.solution = Solution(
                K_paths=self.K_paths,
                N_agents=len(self.result["solution"]),
                paths=self.functions,
                funnels=[],  # self.result["funnels"],
                orientations=self.result["orientations"],
                solutions=self.result["solution"],
                thresholds=self.result["density_thresholds"],
            )

            # --- Init paths ---
            paths = self.solution.paths
            funnels = self.solution.funnels
            solutions = self.solution.solutions
            orientations = self.solution.orientations
            K_paths = self.solution.K_paths

            # --- Sample a solution ---
            for i in range(len(solutions)):
                corrected = np.array(solutions[i]) / sum(solutions[i])
                selected_path_index = np.random.choice(K_paths, 1, p=corrected)[0]

                # /!\ self.paths are Dubins_like curves
                # self.paths.append(paths[i][selected_path_index][0])
                self.paths.append(paths[(i, selected_path_index)])
                self.paths_ids.append(selected_path_index)
                self.orientations.append(orientations[i][selected_path_index][0])
                # self.selected_funnels.append(funnels[i][selected_path_index][0])

        # A solution exist, use it.
        else:
            self.solution = solution

            # --- Init paths ---
            paths = self.solution.paths
            funnels = self.solution.funnels
            solutions = self.solution.solutions
            orientations = self.solution.orientations
            K_paths = self.solution.K_paths

            # --- Sample a solution ---
            for i in range(len(solutions)):
                corrected = np.array(solutions[i]) / sum(solutions[i])
                selected_path_index = np.random.choice(self.K_paths, 1, p=corrected)[0]

                # /!\ self.paths are Dubins_like curves
                # self.paths.append(paths[i][selected_path_index][0])
                self.paths.append(paths[(i, selected_path_index)])
                self.paths_ids.append(selected_path_index)
                self.orientations.append(orientations[i][selected_path_index][0])
                # self.selected_funnels.append(funnels[i][selected_path_index][0])

        # Set agent's guiding point
        for i in range(len(self.solution.solutions)):
            self.w[i] = 0.0

    def compute_curves(self, all_paths: dict, orientations: dict):

        # Go through all agents
        for i, paths in all_paths.items():

            # Through all K planned paths
            for k in range(len(paths)):

                # 2D control points
                path = paths[k][0]
                waypoints = np.array(path)

                # 0: Left | 1: Right
                orientation = np.array(orientations[i][k][0])

                if waypoints.shape[0] != orientation.shape[0]:
                    print(waypoints.shape, orientation.shape)

                # Circle radius
                radius = 5.0 * np.ones(shape=(waypoints.shape[0]))
                radius[0] = 0
                radius[-1] = 0

                curve = Dubins_Like_Curves(waypoints, orientation, radius)

                # Plot & save the curve
                # curve.plot()
                self.functions[(i, k)] = curve

    def clear(self):

        self.paths = []
        self.paths_ids = []
        self.orientations = []
        self.selected_funnels = []

    def reset(self):

        # Build trajectory curves
        for i in range(len(self.solution.solutions)):
            self.w[i] = 0.0

    def step_adaptation(self, delta_s, df, ddf, isc2: bool = True):

        # C2 case (arcs)
        if isc2:

            d1x, d1y = df
            d2x, d2y = ddf

            d2_norm_sq = d2x**2 + d2y**2
            d1_norm_sq = d1x**2 + d1y**2
            d1_d2_scalar = d1x * d2x + d1y * d2y

            # polynomial coefs
            a = d2_norm_sq / 4
            b = d1_d2_scalar
            c = d1_norm_sq
            d = 0
            e = -(delta_s**2)

            # 4-Roots
            roots = solve_quartic(a, b, c, d, e)

            # Find the optimal root
            id_roots = np.argsort(np.abs(roots * delta_s))
            for r in id_roots:
                if roots[r] * delta_s >= 0:
                    return roots[r].real

            return delta_s / math.sqrt(d1_norm_sq)

        # C1 case (segments)
        else:

            d1x, d1y = df
            d1_norm = math.sqrt(d1x**2 + d1y**2)
            return delta_s / d1_norm

    def ngvf(
        self,
        agent_id: int,
        p: np.ndarray,
        goal: np.ndarray,
        v: float,
        L: float,
        beta: float,
        K: np.ndarray,
    ):

        # Initialize
        p = p
        v = v
        w = self.w.get(agent_id)
        dim = p.shape[0]
        delta_t = 0.1

        # f(beta*w)
        curve = self.paths[agent_id]
        guiding_point, guiding_point_derivative, ddf = curve(beta * w)

        # isC2
        isC2 = np.linalg.norm(ddf) > 1e-8

        # Break case
        if np.linalg.norm(p - goal) < 0.5:
            return v * (p - goal) / np.linalg.norm(p - goal)

        # Error function
        error_function = p - guiding_point
        guiding_point_derivative *= (
            curve.total_lengths
        )  # tmp bc the curve is parametrized between 0 and 1

        # Fields
        phys_field = (-L) ** dim * beta * (
            guiding_point_derivative / np.linalg.norm(guiding_point_derivative)
        ) - L * K @ error_function.T
        virt_field = (
            -L
        ) ** dim + L * beta * guiding_point_derivative @ K @ error_function.T / np.linalg.norm(
            guiding_point_derivative
        )

        delta_s = v * delta_t * virt_field
        step = self.step_adaptation(delta_s, guiding_point_derivative, ddf, isC2)
        self.w[agent_id] += step
        velocity_vector = phys_field

        return v * velocity_vector * delta_t / np.linalg.norm(velocity_vector)

    def get_preferred_velocity(
        self, position: Tuple[float, float], agent_id: int, speed: float
    ) -> np.ndarray:
        """
        Returns the preferred velocity for a given point and position in space.
        """

        # Position, guiding point and curve functions
        pos = np.array(position, dtype=float)

        # N GVF parameters
        L = 1.0
        beta = 1.0
        k = 0.1
        K = np.diag(np.array([k, k]))

        preferred_velocity = self.ngvf(
            agent_id, pos, self.goals[agent_id], speed, L, beta, K
        )  # *speed ??

        return speed * preferred_velocity / np.linalg.norm(preferred_velocity)

    def plot_curves(self):

        for id_agent in range(len(self.starts)):

            for obs in self.non_inflated_obstacles:
                plt.fill(obs[:, 0], obs[:, 1], "grey")

            for id_path in range(self.K_paths):

                t = np.linspace(0, 0.999, 400)
                curve = self.functions[(id_agent, id_path)]
                p = np.array([curve(ti)[0] for ti in t])

                plt.plot(p[:, 0], p[:, 1], "red")
            plt.show()

    def plot_planning(self, all_paths):

        for obs in self.non_inflated_obstacles:
            plt.fill(obs[:, 0], obs[:, 1], "grey")

        for i, paths in all_paths.items():

            # Through all K planned paths
            for k in range(len(paths)):

                path = np.asarray(paths[k][0])
                plt.plot(path[:, 0], path[:, 1], color="red", linewidth=1.0)

        plt.show()

    def plot_plan_agent_i(self, all_paths, i=0):
        for obs in self.non_inflated_obstacles:
            plt.fill(obs[:, 0], obs[:, 1], "grey")

        paths = all_paths[i]

        # Through all K planned paths
        for k in range(len(paths)):
            path = paths[k][0]
            plt.plot(path[:, 0], path[:, 1], color="red", linewidth=1.0)
        plt.show()
