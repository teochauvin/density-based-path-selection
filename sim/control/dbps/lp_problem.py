import sys
from pulp import *
from pulp.apis import HiGHS_CMD

from matplotlib import pyplot as plt
import numpy as np



def plot_solution(matrix, lengths):
    """ Plot in a heatmap. """

    N,K = matrix.shape

    # Plotting the heatmap
    plt.figure(figsize=(10, 10))
    plt.imshow(matrix, cmap='viridis', aspect='equal')

    # Set integer values on the axes
    plt.xticks(ticks=np.arange(K), labels=np.arange(1, K + 1))
    plt.yticks(ticks=np.arange(N), labels=np.arange(1, N + 1))

    """for i in range(N):
        for j in range(K):
            plt.text(
                j, i,            # Position (column, row)
                f"{lengths[i][j]:.2f}",  # Text to display (formatted to 2 decimal places)
                ha='center',     # Horizontal alignment
                va='center',     # Vertical alignment
                color='white' if matrix[i][j] > 0.5 else 'black',  # Contrast text color
                fontsize=10      # Font size
            )"""

    plt.colorbar(label='Value')
    plt.title('Agent-path probability matrix')
    plt.xlabel('Paths (K)')
    plt.ylabel('Agents (N)')
    plt.show()

def _interval_durations(event_list, agents):
    """
    Duration (s) each timeline snapshot agents[it] stays valid, i.e. the time
    until the next event. The last snapshot gets duration 0 (no event follows it).

    Needed because timeline events fire once per (agent, path) entering/leaving a
    region, including non-selected K-path candidates with zero solution weight.
    Without duration weighting, adding more candidate paths injects more events
    into busy regions and the same persistent violation gets re-counted once per
    extra event instead of once per unit time, inflating slacks with K.
    """
    durations = [0.0] * len(agents)
    for it in range(len(agents) - 1):
        durations[it] = event_list[it + 1][0] - event_list[it][0]
    return durations

def evaluate_solution(solution, lengths, thresholds, timelines, C:float=10.0):
    """
    Evaluate the solution by calculating the total distance and checking constraints.
    
    Parameters:
    ----------
    solution: list
        The solution matrix where solution[i][j] is the probability of agent i using path j.
    lengths: list
        List of lengths for each path.
    thresholds: dict
        Capacity constraints for each region.
    timelines: dict
        Data of different intervals in each control area.
    method: str
        The method used for solving the problem, e.g., "LP" or "ILP
    C: float
        Penalty coefficient for slack variables.
    
    Returns:
    -------
    total_distance: float
        The total distance based on the solution.
    """
    
    total_distance = 0.0
    slacks = 0.0
    
    # Calculate total distance
    for i in range(len(solution)):
        for j in range(len(solution[i])):
            total_distance += solution[i][j] * lengths[i][j]
    
    # Check constraints
    for region, v in timelines.items():
        event_list, agents = v
        durations = _interval_durations(event_list, agents)

        for it in range(len(agents)):
            subset_variables = [solution[i][k] for (i, k, _) in agents[it]]
            slacks += max(0, sum(subset_variables) - thresholds[region]) * durations[it]

    # Calculate penalties for slack variables
    return total_distance + C * slacks, total_distance, slacks

def estimate_density(solution, lengths, thresholds, timelines, C:float=10.0, N_samples:int=100):
    """
    """ 

    N_agents, K_paths = lengths.shape

    sample = np.zeros((N_agents, K_paths))
    values = np.zeros((N_samples, 3))  # Store total_distance, distance, slack

    for n in range(N_samples):

        # sample paths
        for i, s in solution.items():
            corrected = np.array(solution[i]) / sum(solution[i])
            selected_path_index = np.random.choice(K_paths, 1, p=corrected)[0]
            sample[i] = np.where(np.arange(K_paths) == selected_path_index, 1, 0) 
        # evaluate the samples 
        total_distance, distance, slack = evaluate_solution(sample, lengths, thresholds, timelines, C)
        print(f"Sample {n+1}/{N_samples}: Total Distance = {total_distance}")

        # save data 
        values[n, :] = (total_distance, distance, slack)

    # # debug 
    # plt.hist(values, bins=50, edgecolor='black')
    # plt.xlabel('Total Distance')
    # plt.ylabel('Frequency')
    # plt.title('Distribution of Total Distance from Samples')
    # plt.show()

    return np.mean(values), np.std(values), np.min(values), np.max(values), values




## ==================== LP and ILP problems without constraints (constrained / unconstrained) ======================= ##



def LP_problem_unconstrained(N: int, K: int, timelines: dict, thresholds: dict, lengths, C: float = 10.0, debug: bool = False):
    """ 
    LP formulation with soft capacity constraints via slack variables.
    
    Parameters:
    -----------
    N: int          -> Number of agents.
    K: int          -> Number of paths per agent.
    timelines: dict -> Data of different intervals in each control area.
    thresholds: dict-> The capacity constraints for each region.
    lengths: list   -> 2D matrix where lengths[i][k] is the cost for agent i on path k.
    C: float        -> Penalty multiplier for violating capacity thresholds.
    debug: bool     -> If True, prints the exact mathematical formulation before solving.
    """ 

    # 1. Define the problem
    prob = LpProblem("Minimize_cost", LpMinimize)

    # 2. Define decision variables X (N x K matrix)
    X = [[LpVariable(f"x_{i}_{k}", lowBound=0.0, upBound=1.0) for k in range(K)] for i in range(N)]  

    # 3. Set up slack variables per region and interval
    slack = {}
    durations = {}
    for region, v in timelines.items():
        event_list, agents = v
        durations[region] = _interval_durations(event_list, agents)
        slack[region] = [
            LpVariable(f"slack_{region}_{it}", lowBound=0.0, upBound=None)
            for it in range(len(agents))
        ]

    # 4. --- Objective Function ---
    # FIXED: Flattened loop ensures lpSum receives a 1D iterable.
    # Adjusted lengths[i,j] to lengths[i][k] for standard list compatibility.
    distance = lpSum(lengths[i][k] * X[i][k] for i in range(N) for k in range(K))

    # Weight each slack by the duration (s) its interval is valid for, so the
    # cost reflects agents-over-threshold x time, not raw event count.
    slack_cost = lpSum(durations[region][it] * s for region, region_slacks in slack.items() for it, s in enumerate(region_slacks))

    prob += distance + C * slack_cost

    # 5. --- Constraints ---
    # Probability constraints: Each agent must choose exactly 1 path (or fractional total of 1)
    for i in range(N): 
        prob += lpSum(X[i][j] for j in range(K)) == 1, f"Probability_Constraint_{i}"

    # Interval/Capacity constraints with soft boundaries
    for region, v in timelines.items(): 
        _, agents = v 
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i, k, _) in agents[it]] 
            prob += (
                lpSum(subset_variables) - thresholds[region] <= slack[region][it], 
                f"Interval_Constraint_R{region}_it{it}"
            ) 

    # 6. --- Debug ---
    if debug:
        print("\n" + "="*40, file=sys.stdout)
        print("DEBUG: GENERATED OBJECTIVE FUNCTION", file=sys.stdout)
        print("="*40, file=sys.stdout)
        print(prob.objective, file=sys.stdout)
        print("\n" + "="*40, file=sys.stdout)
        print("DEBUG: GENERATED CONSTRAINTS (FIRST 10 SHOWN)", file=sys.stdout)
        print("="*40, file=sys.stdout)
        for idx, constraint in enumerate(prob.constraints.values()):
            if idx < 10:
                print(f"{constraint.name}: {constraint}")
            else:
                print(f"... and {len(prob.constraints) - 10} more constraints.", file=sys.stdout)
                break
        print("="*40 + "\n")

    # 7. --- Solve ---
    solver = PULP_CBC_CMD(msg=debug, keepFiles=False)
    prob.solve(solver)

    # Check status cleanly using standard constants
    if prob.status != LpStatusOptimal:
        raise Exception(f"Problem could not be solved to optimality. Solver Status Code: {prob.status}")

    # 8. --- Output Parsing ---
    optimal_solution = [[X[i][k].varValue for k in range(K)] for i in range(N)] 
    values_output = (value(prob.objective), value(distance), value(slack_cost))

    return optimal_solution, values_output

def ILP_problem_unconstrained(N:int, K:int, timelines, thresholds, lengths, C:float=10.0):
    """
        ILP formulation without constraints

        Parameter:
        ----------
        N:int
            Number of agents.
        K:int
            Number of paths per agents.
        timelines:dict
            Data of different intervals in each control area.
        tresholds:dict
            The capacity constraints.
        lenghts:list
            List float the lenghts of each paths.
    """

    prob = LpProblem("Minimize_cost", LpMinimize)

    X = [[LpVariable(f"x_{i}_{k}", cat="Binary", lowBound=0.0, upBound=1.0) for k in range(K)] for i in range(N)]

    slack = {}
    durations = {}
    for region, v in timelines.items():
        event_list, agents = v
        durations[region] = _interval_durations(event_list, agents)
        slack[region] = [
            LpVariable(f"slack_{region}_{it}", lowBound=0.0, upBound=None)
            for it in range(len(agents))
        ]

    distance = lpSum(lengths[i][k] * X[i][k] for i in range(N) for k in range(K))
    slack_cost = lpSum(durations[region][it] * s for region, region_slacks in slack.items() for it, s in enumerate(region_slacks))
    prob += distance + C * slack_cost

    for i in range(N):
        prob += lpSum(X[i][j] for j in range(K)) == 1, f"Probability_Constraint_{i}"

    for region, v in timelines.items():
        _, agents = v
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i, k, _) in agents[it]]
            prob += lpSum(subset_variables) - thresholds[region] <= slack[region][it], f"Interval_Constraint_R{region}_it{it}"

    prob.solve(PULP_CBC_CMD(msg=False))

    if prob.status != LpStatusOptimal:
        raise Exception(f"ILP could not be solved to optimality. Status: {prob.status}")

    optimal_solution = [[X[i][k].varValue for k in range(K)] for i in range(N)]
    values = (value(prob.objective), value(distance), value(slack_cost))

    return optimal_solution, values

def LP_slack_problem(N:int, K:int, timelines, thresholds, lengths, C:float=10.0):
    """ 
        LP formulation without constraints and optimizing only slack variables. 

        Parameter:
        ----------
        N:int
            Number of agents.
        K:int 
            Number of paths per agents.
        timelines:dict 
            Data of different intervals in each control area.
        tresholds:dict 
            The capacity constraints.
        lenghts:list 
            List float the lenghts of each paths.
    """ 

    # Define the problem
    prob = LpProblem("Minimize_cost", LpMinimize)

    # Define variables X (N.K)
    X = [[LpVariable(f"x_{i}_{k}", lowBound=0.0, upBound=1.0) for k in range(K)] for i in range(N)]  

    # Set slack variables
    slack = {}
    durations = {}
    for region, v in timelines.items():
        event_list, agents = v
        durations[region] = _interval_durations(event_list, agents)
        tmp = []
        for it in range(len(agents)):
            tmp.append(LpVariable(f"slack_{region}_{it}", lowBound=0.0, upBound=None))  # Unbounded slack variable
        slack[region] = tmp

    distance = lpSum(lengths[i][k] * X[i][k] for i in range(N) for k in range(K))
    slack_cost = lpSum(durations[region][it] * s for region, region_slacks in slack.items() for it, s in enumerate(region_slacks))
    prob += slack_cost

    for i in range(N):
        prob += lpSum(X[i][j] for j in range(K)) == 1, f"Probability_Constraint_{i}"

    for region, v in timelines.items():
        _, agents = v
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i, k, _) in agents[it]]
            prob += lpSum(subset_variables) - thresholds[region] <= slack[region][it], f"Interval_Constraint_R{region}_it{it}"

    prob.solve(PULP_CBC_CMD(msg=False))

    if prob.status != LpStatusOptimal:
        raise Exception(f"LP_slack could not be solved to optimality. Status: {prob.status}")

    optimal_solution = [[X[i][k].varValue for k in range(K)] for i in range(N)]
    values = (value(distance) + C * value(slack_cost), value(distance), value(slack_cost))

    return optimal_solution, values

def ILP_slack_problem(N:int, K:int, timelines, thresholds, lengths, C:float=10.0):
    """ 
        ILP formulation without constraints 

        Parameter:
        ----------
        N:int
            Number of agents.
        K:int 
            Number of paths per agents.
        timelines:dict 
            Data of different intervals in each control area.
        tresholds:dict 
            The capacity constraints.
        lenghts:list 
            List float the lenghts of each paths.
    """ 

    # Define the problem
    prob = LpProblem("Minimize_cost", LpMinimize)

    # Define variables X (N.K)
    X = [[LpVariable(f"x_{i}_{k}", cat="Binary", lowBound=0.0, upBound=1.0) for k in range(K)] for i in range(N)]  

    # Set slack variables
    slack = {}
    durations = {}
    for region, v in timelines.items():
        event_list, agents = v
        durations[region] = _interval_durations(event_list, agents)
        tmp = []
        for it in range(len(agents)):
            tmp.append(LpVariable(f"slack_{region}_{it}", lowBound=0.0, upBound=None))  # Unbounded slack variable (cat="Integer",)
        slack[region] = tmp

    distance = lpSum(lengths[i][k] * X[i][k] for i in range(N) for k in range(K))
    slack_cost = lpSum(durations[region][it] * s for region, region_slacks in slack.items() for it, s in enumerate(region_slacks))
    prob += slack_cost

    for i in range(N):
        prob += lpSum(X[i][j] for j in range(K)) == 1, f"Probability_Constraint_{i}"

    for region, v in timelines.items():
        _, agents = v
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i, k, _) in agents[it]]
            prob += lpSum(subset_variables) - thresholds[region] <= slack[region][it], f"Interval_Constraint_R{region}_it{it}"

    prob.solve(PULP_CBC_CMD(msg=False))

    if prob.status != LpStatusOptimal:
        raise Exception(f"ILP_slack could not be solved to optimality. Status: {prob.status}")

    optimal_solution = [[X[i][k].varValue for k in range(K)] for i in range(N)]
    values = (value(distance) + C * value(slack_cost), value(distance), value(slack_cost))

    return optimal_solution, values
## ================================================================================================================== ##







## ==================== Test problems ======================= ##
def ILP_problem_polarization(N:int, K:int, timelines:dict, thresholds:dict, lengths:np.ndarray, C:float=10.0):
    """ 
        ILP formulation without constraints 

        Parameter:
        ----------
        N:int
            Number of agents.
        K:int 
            Number of paths per agents.
        timelines:dict 
            Data of different intervals in each control area.
        tresholds:dict 
            The capacity constraints.
        lenghts:list 
            List float the lenghts of each paths.
    """ 

    # Define the problem
    prob = LpProblem("Minimize_cost", LpMinimize)

    # Define variables X (N.K)
    X = [[LpVariable(f"x_{i}_{k}", cat="Binary", lowBound=0.0, upBound=1.0) for k in range(K)] for i in range(N)]  

    # Set slack variables
    slack = {}
    durations = {}
    for region, v in timelines.items():
        event_list, agents = v
        durations[region] = _interval_durations(event_list, agents)
        tmp = []
        for it in range(len(agents)):
            tmp.append(LpVariable(f"slack_{region}_{it}", lowBound=0.0, upBound=None))  # Unbounded slack variable (cat="Integer",)
        slack[region] = tmp

    # Polarization
    polarization_values = []
    for region, v in timelines.items():
        _, agents =  v
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i,k,_) in agents[it]]
            thetas = [theta for (_, _, theta) in agents[it]]

            sum_L1 = lpSum([subset_variables[i] * np.cos(thetas[i]) + subset_variables[i] * np.sin(thetas[i]) for i in range(len(subset_variables))])


            polarization_values.append(sum_L1)  # store components, compute norm later



    distance = lpSum(lengths[i][k] * X[i][k] for i in range(N) for k in range(K))
    slack_cost = lpSum(durations[region][it] * s for region, region_slacks in slack.items() for it, s in enumerate(region_slacks))
    polarization_value = lpSum(polarization_values)
    prob += distance - C * polarization_value

    for i in range(N):
        prob += lpSum(X[i][j] for j in range(K)) == 1, f"Probability_Constraint_{i}"

    for region, v in timelines.items():
        _, agents = v
        for it in range(len(agents)):
            subset_variables = [X[i][k] for (i, k, _) in agents[it]]
            prob += lpSum(subset_variables) - thresholds[region] <= slack[region][it], f"Interval_Constraint_R{region}_it{it}"

    prob.solve(PULP_CBC_CMD(msg=False))

    if prob.status != LpStatusOptimal:
        raise Exception(f"ILP_polarization could not be solved to optimality. Status: {prob.status}")

    optimal_solution = [[X[i][k].varValue for k in range(K)] for i in range(N)]
    values = (value(prob.objective), value(distance), value(slack_cost))

    return optimal_solution, values

def uniform_problem(N_agents:int, K_paths:int, available_paths:np.ndarray, timelines:dict, thresholds:dict, lengths:np.ndarray, C:float=10.0):
    """
    Return the uniform solution. 
    """

    # build the uniform matrix solution (exlude non available paths)
    uniform_solution = np.zeros((N_agents, K_paths))
    for i in range(N_agents):
        for k in range(K_paths):
            if available_paths[i, k] == 1:
                uniform_solution[i, k] = 1.0 / np.sum(available_paths[i, :])
    
    # Calculate the objective value
    objective_value = evaluate_solution(uniform_solution, lengths, thresholds, timelines, C)

    return uniform_solution, objective_value

def path_length_problem(N_agents, K_paths, available_paths, timelines, thresholds, lengths, C:float=10.0): 

    """
    """

    # Build path distribution matrix
    path_distribution = np.zeros((N_agents, K_paths))

    for i in range(N_agents):
        available_mask = available_paths[i, :] == 1
        n_available = np.sum(available_mask)
        lmin = np.min(lengths[i, available_mask])
        lmax = np.max(lengths[i, available_mask])
        dl = lmax - lmin

        if dl == 0 or n_available == 0:
            # All paths equal length: fall back to uniform
            path_distribution[i, available_mask] = 1.0 / max(n_available, 1)
            continue

        s = np.sum(np.exp(-(lengths[i, k] - lmin) / dl) for k in range(K_paths) if available_paths[i, k] == 1)

        for k in range(K_paths):
            if available_paths[i, k] == 1:
                path_distribution[i, k] = np.exp(-(lengths[i, k] - lmin) / dl) / s
    
    # Calculate the objective value
    objective_value = evaluate_solution(path_distribution, lengths, thresholds, timelines, C)

    return path_distribution, objective_value

def shortest_path_problem(N_agents, K_paths, available_paths, timelines, thresholds, lengths, C:float=10.0):
    """
    Return the shortest path solution.
    """

    # Build shortest path distribution matrix
    shortest_path_distribution = np.zeros((N_agents, K_paths))
    shortest_path_distribution[:, 0] = 1.0

    # Calculate the objective value
    objective_value = evaluate_solution(shortest_path_distribution, lengths, thresholds, timelines, C)

    return shortest_path_distribution, objective_value

