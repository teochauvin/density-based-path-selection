import numpy as np
import matplotlib.pyplot as plt
import matplotlib.collections as mcoll
import matplotlib.animation as animation

from .functions import build_intervals_data

def dbps_plot_solution(
        paths: dict, 
        solution: np.ndarray,
        solution_value: float,
        obstacles: list[np.ndarray], 
        vertices: np.ndarray, 
        starts: list[np.ndarray], 
        goals: list[np.ndarray], 
        buffer_size: float) -> None:
    """
    Plot the solution of the DBPS algorithm.
    The matrix solution paths are NOT sorted by lengths. 

    Parameters:
    -----------
    paths: dict
        The solution of the DBPS algorithm.
    solution: np.ndarray
        A matrix where `solution[id_agent][i]` gives the probability for each path.
    obstacles: list of np.ndarray
        The list of obstacles coordinates. 
    vertices: np.ndarray
        The list of vertices coordinates. 
    starts: list of np.ndarray
        The list of start points. 
    goals: list of np.ndarray
        The list of goal points. 
    buffer_size: float
        The buffer size of the environment. 
    """

    # Set up colormap
    cmap = plt.get_cmap("viridis")
    norm = plt.Normalize(0, 1)  # Normalize values between 0 and 1
    
    # Create subplots (1 row, 2 columns)
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))

    # --- FIRST PLOT: Path Visualization ---
    ax1 = axes[0]
    ax1.set_title(f"Solution value : {solution_value[0]:.2f} D : {solution_value[1]:.2f} Slack : {solution_value[2]:.2f}")

    # Plot the vertices 
    ax1.scatter(vertices[:, 0], vertices[:, 1], c='black', s=5)

    # Plot obstacles
    for obs in obstacles:
        ax1.fill(obs[:, 0], obs[:, 1], color="lightgray")

    # Plot the start and goal points 
    for i, start in enumerate(starts): 
        ax1.scatter(start[0], start[1], c='blue', s=10, label="Start" if i == 0 else None)
        ax1.text(start[0], start[1], f"{i}", fontsize=8, ha='right')
    for i, goal in enumerate(goals): 
        ax1.scatter(goal[0], goal[1], c='red', s=10, label="Goal" if i == 0 else None)
        ax1.text(goal[0], goal[1], f"{i}", fontsize=8, ha='left')

    # Collect line segments for LineCollection
    segments = []
    colors = []

    for id_agent, values in paths.items(): 
        for i in range(len(values)): 
            path, _ = values[i]
            prob = solution[id_agent][i]  # Probability (0 to 1)
            color = list(cmap(norm(prob)))  # Convert to list to modify alpha
            color[3] = prob  # Set alpha channel to probability
            
            for j in range(len(path) - 1): 
                segment = [[path[j][0], path[j][1]], [path[j+1][0], path[j+1][1]]]
                segments.append(segment)
                colors.append(color)

    # Create LineCollection with colormap
    lc = mcoll.LineCollection(segments, colors=colors, linewidths=2)
    ax1.add_collection(lc)

    # Add colorbar for paths
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=norm)
    sm.set_array([])  # Dummy array for colorbar
    fig.colorbar(sm, ax=ax1, label="Path Probability")

    # Set limits and equal aspect
    ax1.set_xlim(-buffer_size, buffer_size)
    ax1.set_ylim(-buffer_size, buffer_size)
    ax1.set_aspect('equal')
    ax1.legend()

    # --- SECOND PLOT: Probability Matrix ---
    # Convert dict of lists to 2D NumPy array
    agents = sorted(solution.keys())
    matrix = np.array([solution[agent] for agent in agents])
    
    # Prepare figure
    ax2 = axes[1]
    ax2.set_title("Agent-Path Probability Matrix")

    # Plot heatmap
    im = ax2.imshow(matrix, cmap='viridis', aspect='equal')

    # Set integer ticks on axes
    N, K = matrix.shape
    ax2.set_xticks(np.arange(K))
    ax2.set_xticklabels(np.arange(1, K + 1))
    ax2.set_yticks(np.arange(N))
    ax2.set_yticklabels([f"Agent {agent}" for agent in agents])

    # Add text labels inside heatmap
    for id_local, id in enumerate(paths.keys()):
        for j in range(K):
            label = paths[id][j][1]
            color = 'white' if matrix[id_local, j] > 0.5 else 'black'
            # ax2.text(j, id_local, f"{label}", ha='center', va='center',
            #          color=color, fontsize=8)

    # Add colorbar
    fig.colorbar(im, ax=ax2, label='Probability')

    # Axis labels
    ax2.set_xlabel("Path Index")
    ax2.set_ylabel("Agent")

    plt.tight_layout()
    plt.show()

def animate_regions(
        obstacles: list[np.ndarray], 
        sequences:dict, 
        solution:np.ndarray, 
        cells:dict, 
        constant_velocity:float,
        time_iter:float, 
        separation:float, 
        paths:dict) -> None: 
    """ 
    Plot a video of density evolving in time. 

    This function make the assumption all the agents will follow the exact planned trajectory (path with constant speed). 

    Parameter:
    ----------

    """
    
    data = build_intervals_data(sequences)

    # Define figure
    fig, ax = plt.subplots(figsize=(10, 10))

    cmap = plt.cm.viridis
    norm = plt.Normalize(vmin=0, vmax=1)
    cbar = plt.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), ax=ax)
    cbar.set_label("Density")

    def update(step):
        plt.clf()  # Clear the previous frame
        d = step * dt * v  # Compute the current distance
        
        # Plot the obstacles
        for j in range(len(obstacles)):
            plt.fill(obstacles[j][:,0], obstacles[j][:,1], "lightgray")
        
        # For each region
        for id_region, intervals in data.items():
            number_of_agents = 0
            
            for it in intervals:
                i, k, d_in, d_out = it
                if d_in <= d <= d_out:
                    prob = solution[i, k]
                    number_of_agents += prob
            
            density = number_of_agents*(np.pi*separation**2) / cells[id_region]["area"]
            cell_data = cells[id_region]["geometry_coords"]
            
            # Plot the regions with color code (value)
            plt.plot(*zip(*cell_data), "black")
            if density > 0:
                color = cmap(norm(density))
                plt.fill(*zip(*cell_data), color=color)
        
        # plt.xlim(x_min, x_max)  # Set x-axis limits
        # plt.ylim(y_min, y_max)  # Set y-axis limits

    # Define parameters
    max_distance = 1000.0
    dt = time_iter
    v = constant_velocity
    dl = v * dt
    num_steps = int(max_distance / dl)

    # Define animation
    ani = animation.FuncAnimation(fig, update, frames=num_steps, repeat=False)

    # Save animation as a video file
    ani.save("simulation.mp4", writer="ffmpeg", fps=60)

    # Show the animation
    plt.show()








