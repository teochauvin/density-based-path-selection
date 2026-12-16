import visibility
import matplotlib.pyplot as plt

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

# Obstacles as list of polygons (each polygon CCW)
# obstacles = [
#     [(0,0), (4,0), (4,4), (0,4)],
#     [(6,6), (8,6), (8,8), (6,8)]
# ]

obstacles = [
    # Large square
    [(0,0), (6,0), (6,6), (0,6)],

    # Concave polygon (like an L shape)
    [(7,1), (10,1), (10,4), (8,4), (7,2)],

    # Triangle
    [(3,8), (5,10), (1,10)],

    # Small rectangle
    [(8,7), (9,7), (9,9), (8,9)],

    # Pentagon
    [(12,1), (14,2), (13,4), (11,3)]
]


# Build visibility graph
vg = visibility.build_visibility_graph(obstacles, 0)
# print("Adjacency matrix:")
# for row in vg.adjacency:
#     print(row)

S = (-1.0, -1.0)
G = (10, 4.5)

path = visibility.shortest_path(vg, S, G, obstacles)

pypath = ([(p.x, p.y) for p in path])
# path is a list of points (with .x, .y)


plot_visibility_graph(vg, obstacles, pypath)
