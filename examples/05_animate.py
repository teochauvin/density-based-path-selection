"""
05 - Watch a simulation.

Plans and simulates a DBPS run, then replays it:
  - default : matplotlib animation; each agent is drawn with its safety disc,
              red while it is in a loss of separation;
  - --save  : also writes the animation to examples/out/05_animate.gif;
  - --qt    : interactive Vispy / PyQt5 viewer instead (pan, zoom, play/pause).

    python 05_animate.py
    python 05_animate.py --nocdr            # without collision avoidance
    python 05_animate.py --algo SP --save

Takes ~15 s to simulate, plus ~1 min to write a gif.
"""

from _common import setup, build_dbps_context, plot_obstacles


def arguments(p):
    p.add_argument("--env", default="random30-seed101")
    p.add_argument("--algo", default="LP", choices=["LP", "ILP", "SP", "PathLength", "Uniform"])
    p.add_argument("--k", type=int, default=5)
    p.add_argument("--nocdr", action="store_true", help="replay the run without collision avoidance")
    p.add_argument("--speed", type=float, default=10.0, help="playback speed (x real time)")
    p.add_argument("--save", action="store_true", help="save a gif in examples/out/")
    p.add_argument("--qt", action="store_true", help="use the interactive Vispy/Qt viewer")


args = setup(__doc__, arguments)

import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.collections import EllipseCollection
from env import *
from sim import *

# --- Plan and simulate ---
context = build_dbps_context(args.env, algo=args.algo, K=args.k)
controller = solve_dbps(context)
mode = "nocdr" if args.nocdr else "cdr"
data = run_dbps(context, controller, samples=1, with_cdr=not args.nocdr, with_nocdr=args.nocdr)
positions, actives_raw = data["data"]["sample-0"][mode]   # (T, N, 2) and (T, N)

# --- Interactive viewer ---
if args.qt:
    from PyQt5.QtWidgets import QApplication
    vertices_2d, _ = import_geometries(args.env)
    app = QApplication([])
    window = Env2DWindow(vertices_2d, positions, actives_raw, controller.buffer_size)
    window.show()
    raise SystemExit(app.exec_())

# --- Losses of separation per agent and time step ---
traj = preprocess_positions(positions)              # (N, T, 2)
active = preprocess_actives(actives_raw)            # (N, T)
stride = max(1, int(args.speed * 0.04 / context.time_step))   # ~25 frames per second
frames = range(0, traj.shape[1], stride)


def in_los(t):
    p = traj[:, t]
    d = np.linalg.norm(p[:, None] - p[None], axis=-1)
    both = active[:, t][:, None] & active[:, t][None]
    np.fill_diagonal(d, np.inf)
    return ((d < context.separation) & both).any(axis=1)


# --- Animation ---
fig, ax = plt.subplots(figsize=(8, 8))
plot_obstacles(ax, args.env)
discs = EllipseCollection(widths=context.separation, heights=context.separation, angles=0,
                          units="xy", offsets=np.zeros((0, 2)), offset_transform=ax.transData,
                          alpha=0.6, zorder=3)
ax.add_collection(discs)
title = ax.set_title("")


def update(t):
    on, los = active[:, t], in_los(t)
    discs.set_offsets(traj[on, t])
    discs.set_facecolor(np.where(los[on], "tab:red", "tab:blue"))
    title.set_text(f"{args.algo} {mode.upper()}  t = {t * context.time_step:6.1f} s   "
                   f"agents in flight: {on.sum():3d}   in LoS now: {los[on].sum():2d}")
    return discs, title


anim = animation.FuncAnimation(fig, update, frames=frames, interval=40, blit=False)

if args.save:
    os.makedirs("out", exist_ok=True)
    anim.save("out/05_animate.gif", writer=animation.PillowWriter(fps=25))
    print("Saved examples/out/05_animate.gif")

plt.show()
