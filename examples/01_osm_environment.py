"""
01 - Build an environment from a real city (OpenStreetMap).

Downloads the buildings and the street network around a (lat, lon) point,
merges and inflates the building footprints, and exports everything as an
environment file in env/environments/<name>.json, ready to be used by the
scenario generators and the planner.

    python 01_osm_environment.py                       # Paris, Centre Pompidou
    python 01_osm_environment.py --city nyc --radius 400
    python 01_osm_environment.py --lat 45.7576 --lon 4.8320 --name lyon_bellecour

Needs internet access (Overpass API). Takes ~10-60 s depending on the server.
"""

from _common import setup, ENV_DIR, REPO_ROOT

PRESETS = {  # (lat, lon)
    "pompidou": (48.860097, 2.351261),    # Paris, Centre Pompidou
    "gare_de_lyon": (48.845716, 2.372993),
    "lyon": (45.763606, 4.851479),
    "toulouse": (43.604408, 1.443458),
    "nyc": (40.748976, -73.984045),       # Manhattan, Empire State Building
    "singapore": (1.281172, 103.849100),
}


def arguments(p):
    p.add_argument("--city", choices=PRESETS, default="pompidou", help="preset location")
    p.add_argument("--lat", type=float, help="latitude (overrides --city)")
    p.add_argument("--lon", type=float, help="longitude (overrides --city)")
    p.add_argument("--radius", type=float, default=500.0, help="half-size of the square map (m)")
    p.add_argument("--name", help="environment name (default: my_<city>)")
    p.add_argument("--force", action="store_true", help="overwrite an existing environment")


args = setup(__doc__, arguments)

import contextlib
from env import *

# --- Parameters ---
reference_point = (args.lat, args.lon) if args.lat is not None else PRESETS[args.city]
name = args.name or f"my_{args.city}"
buffer_distance = args.radius   # the map spans [-radius, radius]^2, centred on the reference point
inflation_buffer = 5.0          # obstacles are inflated by this margin (m)
merge_distance = 10.0           # buildings closer than this are merged into one obstacle (m)
default_height = 20.0           # building height used when OSM has none (m)

target = ENV_DIR / f"{name}.json"
if target.exists() and not args.force:
    raise SystemExit(f"{target.name} already exists: choose another --name or pass --force.")

# --- 1. Buildings: download, clean, merge, inflate ---
print(f"Extracting buildings around {reference_point} (radius {buffer_distance} m)...")
gdf = extract_and_preprocess_layer(
    reference_point, buffer_distance, inflation_buffer, merge_distance,
    intersection_height=10.0, plot=False)
print(f"  {len(gdf)} obstacles")

# --- 2. Street network (used to draw roads and by some scenario generators) ---
nodes, edges = get_network_and_preprocess(gdf, reference_point, buffer_distance, merge_distance)
print(f"  {len(nodes)} road nodes, {len(edges)} road edges")

if not args.no_plot:
    plot_gdf(gdf, (nodes, edges))

# --- 3. Export ---
# The exporter writes to "env/environments/" relative to the working directory.
with contextlib.chdir(REPO_ROOT):
    export_as_environment_json(
        gdf=gdf, filename=f"{name}.json", buffer_distance=buffer_distance,
        height=default_height, nodes=nodes, edges=edges, city=name)
print(f"Exported {target.relative_to(REPO_ROOT)}")

# --- 4. Reload it like any other environment ---
env_view_2d(name)
