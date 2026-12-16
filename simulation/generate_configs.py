import json
import os
import itertools

# Generate config files 
def generate():

    base_config_path = "configs/default_dbps.json"
    out_dir = "configs/generated"
    os.makedirs(out_dir, exist_ok=True)

    with open(base_config_path, 'r') as f:
        base = json.load(f)

    # Define variable range
    flow_densities = [0.4, 0.5, 0.6, 0.7, 0.8]
    density_thresholds = [0.05, 0.1, 0.15, 0.2, 0.25]
    K = [5, 10, 20, 30]
    time_uncertainties = [0, 1.0, 2.0]
    separations = [10] 
    environements = ["random10-seed101", "random20-seed101", "random30-seed101"]

    # Use itertools to create the Cartesian product
    for d, t, k, u, e, s in itertools.product(flow_densities, density_thresholds, K, time_uncertainties, environements, separations):
        tag = f"dens{d}_thr{t}_k{k}_u{u}_env{e}_sep{s}"
        
        # Create the specific config
        conf = base.copy()
        conf["flow_density"] = d
        conf["density_threshold"] = t
        conf["K_alternative_paths"] = k
        conf["time_uncertainty"] = u
        conf["environment_name"] = e
        conf["separation"] = s

        with open(f"{out_dir}/{tag}.json", 'w') as f:
            json.dump(conf, f, indent=4)
    
    print(f"Generated {len(list(itertools.product(flow_densities, density_thresholds, K, time_uncertainties, environements, separations)))} configs.")

def nyc(): 
    
    base_config_path = "configs/default_dbps.json"
    out_dir = "configs/generated"
    os.makedirs(out_dir, exist_ok=True)

    with open(base_config_path, 'r') as f:
        base = json.load(f)

    # Define variable range
    flow_densities = [0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
    density_thresholds = [0.05, 0.1, 0.15, 0.2, 0.25]
    K = [5, 10, 20, 30]
    time_uncertainties = [0, 1.0, 2.0]
    separations = [10, 20] 
    environements = ["nyc"]

    # Use itertools to create the Cartesian product
    for d, t, k, u, e, s in itertools.product(flow_densities, density_thresholds, K, time_uncertainties, environements, separations):
        tag = f"dens{d}_thr{t}_k{k}_u{u}_env{e}_sep{s}"
        
        # Create the specific config
        conf = base.copy()
        conf["flow_density"] = d
        conf["density_threshold"] = t
        conf["K_alternative_paths"] = k
        conf["time_uncertainty"] = u
        conf["environment_name"] = e
        conf["separation"] = s
        
        with open(f"{out_dir}/{tag}.json", 'w') as f:
            json.dump(conf, f, indent=4)
    
    print(f"Generated {len(list(itertools.product(flow_densities, K, density_thresholds, time_uncertainties)))} configs.")

def nyc_point_to_point(): 
    
    base_config_path = "configs/default_dbps.json"
    out_dir = "configs/generated"
    os.makedirs(out_dir, exist_ok=True)

    with open(base_config_path, 'r') as f:
        base = json.load(f)

    # Define variable range
    flow_densities = [0.05, 0.10, 0.15, 0.20, 0.25]
    density_thresholds = [0.05, 0.1, 0.15, 0.2, 0.25]
    K = [5, 10, 20, 30]
    time_uncertainties = [0, 1.0, 2.0]
    separations = [20] 
    environements = ["nyc"]

    # Use itertools to create the Cartesian product
    for d, t, k, u, e, s in itertools.product(flow_densities, density_thresholds, K, time_uncertainties, environements, separations):
        tag = f"dens{d}_thr{t}_k{k}_u{u}_env{e}_sep{s}"
        
        # Create the specific config
        conf = base.copy()
        conf["flow_density"] = d
        conf["density_threshold"] = t
        conf["K_alternative_paths"] = k
        conf["time_uncertainty"] = u
        conf["environment_name"] = e
        conf["separation"] = s
        
        with open(f"{out_dir}/{tag}.json", 'w') as f:
            json.dump(conf, f, indent=4)
    
    print(f"Generated {len(list(itertools.product(flow_densities, K, density_thresholds, time_uncertainties)))} configs.")

def small_simu():

    base_config_path = "configs/default_dbps.json"
    out_dir = "configs/generated"
    os.makedirs(out_dir, exist_ok=True)

    with open(base_config_path, 'r') as f:
        base = json.load(f)

    # Define variable range
    flow_densities = [0.2, 0.4, 0.6, 0.8]
    K = [5, 10, 20, 30]
    envs = ["random10-seed101","random20-seed101","random30-seed101"]

    # Use itertools to create the Cartesian product
    for d, k, e in itertools.product(flow_densities, K, envs):
        tag = f"dens{d}_k{k}_env{e}_sep10"
        
        # Create the specific config
        conf = base.copy()
        conf["flow_density"] = d
        conf["K_alternative_paths"] = k
        conf["separation"] = 10.0 
        conf["environment_name"] = e
        
        with open(f"{out_dir}/{tag}.json", 'w') as f:
            json.dump(conf, f, indent=4)
    
    print(f"Generated {len(list(itertools.product(flow_densities, K, envs)))} configs.")

def random_sampling(): 
    base_config_path = "configs/default_dbps.json"
    out_dir = "configs/generated"
    os.makedirs(out_dir, exist_ok=True)

    with open(base_config_path, 'r') as f:
        base = json.load(f)

    # Define variable range
    flow_densities = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2]
    K = [5, 10, 20, 30, 40]
    density_thresholds = [0.05, 0.1, 0.15, 0.2, 0.25]
    envs = ["pompidou"]

    # Use itertools to create the Cartesian product
    for d, k, e, thr in itertools.product(flow_densities, K, envs, density_thresholds):
        tag = f"dens{d}_k{k}_env{e}_thr{thr}_sep10"
        
        # Create the specific config
        conf = base.copy()
        conf["flow_density"] = d
        conf["K_alternative_paths"] = k
        conf["separation"] = 10.0 
        conf["environment_name"] = e
        conf["density_threshold"] = thr 
        
        with open(f"{out_dir}/{tag}.json", 'w') as f:
            json.dump(conf, f, indent=4)
    
    print(f"Generated {len(list(itertools.product(flow_densities, K, envs, density_thresholds)))} configs.")


if __name__ == "__main__":
    #small_simu()
    # med_simu()
    # nyc() 
    # generate()
    # nyc_point_to_point()
    random_sampling()
