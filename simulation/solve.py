import argparse
import pickle
import os
import sys

from env import *
from sim import*

# TODO : only convergent scenario for now, add an argument to handle that 
def main():

    parser = argparse.ArgumentParser(description="Compute a planning solution")
    parser.add_argument("--config", required=True, help="Base config description")
    parser.add_argument("--algo", required=True, help="Planning algorithm")
    parser.add_argument("--tag", required=True, help="Experience tag")
    parser.add_argument("--out_dir", required=True, help="Saved solution directory")
    args = parser.parse_args()

    # Load JSON config file 
    try:
        context = Context_DBPS.from_json(args.config)
    except Exception as e:
        print(f"Config file load error: {e}")
        sys.exit(1)

    # Configure context 
    context.planning_algorithm = args.algo
    context.solution_tag = args.tag
    # etc. 

    # Set the unique context id 
    context.update_id() 
    
    print(f"--- Solving for Algo: {args.algo} (Tag: {args.tag}) ---")

    # Convergent scenario 
    scenario = square_convergent_flow(
        filename=context.environment_name,
        flow_entering_duration=context.flow_entering_duration,
        flow_density=context.flow_density,
        max_time=context.max_simulation_duration,
        agent_types=["UAV"],
        seed=context.seed
    )

    # scenario = hubs(
    #     filename=context.environment_name,
    #     n_hubs = 10,
    #     flow_entering_duration=context.flow_entering_duration,
    #     flow_density=context.flow_density,
    #     max_time=context.max_simulation_duration,
    #     agent_types=["UAV"],
    #     seed=context.seed
    # )
    
    # Update context specific parameters 
    context.scenario = scenario
    context.environment_identifier = scenario.env_id
    context.N_hubs = 0

    # Solve
    try:
        controller = solve_dbps(context)
    except Exception as e:
        print(f"Solve error: {e}")
        sys.exit(1)

    # Save solution 
    os.makedirs(args.out_dir, exist_ok=True)
    out_path = os.path.join(args.out_dir, f"{args.algo}.pkl")

    with open(out_path, "wb") as f:
        pickle.dump((context, controller), f)

if __name__ == "__main__":
    main()