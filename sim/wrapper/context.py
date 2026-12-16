from dataclasses import dataclass, asdict, field
from typing import List, Optional
import hashlib
import json
import os

@dataclass
class Context_DBPS:

    environment_name: str
    seed: int
    flow_density: float
    
    time_step: float = 0.1
    nominal_speed: float = 20.0
    separation: float = 20.0
    time_horizon: float = 10.0
    time_horizon_obstacle: float = 1.0
    max_simulation_duration: float = 1000.0
    max_neighbors: int = 15
    neighbor_distance: float = 200.0
    flow_entering_duration: float = 200.0
    
    K_alternative_paths: int = 20
    N_hubs: Optional[int] = 0
    density_threshold: float = 0.5
    time_uncertainty: float = 2.0
    planning_algorithm: str = "LP"
    collision_avoidance_algorithm: str = "rvo"

    solution_tag: str = "default"
    context_identifier: str = field(init=False)
    environment_identifier: str = "placeholder"

    # Not serializable 
    scenario: Optional[object] = None 

    @classmethod
    def from_json(cls, path):
        with open(path, 'r') as f:
            data = json.load(f)
        return cls(**data)

    def save_json(self, directory):
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, "context.json")
        with open(path, 'w') as f:
            d = asdict(self)
            d.pop("scenario", None)
            json.dump(d, f, indent=4)

    def as_json(self): 
        d = asdict(self)
        d.pop("scenario", None)
        return d 

    def __repr__(self):
        return (f"Context [{self.context_identifier[:8]}] - Algo: {self.planning_algorithm} "
                f"- Density: {self.flow_density} - Tag: {self.solution_tag}")
    
    def update_id(self):
        excluded_keys = {"context_identifier", "scenario", "solution_tag"}
        items = sorted([
            (k, v) for k, v in self.__dict__.items() 
            if k not in excluded_keys
        ])
        concat = "|".join(f"{k}:{v}" for k, v in items)
        self.context_identifier = hashlib.md5(concat.encode()).hexdigest()