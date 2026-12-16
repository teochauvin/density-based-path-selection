from dataclasses import dataclass
from typing import List, Tuple, Dict, Any
import random
import math

from ..utils import * 

@dataclass
class Mission:
    """A mission."""
    start: Tuple[float, float]
    goal: Tuple[float, float]
    instant: float
    type: str = "UAV"  # default: UAV

    def __str__(self):
        output = ""
        output += f"t: {self.instant}; Start : {self.start} -> Goal : {self.goal} | Type : {self.type}"
        return output

@dataclass
class Scenario:
    """A scenario on a given environment."""
    missions: List[Mission]
    env_id: str  # Env id 
    metadata: Dict[str, Any] = None  # optional 

    def __str__(self):
        output = ""
        output = "\n==============\n"
        output = f"ENV: {self.env_id}\n\n"
        for m in self.missions: 
            output += f"{m}\n"
        return output
