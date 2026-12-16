from abc import abstractmethod, ABC
import math
from typing import Tuple

class PreferredVelocityController(ABC): 
    """
    Responsible for the preferred velocity selection. 
    The preferred velocity is a 2D vector. 
    """

    @property
    def dim(self): 
        return 2

    @abstractmethod
    def get_preferred_velocity(self, *args):
        pass 

    def is_target_reached(self, position:Tuple[float, float], target:Tuple[float, float], tol:float=1.0): 
        vector = (target[0] - position[0], target[1] - position[1])
        d = math.sqrt(vector[0]**2 + vector[1]**2)
        return d <= tol 

