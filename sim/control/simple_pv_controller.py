from .pv_controller import PreferredVelocityController 

import math 

class SimplePreferredVelocityController(PreferredVelocityController):
    """
    Computes the unit velocity vector towards the target position. 
    """

    def __init__(self, targets):
        self.targets = targets 

    def get_preferred_velocity(self, position, i, max_vel):
        vector = (self.targets[i][0] - position[0], self.targets[i][1] - position[1])
        norm = math.sqrt(vector[0]**2 + vector[1]**2) 
        if norm == 0.0: return (0.0, 0.0)
        return (max_vel*vector[0]/norm, max_vel*vector[1]/norm) 

