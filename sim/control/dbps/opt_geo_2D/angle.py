###################
#
# last test : 29/03
#
###################

import numpy as np 

class Angle: 
    """ 
        Angle: represents a [-pi, pi] representation of angles, and provides a set of 
        valid operations. 
    """

    def __init__(self, value:float): 
        self.value = value 
        self.epsilon = 1e-6

    @classmethod
    def safe(cls, value:float): 
        """ Initialize angle in a safe way on [0, pi]U]0, -pi[. -pi does not exist. """
        r = value%(2*np.pi)
        if r == -np.pi: return cls(np.pi)
        elif r > np.pi: return cls(-2*np.pi+r)
        else: return cls(r)

    def __repr__(self): 
        return f"Angle: {self.value}\n" 
    
    def __eq__(self, other) -> bool:
        """ Defines == operator for angles """
        if isinstance(other, float): return abs(other - self.value) < self.epsilon
        elif isinstance(other, int): return other == self.value 
        elif isinstance(other, Angle): return abs(other.value - self.value) < self.epsilon 
        else: raise TypeError("Unsupported operand type(s) for ==: 'Angle' and '{}'".format(type(other).__name__))
    
    def __lt__(self, other) -> bool: 
        """ Defines < operator for angles """
        if isinstance(other, float): return self.value < other
        elif isinstance(other, int): return self.value < other
        elif isinstance(other, Angle): return self.value < other.value
        else: raise TypeError("Unsupported operand type(s) for <: 'Angle' and '{}'".format(type(other).__name__))
    
    def __gt__(self, other): 
        """ Defines > operator for angles """
        if isinstance(other, float): return self.value > other
        elif isinstance(other, int): return self.value > other
        elif isinstance(other, Angle): return self.value > other.value
        else: raise TypeError("Unsupported operand type(s) for >: 'Angle' and '{}'".format(type(other).__name__))
    
    def __leq__(self, other): 
        """ Defines <= operator for angles """
        if isinstance(other, float): return self.value <= other
        elif isinstance(other, int): return self.value <= other
        elif isinstance(other, Angle): return self.value <= other.value
        else: raise TypeError("Unsupported operand type(s) for <=: 'Angle' and '{}'".format(type(other).__name__))

    def __geq__(self, other):
        """ Defines >= operator for angles """
        if isinstance(other, float): return self.value >= other
        elif isinstance(other, int): return self.value >= other
        elif isinstance(other, Angle): return self.value >= other.value
        else: raise TypeError("Unsupported operand type(s) for >=: 'Angle' and '{}'".format(type(other).__name__))

    def __add__(self, other:'Angle') -> 'Angle':
        """ Addition of two angles, returns a safe angle. """
        return Angle.safe(self.value + other.value) 
    
    def __mul__(self, other):
        """ Multiplication with scalar  """
        if isinstance(other, float): return Angle.safe(self.value*other) 
        elif isinstance(other, int): return Angle.safe(self.value*other) 
        else: raise TypeError("Unsupported operand type(s) for *: 'Angle' and '{}'".format(type(other).__name__))
    
    def __neg__(self):
        """ Inverse angle """
        return Angle.safe(-self.value) 
    
    def __mod__(self, other):
        """ Defines modulo for angles. """
        if isinstance(other, float) or isinstance(other, int): 
            if other != 0: return Angle.safe(self.value%other) 
            else: raise ValueError("Error: Division by zero. ")
        elif isinstance(other, Angle): 
            if other.value != 0.: return Angle.safe(self.value%other.value) 
            else: raise ValueError("Error: Division by zero. ")
        else: raise TypeError("Unsupported operand type(s) for %: 'Angle' and '{}'".format(type(other).__name__))

    def rotate_matrix(self) -> np.ndarray: 
        """ returns the 2x2 rotation matrix R(angle) """
        return np.array(
            [[np.cos(self.value), np.sin(self.value)],
            [-np.sin(self.value), np.cos(self.value)]])

    