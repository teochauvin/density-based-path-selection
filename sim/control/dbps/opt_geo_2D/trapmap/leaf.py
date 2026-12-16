import numpy as np 

from .node import Node 
from .xnode import XNode
from .ynode import YNode


class Leaf(Node): 
    """
    A Leaf stores a trapezoid index. It simply represents the trapezdoid inside the DAG. 
    """

    def __init__(self, id:int): 
        """
        Instantiate a Leaf. 

        Attribute:
        ----------
        value: int 
            The identification integer of the leaf. 
        is_obstacle: bool 
            
        """

        super().__init__()
        self.value = id 

    def __repr__(self) -> str: 
        """
        Returns a strin representation of a Leaf. 
        """

        return f"Leaf <-> Trapezoid : {self.value}\n"

    def search(self, p:np.ndarray, q:np.ndarray) -> Node:
        """ 
        Search in a Leaf has no sense, it means the query is over and it should returns itself. 
        """
        return [self]
    
    def extract(self, rightp:np.ndarray=None, acc=None) -> list[Node]: 
        """
        Returns a list of right neighbors candidates.
        """

        return [self] 
    
    def extract_segment(self, segment:np.ndarray, acc:list): 
        """ 
        Extract the leaf as an array. 
        """
        return [self]

    def change_child(self, current:'Node', new:'Node'): 
        """
        Raise error. 
        """
        raise ValueError("Leaf does not have children. ")
    
    

