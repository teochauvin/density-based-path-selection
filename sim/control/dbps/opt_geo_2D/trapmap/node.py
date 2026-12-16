from abc import ABC, abstractmethod
import numpy as np 

class Node(ABC): 
    """
    
    """

    def __init__(self): 
        """
        Instanciate a Node. 

        Attributes:
        -----------
        _parents: list Node 
            Stores the parent of a given node. 
        """

        self._parents:list['Node'] = [] 

    def add_parent(self, new_parent:'Node') -> None: 
        """ 
        Add a new parent in the parent list. 

        Parameters:
        -----------
        new_parent: Node
            The parent node. 
        """
        self._parents.append(new_parent)
        

    #####################
    # ONLY CLASS METHODS 
    #####################

    @classmethod
    def __repr__(self): 
        pass

    @classmethod 
    def search(self, point:np.ndarray): 
        """ Returns the face id in which the point is lying. """
        pass  

    @classmethod
    def change_child(self, current:'Node', new:'Node'): 
        pass

    @classmethod
    def extract(self, point:np.ndarray, acc:list) -> list['Node']: 
        """ Returns a list of right neighbors candidates. """
        pass 

    @classmethod 
    def extract_segment(self, segment:np.ndarray): 
        """ Given a segment, it returns uppers and lowers lists of faces that the segment splits. """
        pass 
