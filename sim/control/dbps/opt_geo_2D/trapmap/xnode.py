import numpy as np 

from .node import Node 

class XNode(Node): 
    """
    
    """

    def __init__(self, right:Node, left:Node, point:np.ndarray): 
        """
        Instantiate a XNode. 

        Attributes:
        -----------
        right: Node
            The right child node. 
        left: Node
            The left child node. 
        point: np.ndarray 
            The point associated to the Xnode.
        """
        super().__init__() 
        
        self.right = right 
        self.left = left 
        self.point = point

        # Add this node as a parent of its child
        self.left.add_parent(self) 
        self.right.add_parent(self)  

    def __repr__(self): 
        """
        String representation of XNode class. 
        """
        return f"X-Node on point {self.point[0]}(\nLEFT : {self.left.__repr__()}\nRIGHT : {self.right.__repr__()})"

    def search(self, p:np.ndarray, q:np.ndarray) -> Node: 
        """
        Search a segment in the subtree (right or left).

        Parameters:
        -----------
        p: np.ndarray 
            The segment left endpoint. 
        q: np.ndarray 
            The segment right endpoint. 

        Returns:
        --------
        The result of the query in the right or left subtree. 
        """

        if p[0] < self.point[0]: 
            return self.left.search(p,q) 
        else: 
            return self.right.search(p,q)

    def extract(self, rightp:np.ndarray, acc) -> list[Node]: 
        """
        Returns a list of right neighbors candidates.

        Parameters:
        -----------
        rightp: np.ndarray (2,)
            The rightmost point of a given face. 

        Returns:
        --------
        The list of nodes that are returned by right or left subtree. 
        """

        if rightp[0] - self.point[0] >= -1e-5: 
            return self.right.extract(rightp, acc)
        else: 
            return self.left.extract(rightp, acc)
        
    def extract_segment(self, segment:np.ndarray, acc:list) -> list[int]: 
        """
        Given a segment, it returns upper and lower lists of faces that the segment splits. 

        Parameters:
        -----------
        segment: np.ndarray (2,2)
            The segment to look for. 
        acc: list 
            The accumulator list that increases over reccursive calls. 
        """

        p,q = segment[0], segment[1] 

        # The segment is strictly on the right of the Node
        if p[0] > self.point[0] and q[0] > self.point[0]: 
            return self.right.extract_segment(segment, acc) 
        
        # The segment is striclty on the left of the Node 
        elif p[0] < self.point[0] and q[0] < self.point[0]: 
            return self.left.extract_segment(segment,acc)
        
        # THe segment overlaps someway the Node. 
        else: 
            return self.left.extract_segment(segment, acc) + self.right.extract_segment(segment, acc) 
        

    def change_child(self, current:Node, new:Node) -> None: 
        """
        Change the child of a node. 

        Parameters:
        -----------
        current: Node 
            The current node. 
        new: Node 
            The new node. 
        """

        if self.left is current: 
            self.left = new 
        else: 
            self.right = new 