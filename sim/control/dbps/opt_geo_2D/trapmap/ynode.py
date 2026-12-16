import numpy as np 

from .node import Node 

class YNode(Node): 
    """
    
    """

    def __init__(self, above:Node, below:Node, edge:np.ndarray): 
        """
        Istantiate a YNode. 

        Attributes:
        -----------
        above: Node
            The node above the segment secribed by the YNode. 
        below: Node 
            The node below the segment described by the YNode 
        edge: np.ndarray 
            The edge represented by the YNode. 
        """

        super().__init__() 
        
        self.above = above 
        self.below = below 
        self.edge = edge

        # Add itself as parent of its child 
        self.above.add_parent(self) 
        self.below.add_parent(self)  

    def __repr__(self): 
        """
        The string representation of YNode
        """
        return f"Y-Node on segment [{self.edge[0]}; {self.edge[1]}](\nABOVE : {self.above.__repr__()}\n\BELOW : {self.below.__repr__()})"

    def search(self, point1:np.ndarray, point2:np.ndarray):
        """
        Search a segment in the subtree (right or left).

        Parameters:
        -----------
        point1: np.ndarray 
            The segment left endpoint. 
        point2: np.ndarray 
            The segment right endpoint. 

        Returns:
        --------
        The result of the query in the right or left subtree. 
        """

        # Project the point1 on the YNode's edge 
        p,q = self.edge[0], self.edge[1] 
        projected_y = (q[1] - p[1])/(q[0] - p[0])*(point1[0] - p[0]) + p[1]

        # The projection strictly is above point1. The research continues below the YNode's edge. 
        if projected_y > point1[1]: 
            return self.below.search(point1, point2) 
        
        # The projection strictly is below point1. The research continues above the YNode's edge. 
        elif projected_y < point1[1]: 
            return self.above.search(point1, point2)
        
        # Otherwise, compare point2 the same way.  
        else: 
            projected_y = (q[1] - p[1])/(q[0] - p[0])*(point2[0] - p[0]) + p[1]

            if projected_y > point2[1]: 
                return self.below.search(point1, point2) 
            elif projected_y < point2[1]: 
                return self.above.search(point1, point2)
            
            # If the point is exactly on the edge then return the two values 
            else: 
                above = self.above.search(point1, point2) 
                below = self.below.search(point1, point2) 

                return above + below

        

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

        # Compute the projection of rightp on the YNode's edge 
        p,q = self.edge[0], self.edge[1] 
        projected_y = (q[1] - p[1])/(q[0] - p[0])*(rightp[0] - p[0]) + p[1]

        # The projection is stricly above rightp. The search continues below the YNode's edge.  
        if projected_y > rightp[1]: 
            return self.below.extract(rightp, acc)
        
        # The projection is stricly below rightp. The search continues above the YNode's edge.  
        if projected_y < rightp[1]: 
            return self.above.extract(rightp, acc)
        
        # The projection is equal to rightp. The search continues below  and above the YNode's edge.  
        if projected_y == rightp[1]: 
            tmp1 = self.above.extract(rightp, acc)
            tmp2 = self.below.extract(rightp, acc)
            return tmp1 + tmp2
        
    def extract_segment(self, segment:np.ndarray, acc:list): 
        """
        Given a segment, it returns upper and lower lists of faces that the segment splits. 

        Parameters:
        -----------
        segment: np.ndarray (2,2)
            The segment to look for. 
        acc: list 
            The accumulator list that increases over reccursive calls. 
        """

        # If the YNode's edge is exactly the input segment. The search continues below and above the YNode's edge. 
        if np.all(self.edge == segment): 
            return self.above.extract_segment(segment, acc) + self.below.extract_segment(segment, acc)
        
        # Otherwise, 
        else: 

            # Compute projections of segment endpoints on the YNode's edge 
            p,q = self.edge[0], self.edge[1] 
            projected_y = (q[1] - p[1])/(q[0] - p[0])*(segment[0][0] - p[0]) + p[1]
            projected_y_2 = (q[1] - p[1])/(q[0] - p[0])*(segment[1][0] - p[0]) + p[1]

            # If the projected point of the left endpoint of the segment is above the segment. 
            # The search continues below de YNode's segment 
            if projected_y > segment[0][1]:
                return self.below.extract_segment(segment, acc) 
            
            # If the projected point of the left endpoint of the segment is below the segment. 
            # The search continues above de YNode's segment 
            elif projected_y < segment[0][1]: 
                return self.above.extract_segment(segment, acc)
            
            # Otherwise, compare the right endpoint of the segment in the same way. 
            else: 
                if projected_y_2 > segment[1][1]: 
                    return self.below.extract_segment(segment, acc) 
                elif projected_y_2 < segment[1][1]: 
                    return self.above.extract_segment(segment, acc) 
                else: 
                    return self.below.extract_segment(segment, acc) + self.above.extract_segment(segment, acc) 

 
    def change_child(self, current:Node, new:Node): 
        """
        Change the child of a node. 

        Parameters:
        -----------
        current: Node 
            The current node. 
        new: Node 
            The new node. 
        """
        
        if self.above is current: 
            self.above = new 
        else: 
            self.below = new 