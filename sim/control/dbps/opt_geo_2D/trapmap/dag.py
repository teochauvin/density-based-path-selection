import numpy as np 

from .node import Node 
from .xnode import XNode
from .ynode import YNode
from .leaf import Leaf
from .trapezoid import Trapezoid

import matplotlib.pyplot as plt
import networkx as nx

"""
NOTE: 
This implementation of the DAG for trapezoidal decomposition is built with 6 different sub routines. 
Each one is different because they are 6 different ways of splitting a trapezoid while adding a new segment in the decomposition. 
Still, it might be possition to write a more general way of handling all these cases. 
"""



class DAG: 
    """
    DAG stands for DIrect Acyclic Graph. \\
    The DAG in the trapezoidal decomposition is supposed to store the structure of the decomposition. \\
    Two types of node exist, X and Y nodes. \\
    X nodes divide the parent leaf into two areas (right and left of a given x-coordinate). \\
    Y nodes divide the parent leaf intp two areas (top and bottom of a given segment). \\
    This is not a simple binary tree because a leaf can be referenced by several parents. \\
    The DAG allows us to do queries and locate points in trapezoids in O(logn) time. 
    """

    def __init__(self, root:Node): 
        """
        Instanciate a Direct Acyclic graph. 

        Attributes:
        -----------
        root: Node 
            The root node of the graph. 
        """

        self.root = root 

    def __repr__(self) -> str: 
        """
        Returns a string rerepsentation of the class. 
        """
        return f"DAG root :\n{self.root.__repr__()}"

    def search(self, p:np.ndarray, q:np.ndarray) -> list[Leaf]:
        """
        Search the leaf in which the edge (p,q) lies; 

        Parameters:
        -----------
        p: np.ndarray 
            The startpoint of the edge. 
        q: np.ndarray 
            The endpoint of the edge. 

        Returns:
        --------
        The leaf that contains this edge. 
        """

        return self.root.search(p, q)

    def follow_segment(self, decomposition:list[Trapezoid], segment:np.ndarray) -> list[Leaf]: 
        """ 
        Follow_segment procedure returns the set of faces crossed by a segment in left -> right order.

        Parameters:
        -----------
        decomposition: list Trapezoid
            The spatial description of the trapezoidal decomposition. 
        segment: np.ndarray (2,2) 
            The segment to follow. 

        Returns:
        ---------
        The list of leaves that contains the segment. 
        """

        p,q = segment[0], segment[1] 

        # Look after the leaf 
        leaf:Leaf = self.search(p,q)[0]
        rightp= decomposition[leaf.value].rightp
        leftp= decomposition[leaf.value].leftp
        
        # Initialize the list of crossed trapezoid with the original leaf
        trap_ids:list[int] = [leaf.value]

        # While the segment's endpoint is on the right of the rightmost point of the current trapezoid
        # And while the segment's endpoint is different from the rightmost point. 
        while q[0] >= rightp[0] and not np.all(q == rightp):

            # Compute the segment slope. 
            alpha_seg = (q[1] - p[1])/(q[0]-p[0]) 
            new_trap_id = None 

            # Get right neighbors -> possible candidates for the next crossed trapezoids
            candidates = self.get_immidiate_right_neighbors(rightp) 
            right_neighbors = []
            for c in candidates: 
                if decomposition[trap_ids[-1]].is_right_neighbor(decomposition[c.value]): 
                    right_neighbors.append(c)

            # Sort them uppers to lowers 
            right_neighbors.sort(key=lambda x: decomposition[x.value].top[0,1], reverse=True)
            
            # Find  the actual next face (one of the right neighbors) 
            if len(right_neighbors)>0: 

                upper_right_neighbor = right_neighbors[0] # the uppermost
                lower_right_neighbor = right_neighbors[-1] # the lowermost

                # Check if the segment go above the rightmost point
                # Then, the next crossed trapezoid is the upper right neighbor 
                if alpha_seg*(rightp[0] - p[0]) + p[1] >= rightp[1]:
                    new_trap_id = upper_right_neighbor.value

                # Else, the next crossed trapezoid is the lower right neighbor 
                else: 
                    new_trap_id = lower_right_neighbor.value
                
                # Appent the crossed trapezoid 
                trap_ids.append(new_trap_id)

                # Update the rightmost point 
                rightp = decomposition[new_trap_id].rightp  

            else: 
                break 

        # Return the leaves 
        return list(map(lambda t: decomposition[t].leaf_pointer, trap_ids))
    
    def get_immidiate_right_neighbors(self, rightp:np.ndarray) -> list[Leaf]:
        """ 
        Given the rightmost point of a trapezoid, the DAG returns the set of immidiate right neighbors. 

        Parameters:
        -----------
        rightp: np.ndarray (2,) 
            The rightmost point of a trapezoid. 

        Returns:
        --------
        The list of immidiate right neighbors; 
        """

        candidates:list[Leaf] = self.root.extract(rightp, []) 
        return candidates 
    

    
    # NOTE: obsolete
    '''def get_segment_subtrees(self, segment:np.ndarray): 
        """ Returns lowers and uppers from segment extraction procedure. \\
        O(log n) time. """

        trapezoids = self.root.extract_segment(segment, []) 
        uppers = [trapezoids[i] for i in range(len(trapezoids)) if i%2 == 0]
        lowers = [trapezoids[i] for i in range(len(trapezoids)) if i%2 == 1]
        return lowers, uppers '''
    

    
    def update_from_whole_segment(self, leaf:Leaf, case:str, whole_segment:np.ndarray, id_list:list[int], new_trapezoids:list[Trapezoid]) -> None: 
        """ 
        In the case where the new segment is entirely contained in an existing trapezoid. (WHOLE SEGMENT CASE) \\ 
        Create and update inner nodes from id list to update the DAG structure. 

        Parameter:
        ----------
        leaf: Leaf 
            ?
        case: str
            Gives indications on the type a treatment to do (normal, left, between, other). 
        whole_semgnet: np.ndarray (2,2) 
            The segment that is added in the decomposition. 
        id_list: list int 
            The ids of the new leaves to create. 
        new_trapezoids: list Trapezoid
            The new trapezoids to bind with the new leaves. 
        """

        p, q = whole_segment[0], whole_segment[1]

        # Normal case: 
        # The segment is added entirely in an existing trapezoid and produces 4 new trapezoids. 
        # Upper, Lower, Right and Left. 
        if case == "normal": 
            left, upper, lower, right = id_list

            # Create leaves 
            l_lower = Leaf(lower)
            l_upper = Leaf(upper) 
            l_left = Leaf(left)
            l_right = Leaf(right)

            # Update new trapezoids leaf pointers 
            new_trapezoids[2].leaf_pointer = l_lower 
            new_trapezoids[1].leaf_pointer = l_upper 
            new_trapezoids[3].leaf_pointer = l_right 
            new_trapezoids[0].leaf_pointer = l_left 

            # Build inner nodes 
            inner_nodes = XNode(
                XNode(
                    l_right, 
                    YNode(
                        l_upper, 
                        l_lower, 
                        whole_segment),
                    q), 
                l_left, 
                p)

        # The left case: 
        # The segment is added entirely in an existing trapezoid and produces 3 new trapezoids. 
        # The left endpoint of the segment is on another segment endpoint. 
        # Upper, Lower, Right 
        elif case == "left": 
            upper, lower, right = id_list 

            # Create new leaves 
            l_lower = Leaf(lower)
            l_upper = Leaf(upper)
            l_right = Leaf(right)

            # Update new trapezoids leaf pointers 
            new_trapezoids[1].leaf_pointer = l_lower 
            new_trapezoids[0].leaf_pointer = l_upper 
            new_trapezoids[2].leaf_pointer = l_right 

            # Build inner nodes 
            inner_nodes =XNode(
                l_right,
                YNode(
                    l_upper, 
                    l_lower, 
                    whole_segment),  
                q)
        
        # The between case: 
        # The segment is added entirely in an existing trapezoid and produces 2 new trapezoids. 
        # The left endpoint and the right entpoints of the segment are on another segments endpoint. 
        # Upper, Lower 
        elif case == "between": 
            upper, lower = id_list

            # Create new leaves 
            l_lower = Leaf(lower)
            l_upper = Leaf(upper) 

            # Update new trapezoids leaf pointers 
            new_trapezoids[1].leaf_pointer = l_lower 
            new_trapezoids[0].leaf_pointer = l_upper 

            # Build inner nodes 
            inner_nodes = YNode(
                    l_upper, 
                    l_lower, 
                    whole_segment)
        
        # The else case stands for right case: 
        # The segment is added entirely in an existing trapezoid and produces 3 new trapezoids. 
        # The right endpoint of the segment is on another segment endpoint. 
        # Left, Upper, Lower  
        else: 
            left, upper, lower = id_list 

            # Create new leaves
            l_lower = Leaf(lower)
            l_upper = Leaf(upper) 
            l_left = Leaf(left)

            # Update new trapezoids leaf pointers 
            new_trapezoids[2].leaf_pointer = l_lower 
            new_trapezoids[1].leaf_pointer = l_upper 
            new_trapezoids[0].leaf_pointer = l_left 

            # Build inner nodes 
            inner_nodes = XNode(
                YNode(
                    l_upper, 
                    l_lower, 
                    whole_segment), 
                l_left,
                p) 

        # The parent of the leaf have to point on the new node structure (inner node)
        if len(leaf._parents)>0:
            for parent in leaf._parents: 
                parent.change_child(leaf, inner_nodes)

        # Easy root case 
        else: 
            self.root = inner_nodes

        # Delete the leaf (inner nodes are binded) 
        del leaf


    def update_from_crossing_segment(self, leaf:Leaf, case:str, segment:np.ndarray, id_list:list[int], new_trapezoids:list[Trapezoid]): 
        """ 
        In the case where the new segment is not entirely contained in an existing trapezoid. (CROSSING SEGMENT CASE) \\ 
        Create and update inner nodes from id list to update the DAG structure. 

        Parameter:
        ----------
        leaf: Leaf 
            ?
        case: str
            Gives indications on the type a treatment to do (normal, left, between, other). 
        segment: np.ndarray (2,2) 
            The segment that is added in the decomposition. 
        state: int 
            0: obstale above segment; 1: obstacle below segment; otherwise: no obstacle
        id_list: list int 
            The ids of the new leaves to create. 
        new_trapezoids: list Trapezoid
            The new trapezoids to bind with the new leaves. 
        """

        p, q = segment[0], segment[1]

        # The left_endpoint case: 
        # The segment is added partially in an existing trapezoid and produces 3 new trapezoids. 
        # The left endpoint is inside the current trapezoid, the segment crosses the right edge of the trapezoid. 
        # Left, Upper, Lower  
        if case == "left_endpoint": 
            left, upper, lower = id_list 

            # Create leaves
            l_left = Leaf(left) 
            l_upper = Leaf(upper) 
            l_lower = Leaf(lower) 

            # Update new trapezoids leaf pointers 
            new_trapezoids[0].leaf_pointer = l_left 
            new_trapezoids[1].leaf_pointer = l_upper
            new_trapezoids[2].leaf_pointer = l_lower 

            # Build inner nodes 
            inner_nodes = XNode( 
                YNode(
                    l_upper, 
                    l_lower, 
                    segment),
                l_left, 
                p)


        # The dleft_endpoint case | middle case | dright_endpoint: 
        # The segment is added partially in an existing trapezoid and produces 2 new trapezoids. 
        # The middle happens when the segment endpoints are not in the trapezdoid, the segment crosses the left and right edges of the trapezoid. 
        # The dleft_endpoint happens when the left endpoint is on the left edge of the trapezoid. The segment crosses the right edge of the trapezoid. 
        # the dright_endpoint happens when the right ednpoint is on the right edge of the trapezoid. The segment crossed the left edge of the trapezoid. 
        # Upper, Lower 
        elif case == "dleft_endpoint" or case == "middle" or case == "dright_endpoint": 
            upper, lower = id_list 

            # Create leaves 
            l_upper = Leaf(upper) 
            l_lower = Leaf(lower) 

            # Update new trapezoids leaf pointers
            new_trapezoids[0].leaf_pointer = l_upper 
            new_trapezoids[1].leaf_pointer = l_lower 

            # Build inner nodes 
            inner_nodes = YNode(
                l_upper, 
                l_lower, 
                segment
            )

        # The else case stands for right_endpoint case: 
        # The segment is added partially in an existing trapezoid and produces 3 new trapezoids. 
        # The right endpoint is inside the current trapezoid, the segment crosses the left edge of the trapezoid. 
        # Upper, Lower, Right
        else: 
            upper, lower, right = id_list 

            # Create new leaves 
            l_right = Leaf(right) 
            l_upper = Leaf(upper) 
            l_lower = Leaf(lower) 

            # Update new trapezoids leaf pointers 
            new_trapezoids[0].leaf_pointer = l_upper
            new_trapezoids[1].leaf_pointer = l_lower 
            new_trapezoids[2].leaf_pointer = l_right 

            # Build inner nodes 
            inner_nodes = XNode( 
                l_right, 
                YNode(
                    l_upper, 
                    l_lower, 
                    segment),
                q)
            
        # The parent of the leaf have to point on the new node structure (inner node)    
        if len(leaf._parents)>0:
            for parent in leaf._parents: 
                parent.change_child(leaf, inner_nodes)

        # Easy root case 
        else: 
            self.root = inner_nodes

        # Delete the leaf (inner nodes are binded)  
        del leaf


    

    def get_dag_leaves(self):
        """
        Extract all leaves 
        """

        leaves = []

        def xnode_children(xnode:XNode): 
            left, right = xnode.left, xnode.right 
            return [left, right] 
        
        def ynode_children(ynode:YNode):
            above, below = ynode.above, ynode.below 
            return [above, below] 
        
        
        def get_children(node:Node):
            if isinstance(node, XNode): 
                return xnode_children(node) 
            elif isinstance(node, YNode):
                return ynode_children(node) 
            else: 
                if node not in leaves: 
                    leaves.append(node)
                return []
            
        def rec(node): 
            children = get_children(node) 

            for c in children: 
                rec(c)

        rec(self.root) 
        return leaves 


