import numpy as np 
import math
from matplotlib import pyplot as plt

from .node import Node 
from .leaf import Leaf
from ..angle import Angle
from ..utils import * 



class Trapezoid: 
    """
    The Trapezoid class represent the geometry of the trapezoid face. \\
    It includes all division methods. They are 6 different ways of dividing a face into subfaces. 
    """

    def __init__(self, leftp:np.ndarray, rightp:np.ndarray, top:np.ndarray, bottom:np.ndarray, leaf:Leaf=None): 
        """
        Instanciate a Trapezoid. 

        Attributes:
        -----------
        leftp: np.ndarray (2,)
            The leftmost point representing the trapezoid. 
        rightp: np.ndarray (2,)
            The rightmost point representing the trapezoid. 
        top: np.ndarray (2,2)
            The top edge. 
        bottom: np.ndarray (2,2)
            The bottom edge. 
        leaf_pointer: Leaf 
            The DAG Node associated to this trapezoid. 
        _id: int 
            Identification integer. 
        is_obstacle: bool
            True if the trapezoid is a description of an obstacle.
        """

        self.leftp = leftp
        self.rightp = rightp
        self.top = top 
        self.bottom = bottom 
        self.leaf_pointer:Leaf = leaf 
        self._id = 0 
        self.is_obstacle = False

        self.geometry = self.compute_geometry()

    def __repr__(self) -> str:
        """
        Represents the Trapezoid as a string. 
        """ 
        return f"leftp: {self.leftp}, rightp:{self.rightp} bottom: {self.bottom[0]} -> {self.bottom[1]} top: {self.top[0]} -> {self.top[1]}\n\n"


    @classmethod
    def bbox(cls, xmin:int, xmax:int, ymin:int, ymax:int, leaf:Leaf): 
        """ 
        Create the bounding box face. 

        Parameters:
        -----------
        xmin: int 
        xmax: int 
        ymin: int 
        ymax: int 
        leaf: Leaf 
            The associated leaf. 
        """

        leftp = np.array([xmin, ymin]) 
        rightp = np.array([xmax, ymin])
        bottom = np.array([[xmin, ymin], [xmax, ymin]]) 
        top = np.array([[xmin, ymax], [xmax, ymax]])

        return cls(leftp, rightp, top, bottom, leaf) 
    
    def rotate(self, ref_point:np.ndarray, angle:float) -> None:
        """
        Rotate the geometry of angle. 

        Parameters:
        -----------
        ref_point: np.ndarray (2,) 
            The point from which the rotation is computed. 
        angle: float
            The rotation angle. 
        """

        # The rotation matrix 
        R = np.array([
            [np.cos(angle), -np.sin(angle)], 
            [np.sin(angle), np.cos(angle)]])
        
        # Rotate the top and bottom edges 
        t1, t2 = self.top[0], self.top[1]
        b1, b2 = self.bottom[0], self.bottom[1]

        t1 = (self.top[0]-ref_point)@R + ref_point
        t2 = (self.top[1]-ref_point)@R + ref_point
        b1 = (self.bottom[0]-ref_point)@R + ref_point
        b2 = (self.bottom[1]-ref_point)@R + ref_point

        #print(t1,t2,b1,b2)

        self.top = np.array([t1,t2])
        self.bottom = np.array([b1,b2])

        # Rotate leftp and rightp points 
        self.leftp = (self.leftp-ref_point)@R + ref_point
        self.rightp = (self.rightp-ref_point)@R + ref_point

        # print(self.leftp, self.rightp)

    def project_on_top(self, point:np.ndarray) -> np.ndarray:
        """ 
        Project a point on the top face's edge. 

        Parameters:
        -----------
        point: np.ndarray (2,)
            The point to project. 

        Returns:
        --------
        The projected point on the top edge; 
        """ 

        p_top, q_top = self.top[0], self.top[1]
        alpha_top = (q_top[1] - p_top[1])/(q_top[0]-p_top[0]) 

        return np.array([point[0], alpha_top*(point[0] - p_top[0]) + p_top[1]])
    

    def project_on_bot(self, point:np.ndarray) -> np.ndarray: 
        """ 
        Project a point on the bottom face's edge. 

        Parameters:
        -----------
        point: np.ndarray (2,)
            The point to project. 

        Returns:
        --------
        The projected point on the bottom edge; 
        """

        p_bottom, q_bottom = self.bottom[0], self.bottom[1] 
        alpha_bot = (q_bottom[1] - p_bottom[1])/(q_bottom[0]-p_bottom[0]) 

        return np.array([point[0], alpha_bot*(point[0] - p_bottom[0]) + p_bottom[1]])
    
    def compute_geometry(self) -> np.ndarray:
        """
        Computes the trapezoid vertices once for all. 
        """

        # Otherwise, compute it and return it 
        p_top, q_top = self.top[0], self.top[1] 
        p_bottom, q_bottom = self.bottom[0], self.bottom[1] 

        if (q_top[0]-p_top[0]) != 0.0: 
            alpha_top = (q_top[1] - p_top[1])/(q_top[0]-p_top[0])
        else: 
            alpha_top = (q_top[1] - p_top[1])/1e-5

        if (q_bottom[0]-p_bottom[0]) != 0.0:
            alpha_bot = (q_bottom[1] - p_bottom[1])/(q_bottom[0]-p_bottom[0]) 
        else: 
            alpha_bot = (q_bottom[1] - p_bottom[1])/1e-5

        # Compute the 4 points 
        RU = np.array([self.rightp[0], alpha_top*(self.rightp[0] - p_top[0]) + p_top[1]])
        RB = np.array([self.rightp[0], alpha_bot*(self.rightp[0] - p_bottom[0]) + p_bottom[1]])
        LU = np.array([self.leftp[0], alpha_top*(self.leftp[0] - p_top[0]) + p_top[1]])
        LB = np.array([self.leftp[0], alpha_bot*(self.leftp[0] - p_bottom[0]) + p_bottom[1]])

        # Right denerated case (the top and bottom edges of the face touches each other on their right endpoint)
        if np.all(q_bottom == q_top): 
            return np.array([RU, LU, LB, RU])
        
        # Left denerated case (the top and bottom edges of the face touches each other on their left endpoint)
        elif np.all(p_bottom == p_top): 
            return np.array([RU, LU, LU, RB]) 
        
        # Normal case 
        else: 
            return np.array([RU, LU, LB, RB])


    def get_geometry(self) -> list[np.ndarray]: 
        """ 
        Return the 3-4 points the defines the trapezoids (upper right, upper left, lower right, lower left).
        """

        # NOTE: if I don't recompute the coordinates each time, it does not work 
        # Already computed -> return  
        """if isinstance(self.geometry, np.ndarray): 
            print("works")
            return self.geometry
        else: 
            self.geometry = self.compute_geometry()
        """
        # self.geometry = self.compute_geometry()

        return self.geometry
        

    def project(self, point:np.ndarray) -> np.ndarray:
        """ 
        Project a point on a trapezoid. Special case of polygon projection. 

        Parameters:
        -----------
        point: np.ndarray (2,)
            The point to project. 

        Returns:
        --------
        The projected point. 
        """

        # The edges of the trapezoid face. 
        trap_points = self.get_geometry()
        segments = np.stack((trap_points[:-1], trap_points[1:]), axis=1)
        
        # Map function in numpy 
        projected_points = np.array([project_point(s, point) for s in segments])
        id_min = np.argmin(np.linalg.norm(projected_points-point, axis=1))

        return projected_points[id_min] 


    def merge(self, other:'Trapezoid') -> bool: 
        """ 
        Find out if two trapezoid should merge, merge them and update the search structure. \\
        
        Parameters:
        -----------
        other: Trapezoid
            The other trapezoid. 
        """

        # Get geometries 
        geometry = self.get_geometry() 
        geometry_other = other.get_geometry() 
        RT, LT, LB, RB = geometry 
        RT_other, LT_other, LB_other, RB_other = geometry_other

        # If the other trapezoid left edge is equal to the current trapezoid right edge. 
        # If the two top edges are colinear. 
        # If the two bottom edges are colinear. 
        if np.all(RT == LT_other) and np.all(RB == LB_other) and abs(np.cross(RT-LT, RT_other-LT_other)) < 1e-5 and abs(np.cross(RB-LB, RB_other-LB_other)) < 1e-5:
            
            # Update the geometry of the current trapezoid (merge) 
            self.rightp = other.rightp 
            self.top = np.array([LT, RT_other]) 
            self.bottom = np.array([LB, RB_other]) 

            # Update geometry
            self.geometry = self.compute_geometry() 

            # Create a new leaf
            new_leaf = Leaf(self._id) 

            # Make the parents of the two trapezoids point to the new leaf (merged trapezooids) 
            for parent in self.leaf_pointer._parents: 
                parent.change_child(self.leaf_pointer, new_leaf)
                new_leaf.add_parent(parent)

            for parent in other.leaf_pointer._parents: 
                parent.change_child(other.leaf_pointer, new_leaf)
                new_leaf.add_parent(parent)
            
            # Update pointers 
            del other.leaf_pointer
            self.leaf_pointer = new_leaf 

            # Merge OK
            return True  
        
        else:

            # Merge NON OK
            return False


    def is_right_neighbor(self, other:'Trapezoid') -> bool: 
        """ 
        Find out if a trapezoid is one of the right neighbors of the considered face.\\
        
        Parameters:
        -----------
        other: Trapezoid
            The other trapezoid. 
        """

        # Get geometries
        geometry = self.get_geometry() 
        geometry_other = other.get_geometry()

        RT, LT, LB, RB = geometry 
        RT_other, LT_other, LB_other, RB_other = geometry_other

        eps = 1e-5

        if (RT[1]-RB[1])**2 + (RT[0]-RB[0])**2 < eps**2: 
            return False 
        
        dx = LB_other[0] - RB[0]
        L = max(0, min(RT[1], LT_other[1]) - max(RB[1], LB_other[1]))

        if (L >= eps and -eps < dx < eps): 
            return True 
        
        return False 
    
    def divide_from_left_endpoint(self, segment:np.ndarray) -> tuple[list['Trapezoid'], str]:
        """ 
        Divide from left endpoint is used when the segment crosses several faces, this function compute the 
        leftmost face decomposition. Two subcases : normal and degenerated. \\
        
        Parameters:
        -----------
        segment: np.ndarray (2,2)
            The segment that crosses trapezoids. 

        Returns:
        --------
        The list of crossed trapezoid and the case required to update the DAG. 
        """ 

        # Get geometries 
        geometry = self.get_geometry() 
        RT, LT, LB, RB = geometry 

        # Compute the segment slope and the intersection between the segment and the right edge of the trapezoid. 
        p,q = segment[0], segment[1]
        alpha = (q[1] - p[1])/(q[0] - p[0]) 
        q_on_border = np.array([RB[0], alpha*(RB[0] - p[0]) + p[1]])

        # Projection of p on top and bottom trapezoid edges 
        pt = self.project_on_top(p) 
        pb = self.project_on_bot(p)
        
        # The left ednpoint of the segment is inside the trapezoid. The segment crosses the right edge of the trapezoid. 
        if not np.all(p == self.leftp):  # previous if np.all(p != self.leftp):

            # The left trapezoid. 
            left_trap = Trapezoid(self.leftp, p, np.array([LT, pt]), np.array([LB, pb])) 

            # The upper and lower trapezoids
            if q_on_border[1] < self.rightp[1]: 
                upper_trap = Trapezoid(p, self.rightp, np.array([pt, RT]), np.array([p, q_on_border])) 
                lower_trap = Trapezoid(p, RB, np.array([p, q_on_border]), np.array([pb, RB])) 
            else: 
                upper_trap = Trapezoid(p, RT, np.array([pt, RT]), np.array([p, q_on_border])) 
                lower_trap = Trapezoid(p, self.rightp, np.array([p, q_on_border]), np.array([pb, RB])) 

            return [left_trap, upper_trap, lower_trap], "left_endpoint"

        # The left endpoint of the segment is on the top and bottom edges left endpoints. The segment crosses the right edge of the trapezoid. 
        else: 

            # The upper and lower trapezoids
            if q_on_border[1] < self.rightp[1]: 
                upper_trap = Trapezoid(p, self.rightp, np.array([pt, RT]), np.array([p, q_on_border])) 
                lower_trap = Trapezoid(p, RB, np.array([p, q_on_border]), np.array([pb, RB])) 
            else: 
                upper_trap = Trapezoid(p, RT, np.array([pt, RT]), np.array([p, q_on_border])) 
                lower_trap = Trapezoid(p, self.rightp, np.array([p, q_on_border]), np.array([pb, RB])) 

            return [upper_trap, lower_trap], "dleft_endpoint"

    def divide_from_right_endpoint(self, segment:np.ndarray) -> tuple[list['Trapezoid'], str]: 
        """ 
        Divide from right endpoint is used when the segment crosses several faces, this functions computes the 
        decomposition of the rightmost face. Two subcases : normal and degenerated. \\ 
        
        Parameters:
        ----------
        segment: np.ndarray (2,2)
            The segment that crosses the trapezoids. 
        """

        # Get the geometry 
        geometry = self.get_geometry() 
        RT, LT, LB, RB = geometry 
        
        # Compute the segment slope and the intersection between the segment and the right edge of the trapezoid. 
        p,q = segment[0], segment[1]
        alpha = (q[1] - p[1])/(q[0] - p[0]) 
        p_on_border = np.array([LB[0], alpha*(LB[0] - p[0]) + p[1]])

        # Compute the projection of the right endpoint of the segment on the trapezoid top and bottom edges. 
        qt = self.project_on_top(q) 
        qb = self.project_on_bot(q)
        
        # The right ednpoint of the segment is inside the trapezoid. The segment crosses the left edge of the trapezoid. 
        if not np.all(q == self.rightp): 

            # The right trapezoid
            right_trap = Trapezoid(q, self.rightp, np.array([qt, RT]), np.array([qb, RB])) 

            # The upper and left trapezoids. 
            if p_on_border[1] < self.leftp[1]: 
                upper_trap = Trapezoid(self.leftp, q, np.array([LT, qt]), np.array([p_on_border, q])) 
                lower_trap = Trapezoid(LB, q, np.array([p_on_border, q]), np.array([LB, qb])) 
            else:
                upper_trap = Trapezoid(LT, q, np.array([LT, qt]), np.array([p_on_border, q])) 
                lower_trap = Trapezoid(self.leftp, q, np.array([p_on_border, q]), np.array([LB, qb])) 

            return [upper_trap, lower_trap, right_trap], "right_endpoint"

        # The right endpoint of the segment is on the top and bottom edges left endpoints. The segment crosses the right edge of the trapezoid.
        else: 

            # The upper and lower trapezoids
            if p_on_border[1] < self.leftp[1]: 
                upper_trap = Trapezoid(self.leftp, q, np.array([LT, qt]), np.array([p_on_border, q])) 
                lower_trap = Trapezoid(LB, q, np.array([p_on_border, q]), np.array([LB, qb])) 
            else:
                upper_trap = Trapezoid(LT, q, np.array([LT, qt]), np.array([p_on_border, q])) 
                lower_trap = Trapezoid(self.leftp, q, np.array([p_on_border, q]), np.array([LB, qb])) 

            return [upper_trap, lower_trap], "dright_endpoint"


    def divide_from_edge(self, segment:np.ndarray) -> tuple[list['Trapezoid'], str]: 
        """ 
        Divide from edge is used when segment is crossing several faces, this function computes the
        decomposition of all faces between the leftmost and rightmost faces. \\
        There is only one subcase, the middle faces always split in two face (upper and lower). \\
        
        Parameters:
        -----------
        segment: np.ndarray (2,2)
            The segment that crosses the trapezoids.
        
        """

        # Get geometry 
        geometry = self.get_geometry() 
        RT, LT, LB, RB = geometry 
        p,q = segment[0], segment[1]

        # Compute the segment slope and the intersection between the segment and the right and left trapezoid edges. 
        alpha = (q[1] - p[1])/(q[0] - p[0]) 
        p_on_border = np.array([LB[0], alpha*(LB[0] - p[0]) + p[1]]) 
        q_on_border = np.array([RB[0], alpha*(RB[0] - p[0]) + p[1]]) 
        
        # Compute the projection of the left endpoint on the bottom and top trapezoid edges
        qt = self.project_on_top(q) 
        qb = self.project_on_bot(q)

        # Trapezoid shape depends on the relative position of edge endpoints and rightp/leftp points. 
        if p_on_border[1] < self.leftp[1] and q_on_border[1] < self.rightp[1]: 
            upper_trap = Trapezoid(self.leftp, self.rightp, np.array([LT, RT]), np.array([p_on_border, q_on_border])) 
            lower_trap = Trapezoid(LB, RB, np.array([p_on_border, q_on_border]), np.array([LB, RB])) 

        elif p_on_border[1] > self.leftp[1] and q_on_border[1] > self.rightp[1]: 
            upper_trap = Trapezoid(LT, RT, np.array([LT, RT]), np.array([p_on_border, q_on_border])) 
            lower_trap = Trapezoid(self.leftp, self.rightp, np.array([p_on_border, q_on_border]), np.array([LB, RB])) 

        elif p_on_border[1] > self.leftp[1] and q_on_border[1] < self.rightp[1]: 
            upper_trap = Trapezoid(LT, self.rightp, np.array([LT, RT]), np.array([p_on_border, q_on_border])) 
            lower_trap = Trapezoid(self.leftp, RT, np.array([p_on_border, q_on_border]), np.array([LB, RB])) 

        else: 
            upper_trap = Trapezoid(self.leftp, RT, np.array([LT, RT]), np.array([p_on_border, q_on_border])) 
            lower_trap = Trapezoid(LB, self.rightp, np.array([p_on_border, q_on_border]), np.array([LB, RB])) 

        return [upper_trap, lower_trap], "middle" 


    def divide_from_whole_segment(self, whole_segment:np.ndarray) -> tuple[list['Trapezoid'], str]: 
        """ 
        Handle the cases where the segment is inside the trapezoid. \n
        Deals with both degenerated and non_degenrated cases. 

        Parameters:
        -----------
        whole_segment: np.ndarray (2,2)
            The segment that crosses no other trapezoids. 
        
        """
        
        # Get geometry 
        p,q = whole_segment[0], whole_segment[1]
        geometry = self.get_geometry()
        RT, LT, LB, RB = geometry 

        # Compute projections on top and bottom edges
        pt = self.project_on_top(p) 
        qt = self.project_on_top(q) 
        pb = self.project_on_bot(p)
        qb = self.project_on_bot(q) 

        # The segment endpoints are the right and left most points of the trapezoid
        if np.all(p==self.leftp) and np.all(q==self.rightp):

            # The lower and upper trapezoids 
            lower_trap = Trapezoid(p, q, whole_segment, np.array([pb, qb])) 
            upper_trap = Trapezoid(p, q, np.array([pt, qt]), whole_segment)

            return [upper_trap, lower_trap], "between"
        
        # The segment left endpoint is the leftmost point of the trapezoid. 
        elif np.all(p==self.leftp) and not np.all(q==self.rightp): 

            # Upper, Lower and Right trapezoids 
            upper_trap = Trapezoid(p, q, np.array([pt, qt]), whole_segment) 
            lower_trap = Trapezoid(p, q, whole_segment, np.array([pb, qb])) 
            right_trap = Trapezoid(q, self.rightp, np.array([qt, RT]), np.array([qb, RB])) 

            # x-ordered
            return [upper_trap, lower_trap, right_trap], "left"

        # right degenerated case 
        elif np.all(q==self.rightp) and not np.all(p==self.leftp):

            left_trap = Trapezoid(self.leftp, p, np.array([LT, pt]), np.array([LB, pb])) 
            upper_trap = Trapezoid(p, q, np.array([LT, qt]), whole_segment) 
            lower_trap = Trapezoid(p, q, whole_segment, np.array([pb, RB])) 
            
            # x-ordered
            return [left_trap, upper_trap, lower_trap], "right"

        # No degenerated case, the segment endpoints are inside the trapezoid. 
        else: 

            # Left, Right, Upper, Lower trapezoids
            left_trap = Trapezoid(self.leftp, p, np.array([LT, pt]), np.array([LB, pb])) 
            right_trap = Trapezoid(q, self.rightp, np.array([qt, RT]), np.array([qb, RB])) 
            upper_trap = Trapezoid(p, q, np.array([pt, qt]), whole_segment) 
            lower_trap = Trapezoid(p, q, whole_segment, np.array([pb, qb])) 

            # x-ordered
            return [left_trap, upper_trap, lower_trap, right_trap], "normal"



