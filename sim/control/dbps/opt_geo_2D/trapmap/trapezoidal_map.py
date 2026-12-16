from .trapezoid import Trapezoid
from .dag import DAG 
from .node import Node 
from .leaf import Leaf 

from matplotlib import pyplot as plt 
import numpy as np

class Tmap: 

    def __init__(self, xmin=-5.0, xmax=5.0, ymin=-5.0, ymax=5.0, rot_angle:float=None): 
        """
        Instantiate the trapezoidal map. 

        Attributes: 
        -----------
        decomposition: dict (int, Trapezoid) 
            All the existing trapezoids. 
        inserted_segment: list np.ndarray 
            The list of segment that have been add into the decomposition. 
        root: Node 
            The bounding box associated node (root) 
        dag: DAG 
            The DAG structure. 
        rotation_angle: float 
            The rotation angle between the environment referential and the decomposition referential. 
        center_point: np.ndarray (2, )
            The center of the rotation (common point of the two referentials). 
        """

        self.decomposition:dict[int, Trapezoid] = {}
        self.inserted_segment = []
        root = Leaf(0) 
        self.dag = DAG(root)

        self.center_point = np.array([(xmax+xmin)/2, (ymax+ymin)/2])

        # Init bbox and add the first trapezoid (bbox itself) into the decomposition 
        self.count = 1
        T0 = Trapezoid.bbox(xmin, xmax, ymin, ymax, root) 
        self.decomposition[0] = T0 
    
    def to_env_referential(self, p:np.ndarray):
        """
        Change the tmap referential to the environment referential. 

        Parameters:
        -----------
        p: np.ndarray (2, )
            The point in tmap ref. 

        Returns:
        --------
        The point in the environment referential.
        """

        if self.rotation_angle is None: return p 

        return (p-self.center_point)@self.RT + self.center_point

    def crossed_trapezoids(self, segment:np.ndarray) -> list[int]: 
        """ 
        Returns the sequence of trapezoid ids that the segment crosses. 
        
        Parameters:
        -----------
        segment: np.ndarray (2,2)
            The segment that crossed the trapezoids. 

        Returns:
        --------
        A list of crossed trapezoid ids. 
        """

        # Check the segment is in left to right order
        if segment[0][0] > segment[1][0]: 
            segment = np.array([segment[1], segment[0]])

        # Query to the DAG
        crossed_leaves:list[Leaf] = self.dag.follow_segment(self.decomposition, segment)
        crossed_ids:list[int] = [v.value for v in crossed_leaves]

        return crossed_ids



    def iteration(self, segment:np.ndarray, root_case:bool) -> None:
        """ 
        One iteration of decomposition algorithm. Adding one segment. 
        
        Parameter:
        ----------
        segment: np.ndarray (2,2) 
            The segment to add into the decomposition. 
        state: int
            0: obstale above segment; 1: obstacle below segment; otherwise: no obstacle
        root_case: bool 
            True if the segment is the first one. 
        """

        def custom_sort(arr:np.ndarray) -> np.ndarray:
            """
            X-ordered the segment. 
            NOTE: is that necessary to copy memeory -> change in place would be good.
            """

            p1, p2 = arr[0], arr[1]
            if p1[0] > p2[0]:
                return np.array([p2, p1])
            return arr
        
        # X-order the segment 
        segment = custom_sort(segment)

        # Check that the segment does not have the same x-coordinate with different y-coordinate than another segment. 
        p,q = segment[0], segment[1]
        
        # Add current segment to inserted segment list 
        self.inserted_segment.append(segment)

        # If the crossed leaf is the bounding box, no need to use segment follow method. 
        if not root_case: 
            crossed_leaves:list[Leaf] = self.dag.follow_segment(self.decomposition, segment)
        else: 
            crossed_leaves = [self.dag.root] 

        # Only one crossed leaf, the segment is entirely in a single trapezoid   
        if len(crossed_leaves) == 1:
            
            # Get leaf and trapezoid
            current_leaf = crossed_leaves[0]
            trap_id = current_leaf.value 
            current_trap:Trapezoid = self.decomposition.pop(trap_id)

            # Compute the trapezoid division  
            l, case = current_trap.divide_from_whole_segment(segment)

            # Update decompositon 
            new_trapezoid_indices = []
            for i in range(len(l)): 

                self.decomposition[self.count] = l[i]
                self.decomposition[self.count]._id = self.count 
                new_trapezoid_indices.append(self.count)
                self.count += 1

            ### Update search structure 
            self.dag.update_from_whole_segment(current_leaf, case, segment, new_trapezoid_indices, l)

        # Several leaves are crossed
        if len(crossed_leaves) > 1: 

            new_traps = []
            
            for i in range(len(crossed_leaves)): 
                
                # Get leaf and trapezdoid
                current_leaf = crossed_leaves[i] 
                trap_id = current_leaf.value 
                current_trap:Trapezoid = self.decomposition.pop(trap_id) 

                # If it's the first one, then divide from the left endpoint 
                if i == 0: l, case = current_trap.divide_from_left_endpoint(segment)

                # If it's the last one, then divide from right endpoint 
                elif i == len(crossed_leaves)-1: l,case = current_trap.divide_from_right_endpoint(segment) 

                # Otherwise, divide from middle 
                else: l, case = current_trap.divide_from_edge(segment) 

                # Update decomposition 
                new_trapezoid_indices = [] 
                for j in range(len(l)): 
                    
                    self.decomposition[self.count] = l[j]
                    self.decomposition[self.count]._id = self.count
                    new_trapezoid_indices.append(self.count)
                    self.count += 1

                # Update the search structure
                self.dag.update_from_crossing_segment(current_leaf, case, segment, new_trapezoid_indices, l)
                new_traps += new_trapezoid_indices

            # merge operation for lowers and uppers 
            lowers, uppers = [], []
            traps = [self.decomposition[new_traps[0]]] + list(map(lambda x: self.decomposition[x],new_traps)) + [self.decomposition[new_traps[-1]]]
            uppers = [traps[i] for i in range(len(traps)) if i%2==0] 
            lowers = [traps[i] for i in range(len(traps)) if i%2!=0] 


            # Find upper and lower leaves from this list and check for merges 
            if len(lowers) > 0: 
                t1 = lowers.pop(0)
                for i in range(len(lowers)): 
                    t2 = lowers.pop(0)
                    
                    # check if we haven't already visited this face (value already poped)
                    if t2._id in self.decomposition.keys(): 
                        t2 = self.decomposition[t2._id]
                        if t1.merge(t2): 
                            self.decomposition.pop(t2._id) 
                        else: 
                            t1 = t2 

            if len(uppers) > 0:
                t1 = uppers.pop(0)
                for i in range(len(uppers)): 
                    t2 = uppers.pop(0)

                    # check if we haven't already visited this face (value already poped)
                    if t2._id in self.decomposition.keys(): 
                        t2 = self.decomposition[t2._id]
                        if t1.merge(t2): 
                            self.decomposition.pop(t2._id) 
                        else: 
                            t1 = t2 



    def compute_map(self, segment_list, debug=False) -> None: 
        """ 
        Compute map iterates over the whole set of segments and provide, at the end, the 
        trapezoidal decomposition. 
        
        Parameter:
        ----------
        segment_list: list np.ndarray (2,2)
            The list of segments to consider. 
        state_list: list int 
            The list of segment state values.
            0: obstale above segment; 1: obstacle below segment; otherwise: no obstacle
        """

        N = len(segment_list) 
    
        for i in range(N): 
            self.iteration(segment_list[i], i==0) 
            if debug: self.plot_dec(fill=True, labels=True) 

        if debug: self.plot_dec() 


    def locate(self, point:np.ndarray) -> int: 
        """ 
        Returns the id of the face in which the point lies. 

        Parameter:
        ----------
        point: np.ndarray (2,) 
            The point to locate. 

        Returns:
        --------
        The trapezoid id in which the point lies. 
        """

        faces = self.dag.search(point, point) 

        # If two nodes are returned, it means that the point lies on the edges 
        # between two trapezoid. One might be an obstacle, we need to check. 
        if len(faces) == 1: 
            face = faces[0]
            face_trap_id = face.value 
            face_is_obstacle = self.decomposition[face_trap_id].is_obstacle 
            if face_is_obstacle: 
                raise Exception("The only returned face is an obstacle.")

        for face in faces:
            face_trap_id = face.value 
            face_is_obstacle = self.decomposition[face_trap_id].is_obstacle 

            if not face_is_obstacle: 
                return face.value
            
        raise Exception("No obstacle free face found. ")
                     
    def build_gate_graph(self, adj:dict, faces:dict) -> dict: 
        """
        Build the graph of gates connecting different trapezoids. 

        Parameters:
        -----------
        adj: dict 
            The adjency dictioannary of each gate. 
        faces: dict 
            The different faces. 

        Returns:
        --------
        The gate dictionnary that maps the (i,j),(j,i) -> common edge. 
        """
        
        gates = {}

        for i in adj.keys(): 
            for j in adj[i]: 
                
                edge = np.empty((2,2))

                # find the matching edge between face i and face j 
                # If face j is in the right of face i 
                if faces[j]["center_of_mass"][0] > faces[i]["center_of_mass"][0]: 
                    for r in faces[i]["right_gates"]: 
                        for l in faces[j]["left_gates"]: 
                            if np.allclose(r, l, atol=1e-5):
                                edge = r 
                                break 
                
                # If face j is on the left of face i 
                else: 
                    for l in faces[i]["left_gates"]: 
                        for r in faces[j]["right_gates"]: 
                            if np.allclose(l, r, atol=1e-5):
                                edge = l
                                break 

                gates[min(i,j), max(i,j)] = edge

        return gates 

    def get(self) -> tuple[dict[list], dict]: 
        """ 
        Returns the adjency lists for every face in a dictionnary and the faces dictionnary that 
        stores every relevant information for a given face. 
        """

        N = len(self.decomposition) 
        adj = {}
        faces = {}
        right_neighbors_dic = {}

        for k,v in self.decomposition.items():
            
            # Get geometry 
            """ geo = v.get_geometry() 
            RT, LT, LB, RB  = geo """
            
            # Get the right neighbors of the current face. 
            rightp = v.rightp
            candidates = self.dag.get_immidiate_right_neighbors(rightp) 
            right_neighbors = []

            for c in candidates: 
                other = self.decomposition[c.value]
                if v.is_right_neighbor(other): 
                    right_neighbors.append(c)

            # Sort upper to lower 
            right_neighbors.sort(key=lambda x: self.decomposition[x.value].top[0,1], reverse=True)  
            right_neighbors_dic[k] = len(right_neighbors)

            for n in right_neighbors:
                adj.setdefault(k, []).append(n.value)
                adj.setdefault(n.value, []).append(k) 
            
        for k in adj.keys(): 
            
            # Get geometry of that face 
            v = self.decomposition[k]
            geo = v.get_geometry() 
            RT, LT, LB, RB  = geo 

            # rotate 
            """rot_geo = self.to_env_referential(RT), self.to_env_referential(LT), self.to_env_referential(LB), self.to_env_referential(RB)
            rot_rightp = self.to_env_referential(v.rightp)
            rot_leftp = self.to_env_referential(v.leftp)
            RT, LT, LB, RB  = rot_geo """

            # Get the number of night and left neighbors 
            n_right_neighbors = right_neighbors_dic[k] 
            n_left_neighbors = len(adj[k]) - n_right_neighbors

            # RIGHT gates 
            right_gates = []
            if n_right_neighbors == 2: 
                right_gates.append(np.array([RT, v.rightp])) 
                right_gates.append(np.array([v.rightp, RB])) 
            
            if n_right_neighbors == 1: 
                right_gates.append(np.array([RT, RB])) 

            # LEFT gates 
            left_gates = []
            if n_left_neighbors == 2: 
                left_gates.append(np.array([LT, v.leftp]))
                left_gates.append(np.array([v.leftp, LB])) 
            
            if n_left_neighbors == 1: 
                left_gates.append(np.array([LT, LB])) 

            # faces graph 
            faces[k] = {
                "center_of_mass":np.mean(geo, axis=0), 
                "right_gates": right_gates, 
                "left_gates": left_gates, 
                "adj" : adj[k],
                "geo" : geo 
            }

        return adj, faces
    



                    ########
                    # PLOTS
                    ########


            
    def plot_function_tmap(self): 
        """
        Plot the trapezoidal decomposition.
        """
       
        # plot faces 
        for k,v in self.decomposition.items(): 
            points = v.get_geometry()
            points = np.vstack((points, points[0]))
            circ_points = np.vstack((points, points[0]))
            plt.fill(points[:,0], points[:,1], alpha=0.2)

        # plot vertical edges 
        for k,v in self.decomposition.items(): 
            points = v.get_geometry()
            points = np.vstack((points, points[0]))
            circ_points = np.vstack((points, points[0]))
            plt.plot(circ_points[:,0], circ_points[:,1], "gray", linestyle="dotted")

    def print_neighbors(self): 
        """ 
        Print RIGHT neighbors of each faces. 
        DEBUG FUNCTION.
        """

        for k,v in self.decomposition.items():
            
            rightp = v.rightp
            candidates = self.dag.get_immidiate_right_neighbors(rightp) 
            right_neighbors = []
            for c in candidates: 
                other = self.decomposition[c.value]
                if v.is_right_neighbor(other): 
                    right_neighbors.append(c)


    def plot_dec(self, fill=True, labels=True) -> None: 
        """ 
        Plot the decomposition from a segment list. 
        """

        plt.figure(figsize=(8,8))

        # plot faces 
        for k,v in self.decomposition.items(): 
            points = v.get_geometry()
            points = np.vstack((points, points[0]))
            circ_points = np.vstack((points, points[0]))
            if fill: 
                if v.is_obstacle:
                    plt.fill(points[:,0], points[:,1], "black") 
                else: 
                    plt.fill(points[:,0], points[:,1], alpha=0.5) 
            if labels: plt.text(np.mean(points[:,0]), np.mean([points[:,1]]), v._id, bbox=dict(facecolor='red', alpha=0.5))

        # plot vertical edges 
        for k,v in self.decomposition.items(): 
            points = v.get_geometry()
            points = np.vstack((points, points[0]))
            circ_points = np.vstack((points, points[0]))
            plt.plot(circ_points[:,0], circ_points[:,1], "gray", linewidth=0.5)
            
            """ PLot rightp and leftp points. Useful to debug. 
            plt.scatter(v.rightp[0], v.rightp[1], c="green", alpha=0.5)
            plt.text(v.rightp[0], v.rightp[1]+0.4, "RIGHTP")
            plt.scatter(v.leftp[0], v.leftp[1], c="red", alpha=0.5)  
            plt.text(v.leftp[0], v.leftp[1]-0.4, "LEFTP")"""

        plt.title("Trapezoidal decomposition in local referential.")
        plt.show() 