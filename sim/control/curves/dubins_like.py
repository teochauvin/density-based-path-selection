import numpy as np 
import matplotlib.pyplot as plt 
import math 


class Dubins_Like_Curves:

    def __init__(self, waypoints, orientations, radius):
        self.waypoints = waypoints 
        self.orientations = orientations 
        self.radius = radius 
        self.segments = np.zeros((waypoints.shape[0], 2, 2))
        self.thetas = np.zeros((waypoints.shape[0]-1))
        self.arcs = np.zeros((waypoints.shape[0]-2, 3)) 
        self.lengths = np.zeros((2*waypoints.shape[0]-3))
        self.cumulative_lengths = np.zeros((2*waypoints.shape[0]-3))
        self.total_lengths = 0.0 

        self.build_pieces()

    def build_pieces(self):

        def find_t(p1, p2, r1, r2, s1, s2):
            x1, y1 = p1[0], p1[1] 
            x2, y2 = p2[0], p2[1] 

            d = math.sqrt((x2-x1)**2 + (y2-y1)**2) 
            phi = math.atan2((y2-y1),(x2-x1)) 
            norm_d = np.clip((s2*r2 - s1*r1)/d,-1,1)

            theta = math.acos(norm_d) + phi 

            p = p1 - s1*r1*np.array([math.cos(theta), math.sin(theta)]) 
            q = p2 - s2*r2*np.array([math.cos(theta), math.sin(theta)]) 

            return p,q,theta
        
        # Compute segments 
        for i in range(self.waypoints.shape[0]-1): 
            p,q,theta = find_t(self.waypoints[i], self.waypoints[i+1], self.radius[i], self.radius[i+1], self.orientations[i], self.orientations[i+1])
            self.segments[i] = (p, q)
            self.thetas[i] = theta 
            self.lengths[2*i] = np.linalg.norm(p-q)

        for i in range(self.waypoints.shape[0]-2): 
            angle_in = self.thetas[i] 
            angle_out = self.thetas[i+1] 
            p = - self.orientations[i+1]*self.radius[i+1]*np.array([math.cos(angle_in), math.sin(angle_in)]) 
            q = - self.orientations[i+1]*self.radius[i+1]*np.array([math.cos(angle_out), math.sin(angle_out)]) 
            cos = (p[0]*q[0] + p[1]*q[1])/(self.radius[i+1]**2)
            alpha = math.asin((p[0]*q[1] - p[1]*q[0])/(self.radius[i+1]**2)) if cos > 0 else math.pi - math.asin((p[0]*q[1] - p[1]*q[0])/(self.radius[i+1]**2))

            self.arcs[i] = (angle_in, angle_out, alpha) 
            l = (2*math.pi - abs(alpha))*self.radius[i+1] if alpha*self.orientations[i+1] < 0 else abs(alpha)*self.radius[i+1]
            self.lengths[2*i+1] = l 
        
        self.cumulative_lengths = np.cumsum(self.lengths)
        self.total_lengths = np.sum(self.lengths) 

    def eval(self, i, cl, t): 
            
        internal_t = (t*self.total_lengths - cl)/self.lengths[i] 
         
        # arc case 
        if i % 2 == 1: 
            k = (i-1)//2 
            theta = 0.0 
            angle_in, angle_out, alpha = self.arcs[k]
            if self.orientations[k+1] > 0 and alpha > 0: 
                theta = (angle_in + abs(alpha)*internal_t)
            if self.orientations[k+1] > 0 and alpha < 0:  
                theta = (angle_in + (2*math.pi - abs(alpha))*internal_t)
            if self.orientations[k+1] < 0 and alpha < 0: 
                theta = (angle_in - abs(alpha)*internal_t)
            if self.orientations[k+1] < 0 and alpha > 0: 
                theta = (angle_in - (2*math.pi - abs(alpha))*internal_t)

            u = -self.orientations[k+1]*self.radius[k+1]*np.array([math.cos(theta), math.sin(theta)])
            f =  self.waypoints[k+1] + u
            df = np.array([math.sin(theta), -math.cos(theta)])
            ddf = -u/self.radius[k+1]
            

        # segment case 
        if i % 2 == 0:
            k = i//2 
            p, q = self.segments[k,0,:], self.segments[k,1,:]
            f = p + (q-p)*internal_t
            df = (q-p)/self.lengths[i] 
            ddf = np.zeros(2)

        
        return f, df, ddf 
    
    # NOTE: not efficient /!\ 
    def sample(self, n) -> np.ndarray:
        """
        Sample n regularly spaced points on the curve. 

        n : int 
            The number of samples. 

        Returns the (N,2) array of samples. 
        """

        samples = np.zeros((n,2)) 
        for i in range(n): 
            t = i/n
            samples[i] = self.__call__(t)[0]
        return samples 

    # NOTE: not efficient /!\
    def __call__(self, t):
        for i in range(self.lengths.shape[0]-1): 
            if self.cumulative_lengths[i]/self.total_lengths < t and self.cumulative_lengths[i+1]/self.total_lengths >= t: 
                return self.eval(i+1, self.cumulative_lengths[i], t)
        return self.eval(0, 0.0, t)
    
    def plot(self):

        fig, ax = plt.subplots()
        plt.plot(self.waypoints[:,0], self.waypoints[:,1], '-b') 

        # piecewise curve 
        for i in range(self.waypoints.shape[0]): 
            circle = plt.Circle(self.waypoints[i], self.radius[i], fill=False)
            ax.add_patch(circle)

        # segments 
        for i in range(self.segments.shape[0]): 
            p, q = self.segments[i,0,:], self.segments[i,1,:]
            plt.plot([p[0], q[0]], [p[1], q[1]], '-r')

        # curves 
        for i in range(self.waypoints.shape[0]-2): 
            angle_in, angle_out, _ = self.arcs[i]
            p_in = self.waypoints[i+1] - self.orientations[i+1]*self.radius[i+1]*np.array([math.cos(angle_in), math.sin(angle_in)]) 
            p_out = self.waypoints[i+1] - self.orientations[i+1]*self.radius[i+1]*np.array([math.cos(angle_out), math.sin(angle_out)]) 
            plt.scatter(p_in[0], p_in[1], color="green")
            plt.scatter(p_out[0], p_out[1], color="red")

        plt.show()
