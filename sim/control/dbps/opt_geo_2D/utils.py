import numpy as np 


def unit(vector:np.ndarray) -> np.ndarray: 
    """ Return the normalized vector. """
    return vector/np.linalg.norm(vector)

def project_point(segment:np.ndarray, point:np.ndarray) -> np.ndarray:
    """ Project point on segment. [[x1,y1],[x2,y2]]N. shape (2,2) """

    # Convert segment and point to NumPy arrays
    segment = np.array(segment)
    point = np.array(point)

    # Calculate vector u from segment endpoints
    u = segment[1] - segment[0]
    
    # Compute the norm of vector u
    segment_norm = np.linalg.norm(u)
    
    # Project point onto the segment
    if segment_norm > 0: 
        v = point - segment[0]
        p = (u @ v.reshape(-1)) / segment_norm**2 * u + segment[0]  # Projected point
        l = (u @ v.reshape(-1)) / segment_norm**2  # Scalar projection
        
        # Check if the projected point lies within the segment
        if l <= 0: 
            return segment[0]  # If l is less than 0, return the start point of the segment
        elif l >= 1: 
            return segment[1]  # If l is greater than 1, return the end point of the segment
        else: 
            return p  # Otherwise, return the projected point
    else: 
        return segment[0]  # If segment_norm is 0, return the start point of the segment

def is_crossing(segment1:np.ndarray, segment2:np.ndarray) -> bool: 
    """ Returns true if the segment is crossing the other. """

    # print("crossing shape: ", segment1.shape, segment2.shape)

    # Build the 6 vectors
    u1 = segment1[1] - segment1[0]
    v1 = segment1[1] - segment2[0]
    w1 = segment1[1] - segment2[1]

    u2 = segment2[1] - segment2[0]
    v2 = segment2[1] - segment1[0]
    w2 = segment2[1] - segment1[1]

    # Compute cross products using determinant of 2x2 matrices
    cross_uv_1 = np.linalg.det(np.vstack([u1, v1]).T)
    cross_uw_1 = np.linalg.det(np.vstack([u1, w1]).T)

    cross_uv_2 = np.linalg.det(np.vstack([u2, v2]).T)
    cross_uw_2 = np.linalg.det(np.vstack([u2, w2]).T)

    # Conditions 
    cond_1 = cross_uv_1 * cross_uw_1 < 0
    cond_2 = cross_uv_2 * cross_uw_2 < 0

    # Check if at least one of the segments crosses an edge
    return cond_1 and cond_2