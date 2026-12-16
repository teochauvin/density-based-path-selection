import math 

def _meters_to_latlon(lat:float, lon:float, distance_meters:float) -> tuple[float, float]: 
    """ The approximation made is to consider the Earth perfectly spherical. """

    # Earth radius in meters
    R = 6378137.0
    
    # Convert meters to degrees (approximation)
    # (see README.md : approximations)  
    lat_offset = distance_meters / R
    lon_offset = distance_meters / (R * math.cos(math.pi * lat / 180))

    # Calculate new lat/lon
    lat_new = lat + (lat_offset * 180 / math.pi)
    lon_new = lon + (lon_offset * 180 / math.pi)
    
    return lat_new, lon_new
