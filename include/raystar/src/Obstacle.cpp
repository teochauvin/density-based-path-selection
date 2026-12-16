#include "Obstacle.h"

namespace raystar {
	Obstacle::Obstacle() : next_(NULL), prev_(NULL), obstacle_id_(0) { }
    
    Obstacle::Obstacle(Obstacle* prev, Obstacle* next, Vector2 point, size_t obs_id) : 
    next_(next), prev_(prev), point_(point), obstacle_id_(obs_id) { }

}
