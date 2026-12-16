#pragma once 

#include "Definition.h"

namespace raystar {

    class Obstacle {
        public: 
            inline Vector2 toNext() {
                return next_->point_ - point_; 
            }

            inline Vector2 toPrev() {
                return prev_->point_ - point_; 
            }

            Obstacle(); 
            Obstacle(Obstacle* prev, Obstacle* next, Vector2 point, size_t obs_id); 

            Obstacle *next_; 
            Obstacle *prev_; 
            
            Vector2 point_; 
            
            size_t obstacle_id_; 



    }; 
}