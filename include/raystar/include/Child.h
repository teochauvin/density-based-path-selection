#pragma once 

#include "Definition.h"
#include "Obstacle.h" 

namespace raystar
{
    
    class Child {

        public:

            // The index of its node (ie. i th ...)
            int node_id_;

            // The index of itself (ie. j th ...)
            int child_id_;

            // Child point 
            Obstacle* obs_; 

            // Ray angle that forms the gap 
            // If is left: angles are balayed in in increasing order 
            // Otherwise in decreasing order 
            // Example: 0.7, 4.26, false -> 0.7 to 4.26 through 0. 
            double gap_; 
            bool is_a_left_gap_;

            double child_g_cost_; // The accumulated distance from the starting location to c
            double child_h_cost_; // The heuristic cost

            Child(int node_index, int child_index, Obstacle* obs, 
                double gap, bool is_left_gap)
            {
                node_id_ = node_index;
                child_id_ = child_index;
                obs_ = obs; 
                gap_ = gap; 
                is_a_left_gap_ = is_left_gap;
            }

            Child(const Child& a)
            {
                node_id_ = a.node_id_;
                child_id_ = a.child_id_;

                obs_ = a.obs_; 

                gap_ = a.gap_; 
                is_a_left_gap_ = a.is_a_left_gap_;

                child_g_cost_ = a.child_g_cost_;
                child_h_cost_ = a.child_h_cost_;
            }
        };

} 
