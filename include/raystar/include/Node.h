#pragma once 

#include "Definition.h"
#include "Obstacle.h"
#include "Child.h"
#include "Map.h"

#include <set> 

namespace raystar{

    class Node {

        public: 

            Node(); 

            Node(int node_id, int parent_id, Obstacle* obs, Vector2 source, double start_angle, double end_angle,
            double g_cost, double h_cost, bool is_left_gap); 

            ~Node(); 
            
            /**
             * \brief populated the children array of this node. 
             * \param map   Map contains all the methods required to compute visibility cells. 
             * \param destination   The destination point
             */
            bool generateChild(Map &map, Vector2 destination);

            /**
             * \brief Compute the angle of an obstacle vertex from the node's source pov 
             * \param o     The obstacle vertex  
             */
            double computeAngle(Obstacle *o); 

            /**
             * 
             */
            void updateChildrenCosts(Vector2 &destination); 
            

        private: 

            // The node unique id ans its parent id 
            int node_id_; 
            int parent_id_; 

            // The node source point 
            Vector2 source_; 
            Obstacle* obs_; 

            // Orientation 
            bool isLeftTurn; 
            
            // Theta min and theta max 
            double start_angle_; 
            double end_angle_; 

            // Cost to come and cost to go (heuristic) 
            double g_cost_; 
            double h_cost_;  

            // The array of children to populate 
            std::vector<Child*> children_; 
            
            // The previous nodes
            std::vector<Obstacle*> history_; 

            friend class SNPP_Solver; 

    };
    
}