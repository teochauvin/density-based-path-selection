#pragma once 

#include <map>

#include "Definition.h"
#include "Map.h"
#include "Node.h"

namespace raystar {

    class SNPP_Solver {
        public: 

            SNPP_Solver(); 

            /**
             * \brief The core of RayStar algorithm. Find the K shortest Non Holonomic Paths between 
             * a source and destination points in 2D environments. 
             * \param map   The environment (required to compute visibility checks) 
             * \param source, destination 
             * \param K 
             */
            void Compute(Map &map, Vector2 source, Vector2 destination, int K); 

            /**
             * \brief Retreive the path from the final node.  
             * \param last_node The last node of the path. 
             * \param destination   
             */
            std::pair<std::vector<Vector2>, std::vector<int>>  Retrieve(Node* last_node, Vector2 &destination); 

            /**
             * 
             */
            bool isCreatingCycle(Node* node); 

            /** 
             * \brief Returns the paths 
             */
            std::vector<std::vector<Vector2>> getPaths() const; 
            std::vector<std::vector<int>>  getLeftTurns() const; 

            void clear(); 
            
        private: 

            // The k shortest paths 
            std::vector<std::vector<Vector2>> R; 
            std::vector<std::vector<int>> leftTurns; 

            std::map<int, Node*> expandedNodes; 
    };
}