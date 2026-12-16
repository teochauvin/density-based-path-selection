#pragma once 

#include "Definition.h"
#include "Obstacle.h"

#include <iostream> 
#include <unordered_map>


namespace raystar {


    class StatusStructure{

        public: 

            StatusStructure(Vector2 source); 
            ~StatusStructure(); 

            Obstacle* pop(); 

            Obstacle* getMin(); 

            /**
             * \brief Insert a new edge, update the status array, the index map and the 
             * sweepline vector. 
             * \param vertex 
             * \param distance 
             */
            void insert(Obstacle* vertex); 

            void remove(Obstacle* vertex); 

            void setSweepLine(Vector2 v); 

            bool isEmpty() const; 

            void printState() const; 

        private: 

            // swap, get, isInside, sift
            void swap_(size_t i, size_t j); 
            bool lt_(size_t i, size_t j) const; 
            void siftUp_(size_t i); 
            void siftDown_(size_t i); 

            std::vector<Obstacle*> status_; 
            std::unordered_map<Obstacle*, size_t> index_map_; 

            Vector2 source_; 
            Vector2 sweepline_; 


    }; 

}