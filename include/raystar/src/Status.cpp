#include "Status.h"
#include "Definition.h"
#include "Obstacle.h"



namespace raystar
{

    // Helpers
    double dist(Vector2 s, Vector2 o, Vector2 p1, Vector2 p2) {
        Vector2 r = o - s;    
        Vector2 e = p2 - p1;    
        Vector2 w = p1 - s;     

        double d = det(r, e);  
        if (std::abs(d) < 1e-10) return 1e18; 

        double t = det(w, e) / d; 
        double dist = t * std::sqrt(r.x()*r.x() + r.y()*r.y());

        double u = det(w, r) / d;
        if (t > 1e-7 && u >= 0.0 && u <= 1.0) {
            return dist;
        }

        return 1e18;
    }
    
    StatusStructure::StatusStructure(Vector2 source) : source_(source) {} 
    StatusStructure::~StatusStructure() {} // clear arrays 

    Obstacle* StatusStructure::pop() {
        Obstacle* minVertex = status_[0]; 
        remove(minVertex); 
        return minVertex; 
    }

    Obstacle* StatusStructure::getMin() {
        return status_[0]; 
    }

    void StatusStructure::setSweepLine(Vector2 v) {
        sweepline_ = v; 
    }

    void StatusStructure::insert(Obstacle* vertex) {
        status_.push_back(vertex); 
        index_map_[vertex] = status_.size()-1; 

        siftUp_(status_.size()-1); 
    }

    void StatusStructure::remove(Obstacle* vertex) {
        if (!vertex) return; 

        auto it = index_map_.find(vertex);
        if (it == index_map_.end()) return;

        size_t index = it->second; 

        // Safety check 
        if (index >= status_.size() || status_[index] != vertex) {
            index_map_.erase(vertex); 
            return;
        }

        size_t last = status_.size()-1; 
        if (index == last){
            index_map_.erase(vertex); 
            status_.pop_back(); 
        }
        else {
            swap_(index, last); 
            index_map_.erase(vertex); 
            status_.pop_back(); 

            if (index < status_.size()) {
                siftUp_(index); 
                siftDown_(index); 
            }
        }
    }

    bool StatusStructure::isEmpty() const {
        return (status_.size() == 0); 
    }

    void StatusStructure::swap_(size_t i, size_t j) {
        if (i < status_.size() && j < status_.size()) {

            // Swap the edges 
            std::swap(status_[i], status_[j]);  

            // Swap the index map 
            if (status_[i]) index_map_[status_[i]] = i; 
            if (status_[j]) index_map_[status_[j]] = j;
        }
    }

    bool StatusStructure::lt_(size_t i, size_t j) const {
        if (i >= status_.size() || j >= status_.size()) return false;

        Obstacle* oi = status_[i]; 
        Obstacle* oj = status_[j]; 

        if (!oi || !oj) return false; 
        if (!oi->next_ || !oj->next_) return false;

        double di = dist(source_, sweepline_, status_[i]->point_, status_[i]->next_->point_); 
        double dj = dist(source_, sweepline_, status_[j]->point_, status_[j]->next_->point_); 

        return di < dj; 
    }

    void StatusStructure::siftDown_(size_t i) {
        size_t leftChild =  2*i + 1; 
        size_t rightChild = 2*i + 2; 
        size_t lowest = i; 

        if (leftChild < status_.size() && lt_(leftChild, lowest)) lowest = leftChild; 
        if (rightChild < status_.size() && lt_(rightChild, lowest)) lowest = rightChild; 

        if (lowest != i) {
            swap_(i, lowest); 
            siftDown_(lowest); 
        }
    }

    void StatusStructure::siftUp_(size_t i) {
        if (i > 0) {
            size_t parent = (size_t)((i - 1) / 2); 

            if (lt_(i, parent)) {
                swap_(i, parent); 
                siftUp_(parent); 
            }
        }
    }

    void StatusStructure::printState() const {
        std::cout << "\nHeap State : "; 
        for (Obstacle* o : status_) {
            std::cout << o->point_ << "-" << o->next_->point_ << " | "; 
        }
        std::cout << "\n";
    }



} // namespace raystar
