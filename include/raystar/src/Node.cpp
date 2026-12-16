#include "Node.h" 
#include "Map.h"

#include <iostream> 

namespace raystar { 

    // Find which Obstacles* are gaps 
    double cross_product(const Vector2& a, const Vector2& b, const Vector2& c) {
        return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
        }

    Node::Node() {}

    Node::~Node() {
    for (Child* c : children_) {
        delete c; // Supprime les objets Child créés dans generateChild
    }
    children_.clear();
}

    Node::Node(int node_id, int parent_id, Obstacle* obs, Vector2 source, double start_angle, double end_angle,
        double g_cost, double h_cost, bool is_left_gap) {
            node_id_ = node_id; 
            parent_id_ = parent_id; 
            source_ = source; 
            start_angle_ = start_angle; 
            end_angle_ = end_angle; 
            g_cost_ = g_cost; 
            h_cost_ = h_cost; 
            obs_ = obs; 
            isLeftTurn = !is_left_gap; 

            //path.emplace_back(node_id); 
        }

    double Node::computeAngle(Obstacle *o) {
        Vector2 d = o->point_ - source_;
        double a = std::atan2(d.y(), d.x());
        if (a < 0) a += 2 * M_PI;
        return a;
    }

    void Node::updateChildrenCosts(Vector2 &destination) {

        for (size_t i = 0; i < children_.size(); i++){
            double w = abs(children_[i]->obs_->point_ - source_); 
            double h = abs(children_[i]->obs_->point_ - destination); 

            children_[i]->child_g_cost_ = g_cost_ + w; 
            children_[i]->child_h_cost_ = h; 
        }
    }

    
    bool Node::generateChild(Map &map, Vector2 destination) {
        std::vector<Vector2> queryPoints{destination}; 
        
        auto out = map.getVisiblePoints(source_, 0.0, 2.0 * M_PI, queryPoints); 
        
        std::vector<Obstacle*> candidates = out.first; 
        std::vector<size_t> visiblePoints = out.second; 

        // std::cout <<"VISIBLE: ";
        // for (size_t i = 0; i < candidates.size(); i++) {
        //     std::cout << candidates[i]->point_ << " " ;
        // }
        // std::cout << " | VISIBLE QUERY POINTS " ;
        // for (size_t i = 0; i < visiblePoints.size(); i++) {
        //     std::cout << visiblePoints[i] << " " ;
        // }
        // std::cout << "\n" ;

        auto is_in_cone = [&](double ang) {
            if (start_angle_ <= end_angle_) {
                return (ang >= start_angle_ && ang <= end_angle_);
            } else {
                // Cas du passage par l'angle 0/2PI
                return (ang >= start_angle_ || ang <= end_angle_);
            }
        };

        std::vector<std::pair<Obstacle*, bool>> gaps; 

        for (auto* o : candidates) {
            if (o->point_ == source_) continue;

            double ang = computeAngle(o);

            // Filtre de visibilité angulaire du SNPP
            if (!is_in_cone(ang)) continue; 

            // Ton test de produit vectoriel pour les Gaps (Correct)
            Vector2 p_prev = o->prev_->point_;
            Vector2 p_next = o->next_->point_;
            Vector2 p_curr = o->point_;

            double cp_prev = cross_product(source_, p_curr, p_prev);
            double cp_next = cross_product(source_, p_curr, p_next);

            if (cp_prev >= 0 && cp_next >= 0) {
                gaps.push_back({o, true}); // Left gap
            } 
            else if (cp_prev <= 0 && cp_next <= 0) {
                gaps.push_back({o, false}); // Right gap
            }
            // else {std::cout << "OTHER ANGLE CASE [ERROR]" << std::endl;}
        }

        for(auto& gap : gaps){
            Child* c = new Child({node_id_, (int)children_.size(), gap.first, computeAngle(gap.first), gap.second});
            children_.push_back(c);
        }

        if (visiblePoints.size() > 0) {
            double ang_dest = std::atan2(destination.y() - source_.y(), destination.x() - source_.x());
            if (ang_dest < 0) ang_dest += 2 * M_PI;
            // std::cout << "destination is at angle "<<ang_dest << std::endl;
            return is_in_cone(ang_dest);
        }

        return false;
    }

    }
