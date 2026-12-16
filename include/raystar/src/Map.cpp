#include "Map.h"
#include "Status.h"

#include <algorithm>
#include <vector>
#include <cmath>
#include <set>

namespace raystar {

void Map::build_environment(const std::vector<std::vector<Vector2>>& obstacles) {

    // Clear
    for (auto node : all_nodes_) delete node;
    all_nodes_.clear();
    point_to_obs_.clear();

    size_t obs_id = 0;
    for (const auto& poly : obstacles) {

        // Not a closed non empty polygon 
        if (poly.size() < 3) continue; 

        std::vector<Obstacle*> poly_nodes;

        // Create vertices 
        for (const auto& v : poly) {
            Obstacle* curr = new Obstacle();
            curr->point_ = v;
            curr->obstacle_id_ = obs_id;
            all_nodes_.push_back(curr);
            poly_nodes.push_back(curr);
            
            // Keep track of the association coordinates -> vertices 
            point_to_obs_[{(double)v.x(), (double)v.y()}] = curr;
        }

        // Link each vertex with its neighbors (prev and next)
        size_t n = poly_nodes.size();
        for (size_t i = 0; i < n; ++i) {
            poly_nodes[i]->next_ = poly_nodes[(i + 1) % n];
            poly_nodes[i]->prev_ = poly_nodes[(i + n - 1) % n];
        }

        obs_id++;
    }
}

Map::Map(std::vector<std::vector<Vector2>> obstacles) {
    build_environment(obstacles);
}

Map::~Map() {
    for (auto node : all_nodes_) delete node;
}


/* Events populate the status structure in the rotationnal sweepline algorithm. 
An event is either an obstacle vertex or a query point. */
struct Event {
    double angle;
    double dist;
    Obstacle* obs;
    Vector2* queryPtr;
    int query_idx;

    Event(double a, double d, Obstacle* o) : angle(a), dist(d), obs(o), queryPtr(nullptr), query_idx(-1) {}
    Event(double a, double d, Vector2* q, int idx) : angle(a), dist(d), obs(nullptr), queryPtr(q), query_idx(idx) {}

    bool operator<(const Event& other) const {
        if (std::abs(angle - other.angle) > 1e-9) return angle < other.angle;
        return dist < other.dist; 
    }
};

/* Helpers */

/* Cast angles in 0 2PI */
inline double norm_angle(double a) {
    double res = std::fmod(a, 2.0 * M_PI);
    if (res < 0) res += 2.0 * M_PI;
    return res;
}

/* Checks if the angle target is between start and end (CCW order). */
bool is_angle_between(double target, double start, double end) {
    if (start <= end) return (target >= start && target <= end);
    return (target >= start || target <= end);
}

/* Target angle is in the future if it is greater than current angle (from the sweepline scan perspective) */ 
bool is_in_future(double target, double current) {
    double d = target - current;
    while (d <= -M_PI) d += 2.0 * M_PI;
    while (d > M_PI) d -= 2.0 * M_PI;
    return d > 1e-9;
}

/* s: source | o: objective | p1: first edge endpoint | p2: second edge endpoint*/
double get_dist_linear(Vector2 s, Vector2 o, Vector2 p1, Vector2 p2) {
    Vector2 r = o - s;      // Direction du rayon
    Vector2 e = p2 - p1;    // Direction du segment
    Vector2 w = p1 - s;     // Vecteur source -> segment

    double d = det(r, e);   // Dénominateur

    // Si d est proche de 0, rayon et segment sont parallèles
    if (std::abs(d) < 1e-10) return 1e18; 

    // t est le paramètre sur le rayon r
    double t = det(w, e) / d; 

    // Pour obtenir la distance réelle, on multiplie par la norme du vecteur directeur
    // Si (o-s) est déjà unitaire (ex: cos, sin), dist = t.
    // Sinon :
    double dist = t * std::sqrt(r.x()*r.x() + r.y()*r.y());

    // Vérification de validité (t > 0 et l'intersection est sur le segment [0,1])
    double u = det(w, r) / d;
    if (t > 1e-7 && u >= 0.0 && u <= 1.0) {
        return dist;
    }

    return 1e18;
}


std::pair<std::vector<Obstacle*>, std::vector<size_t>> Map::getVisiblePoints_2(
    Vector2 source, double angleMin, double angleMax, std::vector<Vector2> queryPoints) 
{
    // The event structure 
    std::vector<Event> events;
    
    // Check if the source is an obstacle vertex.
    // In the RAYSTAR algorithm, we could only check if we are on the initial step, all further points will be Obstacle* 
    Obstacle* src_node = nullptr;
    auto it_src = point_to_obs_.find({(double)source.x(), (double)source.y()});
    bool source_on_obs = (it_src != point_to_obs_.end());
    double ang_prev = 0, ang_next = 0;

    // If the point is on an obstacle vertex, initialize previous and next angles. 
    if (source_on_obs) {
        src_node = it_src->second;
        ang_prev = norm_angle(std::atan2(src_node->prev_->point_.y() - source.y(), src_node->prev_->point_.x() - source.x()));
        ang_next = norm_angle(std::atan2(src_node->next_->point_.y() - source.y(), src_node->next_->point_.x() - source.x()));
    }

    // Initialize the events (either obstacles or query points)
    for (auto* node : all_nodes_) {
        double dx = node->point_.x() - source.x(), dy = node->point_.y() - source.y();
        double d = std::sqrt(dx*dx + dy*dy);
        if (d < 1e-8) continue; 
        events.emplace_back(norm_angle(std::atan2(dy, dx)), d, node);
    }
    for (size_t i = 0; i < queryPoints.size(); ++i) {
        double dx = queryPoints[i].x() - source.x(), dy = queryPoints[i].y() - source.y();
        events.emplace_back(norm_angle(std::atan2(dy, dx)), std::sqrt(dx*dx + dy*dy), &queryPoints[i], (int)i);
    }

    // Sort in CCW order 
    std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
        if (std::abs(a.angle - b.angle) > 1e-9) return a.angle < b.angle;
        return a.dist < b.dist;
    });

    // No event case (empty environment and no any query) 
    if (events.empty()) return {{}, {}};

    // initialize the status structure 
    // Initialize the first sweepline angle (first event shifted on right)
    StatusStructure active_segments(source);
    Vector2 sweepline = (events[0].obs->point_ + events.back().obs->point_ )/2; 
    for (auto* node : all_nodes_) {
        if (node->point_ == source || node->next_->point_ == source) continue;

        double d; 
        if (events[0].obs) d = get_dist_linear(source, sweepline, node->point_, node->next_->point_); 
        else d = get_dist_linear(source, *events[0].queryPtr, node->point_, node->next_->point_);

        if (d < 1e14) {
            active_segments.insert(node); 
            std::cout << node->point_ << " " << d << std::endl;
        }
    }

    std::vector<Obstacle*> visible_obs;
    std::vector<size_t> visible_queries;

    for (auto& ev : events) {

        active_segments.printState(); 

        // Blind angle. 
        // If the source point is on an obstacle and the current event is not one of its obstacle neighbors (which are always visible). 
        // Exclude points that are on the blind angle, it is to avoid false visibility segment. 
        bool blind_angle = false;
        if (source_on_obs && ev.obs != src_node->prev_ && ev.obs != src_node->next_) {
            if (is_angle_between(ev.angle, ang_next, ang_prev)) blind_angle = true;
        }

        // If it satisfies all angle constraints, then checks for visibility 
        // Compute intersection distance with all active edges, store the min distance. 
        // If the event distance is smaller, the active edges are behind and the event is visible. 
        if (!blind_angle && is_angle_between(ev.angle, angleMin, angleMax)) {

            double d = 1e15; 

            if (!active_segments.isEmpty()){
                
                // Update sweepline 
                active_segments.setSweepLine(ev.obs ? ev.obs->point_ : *ev.queryPtr); 

                Obstacle* minObs = active_segments.getMin(); 
                std::cout << "POP: " << minObs->point_ << std::endl;
                if (minObs && minObs->next_){
                    if (ev.obs) d = get_dist_linear(source, ev.obs->point_, minObs->point_, minObs->next_->point_); 
                    else d = get_dist_linear(source, *ev.queryPtr, minObs->point_, minObs->next_->point_);
                }
            }

            if (ev.dist < d + 1e-5) {
                
                if (ev.obs) {
                    visible_obs.push_back(ev.obs);
                    //std::cout << ev.obs->point_ << " " << ev.dist << " " << d << std::endl;
                }
                else visible_queries.push_back((size_t)ev.query_idx);
            }

        }

        // Update status structure. (only for obstacle vertices points)
        // Deactive edges that are on the right of the sweepline (past) 
        // Active edges that are on the left of the sweepline (future)
        // Each event have a next and previous neighbour to consider. 
        if (ev.obs) {
            Obstacle* p = ev.obs;
            
            auto get_a = [&](Obstacle* n) { 
                return norm_angle(std::atan2(n->point_.y() - source.y(), n->point_.x() - source.x())); 
            };

            // Previous neighbor (prev -> current edge)
            if (is_in_future(get_a(p->prev_), ev.angle)) {
                active_segments.insert(p->prev_);
            } else {
                active_segments.remove(p->prev_); 
            }

            // Next neighbor (current -> next edge)
            if (is_in_future(get_a(p->next_), ev.angle)) {
                active_segments.insert(p);
            } else {
                active_segments.remove(p); 
            }
        }

    }

    return {visible_obs, visible_queries};
}

std::pair<std::vector<Obstacle*>, std::vector<size_t>> Map::getVisiblePoints(
    Vector2 source, double angleMin, double angleMax, std::vector<Vector2> queryPoints) 
{
    // The event structure 
    std::vector<Event> events;
    
    // Check if the source is an obstacle vertex.
    // In the RAYSTAR algorithm, we could only check if we are on the initial step, all further points will be Obstacle* 
    Obstacle* src_node = nullptr;
    auto it_src = point_to_obs_.find({(double)source.x(), (double)source.y()});
    bool source_on_obs = (it_src != point_to_obs_.end());
    double ang_prev = 0, ang_next = 0;

    // If the point is on an obstacle vertex, initialize previous and next angles. 
    if (source_on_obs) {
        src_node = it_src->second;
        ang_prev = norm_angle(std::atan2(src_node->prev_->point_.y() - source.y(), src_node->prev_->point_.x() - source.x()));
        ang_next = norm_angle(std::atan2(src_node->next_->point_.y() - source.y(), src_node->next_->point_.x() - source.x()));
    }

    // Initialize the events (either obstacles or query points)
    for (auto* node : all_nodes_) {
        double dx = node->point_.x() - source.x(), dy = node->point_.y() - source.y();
        double d = std::sqrt(dx*dx + dy*dy);
        if (d < 1e-8) continue; 
        events.emplace_back(norm_angle(std::atan2(dy, dx)), d, node);
    }
    for (size_t i = 0; i < queryPoints.size(); ++i) {
        double dx = queryPoints[i].x() - source.x(), dy = queryPoints[i].y() - source.y();
        events.emplace_back(norm_angle(std::atan2(dy, dx)), std::sqrt(dx*dx + dy*dy), &queryPoints[i], (int)i);
    }

    // Sort in CCW order 
    std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
        if (std::abs(a.angle - b.angle) > 1e-9) return a.angle < b.angle;
        return a.dist < b.dist;
    });

    // No event case (empty environment and no any query) 
    if (events.empty()) return {{}, {}};

    // Initialize the status structure (crossed edges)
    // Initialize the first sweepline angle (first event shifted on right)
    std::vector<Obstacle*> active_segments;

    double start_ang = norm_angle(events[0].angle - 1e-8);
    for (auto* node : all_nodes_) {
        if (node->point_ == source || node->next_->point_ == source) continue;

        double d; 
        if (events[0].obs) d = get_dist_linear(source, events[0].obs->point_, node->point_, node->next_->point_); 
        else d = get_dist_linear(source, *events[0].queryPtr, node->point_, node->next_->point_);

        if (d < 1e14) {
            active_segments.push_back(node);
        }
    }

    std::vector<Obstacle*> visible_obs;
    std::vector<size_t> visible_queries;

    // // Rotation of the sweepline through events (ARRAY VERSION)
    for (auto& ev : events) {

        // Blind angle. 
        // If the source point is on an obstacle and the current event is not one of its obstacle neighbors (which are always visible). 
        // Exclude points that are on the blind angle, it is to avoid false visibility segment. 
        bool blind_angle = false;
        if (source_on_obs && ev.obs != src_node->prev_ && ev.obs != src_node->next_) {
            if (is_angle_between(ev.angle, ang_next, ang_prev)) blind_angle = true;
        }

        // If it satisfies all angle constraints, then checks for visibility 
        // Compute intersection distance with all active edges, store the min distance. 
        // If the event distance is smaller, the active edges are behind and the event is visible. 
        if (!blind_angle && is_angle_between(ev.angle, angleMin, angleMax)) {
            
            double min_d = 1e15;  
            for (auto* s : active_segments) {

                // double d = get_dist_at_angle(source, ev.angle, s->point_, s->next_->point_);
                
                double d; 
                if (ev.obs) d = get_dist_linear(source, ev.obs->point_, s->point_, s->next_->point_); 
                else d = get_dist_linear(source, *ev.queryPtr, s->point_, s->next_->point_);

                if (d < min_d) min_d = d;
            }

            if (ev.dist < min_d + 1e-5) {
                if (ev.obs) visible_obs.push_back(ev.obs);
                else visible_queries.push_back((size_t)ev.query_idx);
            }

        }

        // Update status structure. (only for obstacle vertices points)
        // Deactive edges that are on the right of the sweepline (past) 
        // Active edges that are on the left of the sweepline (future)
        // Each event have a next and previous neighbour to consider. 
        if (ev.obs) {
            Obstacle* p = ev.obs;
            
            auto get_a = [&](Obstacle* n) { 
                return norm_angle(std::atan2(n->point_.y() - source.y(), n->point_.x() - source.x())); 
            };

            // Previous neighbor (prev -> current edge)
            if (is_in_future(get_a(p->prev_), ev.angle)) {
                active_segments.push_back(p->prev_);
            } else {
                auto it = std::find(active_segments.begin(), active_segments.end(), p->prev_);
                if (it != active_segments.end()) active_segments.erase(it);
            }

            // Next neighbor (current -> next edge)
            if (is_in_future(get_a(p->next_), ev.angle)) {
                active_segments.push_back(p);
            } else {
                auto it = std::find(active_segments.begin(), active_segments.end(), p);
                if (it != active_segments.end()) active_segments.erase(it);
            }
        }
    }

    return {visible_obs, visible_queries};
}

}