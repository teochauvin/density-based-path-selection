#include "Definition.h"
#include "Map.h"
#include "SNPP_Solver.h"

#include <set>
#include <iostream>
#include <algorithm>
#include <chrono>
#include <unordered_map>


namespace raystar {


struct ChildComparator {
    bool operator()(const Child* a, const Child* b) const {
        double f_a = a->child_g_cost_ + a->child_h_cost_;
        double f_b = b->child_g_cost_ + b->child_h_cost_;
        if (std::abs(f_a - f_b) > 1e-9) return f_a < f_b;
        return a->child_id_ < b->child_id_;
    }
};



SNPP_Solver::SNPP_Solver() {
    // On s'assure que les structures sont vides à l'instanciation
    R.clear();
    expandedNodes.clear();
}

std::pair<std::vector<Vector2>, std::vector<int>> SNPP_Solver::Retrieve(Node* last_node, Vector2 &destination) {
    std::vector<Vector2> path;
    std::vector<int> leftTurns; 
    
    path.push_back(destination);
    leftTurns.push_back(1); //placeholder

    Node* current_node = last_node;

    while (current_node != nullptr) {
        path.push_back(current_node->source_);

        if (current_node->isLeftTurn) leftTurns.push_back(-1); 
        else leftTurns.push_back(1); 

        if (current_node->parent_id_ == -1) {
            break; 
        }

        auto it = expandedNodes.find(current_node->parent_id_);
        if (it != expandedNodes.end()) {
            current_node = it->second;
        } else {
            std::cerr << "Erreur de chainage : parent " << current_node->parent_id_ << " introuvable." << std::endl;
            break; 
        }
    }

    std::reverse(path.begin(), path.end()); 
    std::reverse(leftTurns.begin(), leftTurns.end()); 

    return std::make_pair(path, leftTurns); 
}

bool SNPP_Solver::isCreatingCycle(Node* node) {
    Node* curr = expandedNodes[node->parent_id_];
    Obstacle* neighbor_obs = node->obs_; 

    while (curr != nullptr) {
        if (curr->obs_ == neighbor_obs) {
            return true; // Cycle détecté
        }
        
        // On remonte au parent
        if (curr->parent_id_ == -1) break; // Arrivé à la source
        curr = expandedNodes[curr->parent_id_];
    }

    return false;
}

void SNPP_Solver::Compute(Map &map, Vector2 source, Vector2 destination, int K) {

    // auto start = std::chrono::high_resolution_clock::now();

    auto getAngle = [&](Vector2 p) {
        double a = std::atan2(p.y(), p.x());
        if (a < 0) a += 2 * M_PI;
        return a;
    };

    // The Child structure 
    std::set<Child*, ChildComparator> Q;
    int global_unique_id = 0;

    // The closed set 
    std::unordered_map<Obstacle*, int> extraction_count;

    // Clear node and paths structures 
    R.clear();
    leftTurns.clear(); 
    expandedNodes.clear();

        // std::cout << "\n--- START COMPUTE ---" << std::endl;
        // std::cout << "Source: " << source << " | Dest: " << destination << " | K: " << K << std::endl;

    // Initialize the first node 
    Node* initial_node = new Node(0, -1, nullptr, source, 0.0, 2 * M_PI, 0.0, abs(destination - source), false);
    expandedNodes[0] = initial_node; 

    // Generate the first node child 
    if (initial_node->generateChild(map, destination)) {
            // std::cout << "[! SUCCESS] Destination visible depuis la source !" << std::endl;
        R.push_back({source, destination});
        leftTurns.push_back({false, false}); 
    }

    // Update children costs 
    initial_node->updateChildrenCosts(destination);
    for (Child* c : initial_node->children_) {
        c->child_id_ = global_unique_id++;
        Q.insert(c);
    }

    int next_node_id = 1;
    int iteration = 0;

    // Main loop 
    while (!Q.empty() && R.size() < K) {
        iteration++;

        // Pop best child 
        Child* best_child = *Q.begin();
        Q.erase(Q.begin());

            // for (Child* c: Q) {
            //     std::cout << c->obs_->point_ << " "; 
            // }
            // std::cout << "\n\n"; 

        // K closed set 
        if (extraction_count[best_child->obs_] >= K) {
            continue;
        } else extraction_count[best_child->obs_]++;


        double f_cost = best_child->child_g_cost_ + best_child->child_h_cost_;

            // std::cout << "\n--- ITERATION " << iteration << " ---" << std::endl;
            // std::cout << "Exploring Child ID: " << best_child->child_id_ 
            //           << " | Coming from: " << expandedNodes[best_child->node_id_]->source_ 
            //           << " | Point: " << best_child->obs_->point_ 
            //           << " | F-Cost: " << f_cost << std::endl;
        
        // Create the new node 
        // It's either a left or a right gap. 
        Node* new_node = nullptr;
        if (best_child->is_a_left_gap_) {
            double limit = getAngle(best_child->obs_->next_->point_ - best_child->obs_->point_);
            new_node = new Node(next_node_id++, best_child->node_id_, best_child->obs_, best_child->obs_->point_, 
                                best_child->gap_, limit, best_child->child_g_cost_, best_child->child_h_cost_, true);
        } else {
            double limit = getAngle(best_child->obs_->prev_->point_ - best_child->obs_->point_);
            new_node = new Node(next_node_id++, best_child->node_id_, best_child->obs_, best_child->obs_->point_, 
                                limit, best_child->gap_, best_child->child_g_cost_, best_child->child_h_cost_, false);
        }
        expandedNodes[new_node->node_id_] = new_node;

        // Already visited child ? 
        if (isCreatingCycle(new_node)) continue; 

        // Find the new node children
        // If the destination is visible, save the path 
        if (new_node->generateChild(map, destination)) {
                // std::cout << "The destination is accessible from the current node. " << std::endl; 
            std::pair<std::vector<Vector2>, std::vector<int>> result = Retrieve(new_node, destination);
            R.push_back(result.first);
            leftTurns.push_back(result.second); 
        } 

        // Update children costs 
        new_node->updateChildrenCosts(destination);

            // std::cout << "Generated " << new_node->children_.size() << " new children: " ;

        // Insert children 
        for (Child* c : new_node->children_) {
                // std::cout << c->obs_->point_ << " ";
            c->node_id_ = new_node->node_id_;
            c->child_id_ = global_unique_id++;
            Q.insert(c);
        }

            // std::cout << "\n";
            // std::cout << "Q size: " << Q.size() << " | Paths found: " << R.size() << "/" << K << std::endl;
            
            // --- STOP CLAVIER ---
            // std::cout << "Appuyez sur Entrée pour continuer..." << std::endl;
            // std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

            // std::cout << iteration << " QUEUE " << Q.size() << " PATHS " << R.size() << std::endl;
    }

    // Final time 
    // auto end = std::chrono::high_resolution_clock::now();
    // std::chrono::duration<double, std::milli> duration = end - start;

    // Specs 
    // std::cout << "Temps d'exécution : " << duration.count() << " ms" << std::endl;
    // std::cout << "Iterations : " << iteration << std::endl;

}

void SNPP_Solver::clear() {
    R.clear(); 

    for (auto const& [id, node] : expandedNodes) {
        if (node != nullptr) {
            delete node;
        }
    }
    expandedNodes.clear(); 
}

std::vector<std::vector<Vector2>> SNPP_Solver::getPaths() const{
    return R;
}

std::vector<std::vector<int>>  SNPP_Solver::getLeftTurns() const{
    return leftTurns; 
}

} // namespace raystar