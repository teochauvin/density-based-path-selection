#ifndef RAYSTAR_MAP_H
#define RAYSTAR_MAP_H

#include "Definition.h"
#include "Obstacle.h"
#include <vector>
#include <map>

namespace raystar {


class Map {
public:
    Map(std::vector<std::vector<Vector2>> obstacles);
    ~Map();

    /* The status strucutre is implemented using an array */
    std::pair<std::vector<Obstacle*>, std::vector<size_t>> getVisiblePoints(
        Vector2 source, double angleMin, double angleMax, std::vector<Vector2> queryPoints);

    /* The status structure is implemented using a heap + hashmap */
    std::pair<std::vector<Obstacle*>, std::vector<size_t>> getVisiblePoints_2(
        Vector2 source, double angleMin, double angleMax, std::vector<Vector2> queryPoints);

private:
    void build_environment(const std::vector<std::vector<Vector2>>& obstacles);

    std::vector<Obstacle*> all_nodes_;
    std::map<std::pair<double, double>, Obstacle*> point_to_obs_;
};

}
#endif