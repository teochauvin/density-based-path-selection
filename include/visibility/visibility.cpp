// chatgpt generated example 

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>
#include <CGAL/Segment_2.h>
#include <CGAL/intersections.h>

#include <cmath>
#include <variant>
#include <optional>
#include <vector>
#include <iostream>


namespace py = pybind11;

using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point = Kernel::Point_2;
using Segment = Kernel::Segment_2;
using Polygon = CGAL::Polygon_2<Kernel>;




struct VisibilityGraph {
    std::vector<Point> vertices;
    std::vector<std::vector<double>> adjacency;
};


// Compute Euclidean distance
double distance(const Point &a, const Point &b) {
    return std::sqrt(CGAL::squared_distance(a, b));
}

// Helper: compute normalized vector from A to B
Kernel::Vector_2 normalized_vector(const Point& A, const Point& B) {
    Kernel::Vector_2 v = B - A;
    double len = std::sqrt(v.squared_length());
    return v / len;
}

// Offset convex polygon along bisectors
Polygon offset_convex_polygon(const Polygon& poly, double offset) {
    Polygon result;

    size_t n = poly.size();
    for (size_t i = 0; i < n; ++i) {
        const Point& prev = poly[(i + n - 1) % n];
        const Point& curr = poly[i];
        const Point& next = poly[(i + 1) % n];

        // Edge vectors
        Kernel::Vector_2 v1 = ::normalized_vector(curr, prev); // pointing towards prev
        Kernel::Vector_2 v2 = ::normalized_vector(curr, next); // pointing towards next

        // Compute bisector
        Kernel::Vector_2 bisector = v1 + v2;
        double len = std::sqrt(bisector.squared_length());
        if (len < 1e-12) {
            // Degenerate corner (180°)
            bisector = Kernel::Vector_2(-v1.y(), v1.x()); // perpendicular to v1
            len = std::sqrt(bisector.squared_length());
        }
        bisector = bisector / len;

        // Compute corner angle
        double cos_theta = CGAL::to_double((v1 * v2) / std::sqrt(v1.squared_length() * v2.squared_length()));
        double theta = std::acos(std::clamp(cos_theta, -1.0, 1.0));

        // Offset along bisector
        double d_bisector = offset / std::sin(theta / 2.0);

        // New vertex
        Point new_pt = curr + bisector * d_bisector;
        result.push_back(new_pt);
    }

    return result;
}

// namespace local to solve collision problems with other CGAL methods 
namespace local{
    bool is_segment_free_space(const Point &a,
                                const Point &b,
                                const std::vector<Polygon> &obstacles)
                                
    {
        Segment seg(a, b);
        // 1. Check for edge intersections
        for (const auto &poly : obstacles) {
            for (auto it = poly.edges_begin(); it != poly.edges_end(); ++it) {
                if (a == it->source() || a == it->target() || b == it->source() || b == it->target())
                    continue;

                if (CGAL::do_intersect(seg, *it)) {
                    auto result = CGAL::intersection(seg, *it);
                    if (result) { // check optional
                        if (const Point* pt = std::get_if<Point>(&*result)) {
                            // allow if pt is one of the endpoints
                            if (*pt == seg.source() || *pt == seg.target() ||
                                *pt == it->source() || *pt == it->target())
                                continue; // endpoint touching is ok
                        }
                        return false; // other intersections (segment intersection or unexpected)
                    }
                }
            }
        }

        // 2. Check that segment is not going through interior
        //    We sample a few points along the segment (midpoint + quarters)
        const int samples = 3;
        for (int i = 1; i <= samples; ++i) {
            double t = double(i) / (samples + 1);

            // lambda function to compute mid point between points A and B 
            auto safe_mid = [&](const Point &A, const Point &B, double t) {
                double x = CGAL::to_double(A.x()) + t * (CGAL::to_double(B.x()) - CGAL::to_double(A.x()));
                double y = CGAL::to_double(A.y()) + t * (CGAL::to_double(B.y()) - CGAL::to_double(A.y()));
                if (!std::isfinite(x) || !std::isfinite(y)) {
                    std::cerr << "Invalid midpoint: NaN or inf\n";
                    return Point(0,0); // or return false directly
                }
                return Point(x, y);
            };
            Point mid = safe_mid(a, b, t);

            for (const auto &poly : obstacles) {
                auto side = poly.bounded_side(mid);
                if (side == CGAL::ON_BOUNDED_SIDE) {
                    // A sampled point is inside an obstacle → segment invalid
                    return false;
                }
            }
        }
        return true;
    }
}


bool segment_intersects(const Point &a, const Point &b,
                        const Point &c, const Point &d)
{
    Segment s1(a, b);
    Segment s2(c, d);
    return CGAL::do_intersect(s1, s2);
}

std::vector<std::vector<std::pair<double, double>>> inflate_geometry(
    const std::vector<std::vector<std::pair<double, double>>> &obstacles,
    double offset
){
    std::vector<std::vector<std::pair<double, double>>> offseted_polygons; // inflated polygons

    for (const auto &poly_coords : obstacles) {
        
        // Build polygon 
        Polygon P;
        for (const auto &p : poly_coords) {
            P.push_back(Point(p.first, p.second));
        }

        // Offset polygon 
        Polygon P_offset = offset_convex_polygon(P, -offset); 

        // Extract coordinates for this polygon
        std::vector<std::pair<double, double>> points;
        points.reserve(P_offset.size());
        for (auto &pt : P_offset) {
            points.emplace_back(CGAL::to_double(pt.x()), CGAL::to_double(pt.y()));
        }

        offseted_polygons.push_back(std::move(points)); 
    }

    return offseted_polygons; 
}


// Build visibility graph from polygonal obstacles
VisibilityGraph build_visibility_graph(
    const std::vector<std::vector<std::pair<double,double>>> &obstacles,
    double offset
) {
    std::vector<Polygon> polygons; // inflated polygons
    std::vector<Polygon> offseted_polygons; // inflated offseted polygons
    std::vector<Point> points;

    for (const auto &poly_coords : obstacles) {
        Polygon P;
        for (const auto &p : poly_coords) {
            P.push_back(Point(p.first, p.second));
        }
        Polygon P_offset = offset_convex_polygon(P, -offset); 
        polygons.push_back(P); 
        offseted_polygons.push_back(P_offset); 
        for (auto &pt : P_offset) {
            points.push_back(pt);
        }
    }


    // Build adjacency matrix
    size_t n = points.size();
    std::vector<std::vector<double>> adj(n, std::vector<double>(n, std::numeric_limits<double>::infinity()));

    for (size_t i = 0; i < n; ++i) {
        adj[i][i] = 0.0;
        for (size_t j = i + 1; j < n; ++j) {
            if (local::is_segment_free_space(points[i], points[j], polygons)) {
                double d = std::sqrt(CGAL::squared_distance(points[i], points[j]));
                adj[i][j] = d;
                adj[j][i] = d;
            }
        }
    }

    return {points, adj};
}



// Dijkstra shortest path
std::vector<Point> shortest_path(VisibilityGraph &vg,
                                 const std::pair<double,double> &S,
                                 const std::pair<double,double> &G,
                                 const std::vector<std::vector<std::pair<double,double>>> &obstacles_input) {

    // Deepcopy 
    VisibilityGraph local_vg = vg; 
    
    // Start and Goal points 
    Point pS(S.first,S.second);
    Point pG(G.first,G.second);

    // Temporary polygons only inside function
    std::vector<Polygon> polygons;
    for (auto &poly_pts : obstacles_input) {
        Polygon P;
        for (auto &p : poly_pts) P.push_back(Point(p.first,p.second));
        polygons.push_back(P);
    }

    // Add S and G to vertices
    local_vg.vertices.push_back(pS);
    local_vg.vertices.push_back(pG);
    size_t n = local_vg.vertices.size();

    // Resize adjacency matrix
    local_vg.adjacency.resize(n);
    for (size_t i = 0; i < n; ++i)
        local_vg.adjacency[i].resize(n, std::numeric_limits<double>::infinity());

    size_t idx_S = n-2;
    size_t idx_G = n-1;

    // Connect new vertices to existing vertices
    for (size_t i = 0; i < n-2; ++i) {
        if (local::is_segment_free_space(pS, local_vg.vertices[i], polygons)) {
            double d = std::sqrt(CGAL::squared_distance(pS, local_vg.vertices[i]));
            local_vg.adjacency[idx_S][i] = d;
            local_vg.adjacency[i][idx_S] = d;
        }
        if (local::is_segment_free_space(pG, local_vg.vertices[i], polygons)) {
            double d = std::sqrt(CGAL::squared_distance(pG, local_vg.vertices[i]));
            local_vg.adjacency[idx_G][i] = d;
            local_vg.adjacency[i][idx_G] = d;
        }
    }
    // Direct connection between S and G
    if (local::is_segment_free_space(pS, pG, polygons)) {
        double d = std::sqrt(CGAL::squared_distance(pS, pG));
        local_vg.adjacency[idx_S][idx_G] = d;
        local_vg.adjacency[idx_G][idx_S] = d;
    }

    // Distance to self is zero
    local_vg.adjacency[idx_S][idx_S] = 0.0;
    local_vg.adjacency[idx_G][idx_G] = 0.0;

     // 7. Dijkstra
    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<int> prev(n, -1);
    std::vector<bool> visited(n, false);

    dist[idx_S] = 0.0;

    for (size_t i = 0; i < n; ++i) {
        double min_d = std::numeric_limits<double>::infinity();
        int u = -1;

        for (size_t j = 0; j < n; ++j)
            if (!visited[j] && dist[j] < min_d) { min_d = dist[j]; u = j; }

        if (u == -1) break;
        visited[u] = true;

        for (size_t v = 0; v < n; ++v) {

            if (local_vg.adjacency[u][v] < std::numeric_limits<double>::infinity()) {
                double alt = dist[u] + local_vg.adjacency[u][v];
                if (alt < dist[v]) {
                    dist[v] = alt;
                    prev[v] = u;
                }
            }
        }
    }

    // 8. Reconstruct path
    std::vector<Point> path;
    for (int u = idx_G; u != -1; u = prev[u]) path.push_back(local_vg.vertices[u]);
    reverse(path.begin(), path.end());

    return path;
}


// Visibility test
bool is_visible(const std::pair<double,double> &a, const std::pair<double,double> &b,
                const std::vector<std::vector<std::pair<double,double>>> &obstacles) {
    Segment seg(Point(a.first, a.second), Point(b.first, b.second));
    for (const auto &poly : obstacles) {
        Polygon polygon;
        for (auto &p : poly) polygon.push_back(Point(p.first, p.second));
        for (size_t i = 0; i < polygon.size(); ++i) {
            Segment edge(polygon[i], polygon[(i + 1) % polygon.size()]);
            if (CGAL::do_intersect(seg, edge)) return false;
        }
    }
    return true;
}




PYBIND11_MODULE(visibility, m) {
    py::class_<VisibilityGraph>(m, "VisibilityGraph")
        .def_readonly("vertices", &VisibilityGraph::vertices)
        .def_readonly("adjacency", &VisibilityGraph::adjacency);

    py::class_<Point>(m, "Point")
        .def_property_readonly("x", [](const Point &p) { return p.x(); })
        .def_property_readonly("y", [](const Point &p) { return p.y(); });

    m.def("build_visibility_graph", &build_visibility_graph, "Build visibility graph");
    m.def("shortest_path", &shortest_path, "Compute shortest path");
    m.def("is_visible", &is_visible, "Check visibility");
    m.def("inflate_geometry", &inflate_geometry, "Inflate a set of convex polygons by an offset");
}
