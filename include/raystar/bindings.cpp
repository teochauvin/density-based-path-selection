#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "Vector2.h"
#include "Obstacle.h"
#include "Map.h"
#include "SNPP_Solver.h"

namespace py = pybind11;
using namespace raystar;

PYBIND11_MODULE(raystar_py, m) {
    m.doc() = "Raystar Python bindings";

    // 1. Vector2
    py::class_<Vector2>(m, "Vector2")
        .def(py::init<float, float>())
        .def("x", &Vector2::x)
        .def("y", &Vector2::y);

    // 2. Obstacle
    py::class_<Obstacle>(m, "Obstacle")
        .def(py::init<>())
        .def_readwrite("point", &Obstacle::point_);

    // 3. Map
    py::class_<Map>(m, "PyMap")
        .def(py::init([](std::vector<std::vector<std::pair<float, float>>> obstacles) {
            std::vector<std::vector<Vector2>> o_v2;
            for (const auto& obs : obstacles) {
                std::vector<Vector2> tmp;
                for (const auto& p : obs) {
                    tmp.emplace_back(p.first, p.second);
                }
                o_v2.push_back(tmp);
            }
            return new Map(o_v2);
        }))
        .def("getVisiblePoints", [](Map &self, std::pair<float, float> source, double angleMin, double angleMax, std::vector<std::pair<float, float>> queryPoints) {
            
            Vector2 s(source.first, source.second);
            std::vector<Vector2> q;
            for(auto& p : queryPoints) q.emplace_back(p.first, p.second);

            // Appel de la fonction native
            auto result = self.getVisiblePoints(s, angleMin, angleMax, q);

            std::vector<std::pair<float, float>> py_points;
            for (auto* op : result.first) {
                py_points.push_back({op->point_.x(), op->point_.y()});
            }

            return std::make_pair(py_points, result.second); 
        })
        .def("getVisiblePoints_2", [](Map &self, std::pair<float, float> source, double angleMin, double angleMax, std::vector<std::pair<float, float>> queryPoints) {
            
            Vector2 s(source.first, source.second);
            std::vector<Vector2> q;
            for(auto& p : queryPoints) q.emplace_back(p.first, p.second);

            auto result = self.getVisiblePoints_2(s, angleMin, angleMax, q);

            std::vector<std::pair<float, float>> py_points;
            for (auto* op : result.first) {
                py_points.push_back({op->point_.x(), op->point_.y()});
            }

            return std::make_pair(py_points, result.second); 
        });

    // 4. SNPP_Solver
    py::class_<SNPP_Solver>(m, "PySNPP_Solver")
        .def(py::init<>())
        .def("compute", [](SNPP_Solver &self, Map &map, std::pair<float, float> source, std::pair<float, float> destination, int K) {
            Vector2 s(source.first, source.second);
            Vector2 d(destination.first, destination.second);
            self.Compute(map, s, d, K);
        })
        .def("clear", &SNPP_Solver::clear)
        .def("get_paths", [](SNPP_Solver &self) {
            auto paths = self.getPaths();

            std::vector<std::vector<std::pair<float, float>>> py_paths;
            for (const auto& path : paths) {
                std::vector<std::pair<float, float>> py_path;
                for (const auto& v : path) py_path.push_back({v.x(), v.y()});
                py_paths.push_back(py_path);
            }
            return py_paths;
        })
        .def("get_left_turns", [](SNPP_Solver &self) {
            std::vector<std::vector<int>> py_left_turns = self.getLeftTurns(); 
            return py_left_turns; 
        });
}