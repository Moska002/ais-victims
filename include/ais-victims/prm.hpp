#pragma once

#include <ais-victims/roadmap.hpp>

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

clipper::PathD make_segment(const clipper::PointD& a, const clipper::PointD& b);
double euclidean_distance(const clipper::PointD& a, const clipper::PointD& b);

class Vertex {
public:
    clipper::PointD coord;
    std::vector<Vertex*> edges;

    Vertex(double x, double y);
    Vertex(clipper::PointD coord);

    void add_edge(Vertex& v);
    bool is_connected_with(const Vertex& q) {
        // Iterate through all edges (pointers) to see if any point to q
        for (const auto* neighbor_ptr : edges) {
            // Compare the memory addresses of the neighbor and q
            if (neighbor_ptr == &q) {
                return true;
            }
        }
        return false;
    }   
    const std::vector<Vertex*>& get_neighbors() const { return edges; }
};

class PRM {
public:
    //using DistanceFn = std::binary_function<Vertex, Vertex, double>;
    using DistanceFn = std::function<double(const clipper::PointD&, const clipper::PointD&)>;
    std::vector<Vertex> nodes;
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points);
    PathWithCost dijkstra(const clipper::PointD& start, const clipper::PointD& goal);

    PRM(
        int _n, int _k, DistanceFn _distance
    ) : n(_n), k(_k), distance(_distance) {
        //create();
        //void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    }
    const std::vector<Vertex>& get_nodes() const { return nodes; }
private:
    int n, k;
    DistanceFn distance;
    
    void add_node(Vertex v);
    void add_node(clipper::PointD coord);
    //void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    Vertex sample_vertex(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    std::vector<Vertex*> get_k_nearests(Vertex v, int k, DistanceFn distance);
};