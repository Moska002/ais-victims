#pragma once

#include <tuple>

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
    bool is_connected_with(const Vertex& q) const;
    const std::vector<Vertex*>& get_neighbors() const { return edges; }
};

class PRM {
public:
    using DistanceFn = std::function<double(const clipper::PointD&, const clipper::PointD&)>;

    std::vector<Vertex> nodes;
    
    PRM(
        int _n, int _k, DistanceFn _distance
    ) : n(_n), k(_k), distance(_distance) { }

    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points);
    const std::vector<Vertex>& get_nodes() const { return nodes; }
    
    std::tuple<clipper::PathD, double>
    dijkstra(const clipper::PointD& start, const clipper::PointD& goal) const;
private:
    int n, k;
    DistanceFn distance;
    
    void add_node(Vertex v);
    void add_node(clipper::PointD coord);
    Vertex sample_vertex(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

    Vertex& get_nearests(const Vertex& v, DistanceFn distance);

    std::vector<Vertex*> get_k_nearests(const Vertex& v, int k, DistanceFn distance);
};