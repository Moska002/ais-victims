#pragma once

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

class Vertex {
public:
    clipper::PointD coord;
    std::vector<Vertex*> edges;

    Vertex(double x, double y);
    Vertex(clipper::PointD coord);

    void add_edge(const Vertex& v);
    bool is_connected_with(const Vertex& q);
};

class PRM {
public:
    using DistanceFn = std::binary_function<Vertex, Vertex, double>;

    std::vector<Vertex> nodes;
    
    PRM(
        int _n, int _k, DistanceFn _distance
    ) : n(_n), k(_k), distance(_distance) {
        //create();
    }
    
private:
    int n, k;
    DistanceFn distance;
    
    void add_node(Vertex v);
    void add_node(clipper::PointD coord);
    
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    Vertex sample_vertex(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);
    std::vector<Vertex*> get_k_nearests(Vertex v, int k, DistanceFn distance);
};