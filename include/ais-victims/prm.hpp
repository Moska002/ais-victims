#pragma once

#include <ais-victims/roadmap.hpp>

#include <tuple>
#include <random>

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

clipper::PathD make_segment(const clipper::PointD& a, const clipper::PointD& b);
double euclidean_distance(const clipper::PointD& a, const clipper::PointD& b);

class PRM : public Roadmap {
public:
    using Roadmap::DistanceFn;
    using Roadmap::nodes;
    
    PRM(
        int _n, int _k, DistanceFn _distance
    ) : Roadmap(_distance), n(_n), k(_k), gen(std::random_device{}()) { }

    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) override;
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points) override;
    const std::vector<Vertex>& get_nodes() const { return nodes; }
private:
    int n, k;
    std::mt19937 gen;
    
    void add_node(Vertex v);
    void add_node(clipper::PointD coord);
    Vertex sample_vertex(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

    Vertex& get_nearests(const Vertex& v, DistanceFn distance);

    std::vector<Vertex*> get_k_nearests(const Vertex& v, int k, DistanceFn distance);
};