#pragma once

#include <tuple>
#include <deque>

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

clipper::PathD make_segment(const clipper::PointD& a, const clipper::PointD& b);
double euclidean_distance(const clipper::PointD& a, const clipper::PointD& b);

class Vertex {
public:
    clipper::PointD coord;
    std::deque<Vertex*> edges;

    Vertex(double x, double y);
    Vertex(clipper::PointD coord);

    void add_edge(Vertex& v);
    bool is_connected_with(const Vertex& q) const;
    const std::deque<Vertex*>& get_neighbors() const { return edges; }
};

class Roadmap {
public:
    using DistanceFn = std::function<double(const clipper::PointD&, const clipper::PointD&)>;

    std::deque<Vertex> nodes;

    Roadmap(DistanceFn _distance) : distance(_distance) {};
    virtual ~Roadmap() = default;

    virtual void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) = 0;
    virtual void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points) = 0;
    const std::deque<Vertex>& get_nodes() const { return nodes; }
    const DistanceFn& get_distance() const { return distance; }

    Vertex& get_nearests(const Vertex& v);
    std::deque<Vertex*> get_k_nearests(const Vertex& v, int k);
    
    std::tuple<clipper::PathD, double>
    dijkstra(const clipper::PointD& start, const clipper::PointD& goal) const;
private:
    DistanceFn distance;
};