#include <ais-victims/prm.hpp>

#include <random>

#include <ais-victims/utils.hpp>

void 
PRM::create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) {
    for (int i = 0; i < n; ++i) {
        nodes.push_back( sample_vertex(boundaries, obstacles) );
    }

    for (Vertex& v : nodes) {
        for (Vertex* q : get_k_nearests(v, k, distance) ) {
            if (v.coord != q->coord && !v.is_connected_with(*q) ) {
                clipper::PathD candidate_edge;
                if ( !collisions::is_path_viable(candidate_edge, boundaries, obstacles) ) {
                    v.add_edge(*q);
                }
            }
        }
    }
}

void 
PRM::add_node(Vertex v) {
    nodes.push_back(v);
}

void 
PRM::add_node(clipper::PointD coord) {
    nodes.push_back({coord});
}

Vertex 
PRM::sample_vertex(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) {
    clipper::PointD candidate;

    // TODO, minimum and maximum points of the boundaries
    double left_margin   = 0;
    double right_margin  = 0;
    double top_margin    = 0;
    double bottom_margin = 0;

    std::default_random_engine gen;
    std::uniform_real_distribution<double> x(left_margin, right_margin);
    std::uniform_real_distribution<double> y(top_margin, bottom_margin);
    
    do {
        candidate = clipper::PointD{x(gen), y(gen)};
    } while(
        !collisions::is_point_inside_polygon(candidate, boundaries) ||
        collisions::is_point_inside_any_polygon(candidate, obstacles)
    );

    return Vertex{candidate};
}

std::vector<Vertex*>
PRM::get_k_nearests(Vertex v, int k, DistanceFn distance) {
    return {};
}