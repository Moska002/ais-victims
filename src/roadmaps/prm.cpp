#include <robotplanning/prm.hpp>

#include <unordered_map>

#include <robotplanning/collisions.hpp>

void
PRM::create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) {
    create(boundaries, obstacles, {});
}

void 
PRM::create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points) {

    for (int i = 0; i < n; ++i) {
        nodes.push_back(sample_vertex(boundaries, obstacles) );
    }

    for (const auto& p : key_points) {
        nodes.push_back(Vertex{p});
    }

    for (Vertex& v : nodes) {

        std::deque<Vertex*> neighbours = get_k_nearests(v, k);

        for (Vertex* q : neighbours) {

            if (v.is_connected_with(*q))
                continue;

            //Check if segment v->q is collision-free
            clipper::PathD edge = make_segment(v.coord, q->coord);

            if (collisions::is_path_viable(edge, boundaries, obstacles)) {
                v.add_edge(*q);
            }
        }
    }
}

double euclidean_distance(const clipper::PointD& a, const clipper::PointD& b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx*dx + dy*dy);
}

clipper::PathD make_segment(const clipper::PointD& a, const clipper::PointD& b) {
    clipper::PathD p;
    p.push_back(a);
    p.push_back(b);
    return p;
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
    
    //Compute bounding box margins
    double min_x = boundaries[0].x, max_x = boundaries[0].x;
    double min_y = boundaries[0].y, max_y = boundaries[0].y;

    for (const auto& p : boundaries) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }

    //Random generation point
    std::uniform_real_distribution<double> x(min_x, max_x);
    std::uniform_real_distribution<double> y(min_y, max_y);

    clipper::PointD candidate;
    do {
        candidate = clipper::PointD{x(gen), y(gen)};
    } while(
        !collisions::is_point_inside_polygon(candidate, boundaries) ||
        collisions::is_point_inside_any_polygon(candidate, obstacles)
    );

    return Vertex{candidate};
}