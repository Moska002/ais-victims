#include <ais-victims/prm.hpp>

#include <random>
#include <unordered_map>

#include <ais-victims/collisions.hpp>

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

        std::vector<Vertex*> neighbours = get_k_nearests(v, k, Roadmap::get_distance());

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
    
    //Compute buonding box margins
    double min_x = boundaries[0].x, max_x = boundaries[0].x;
    double min_y = boundaries[0].y, max_y = boundaries[0].y;

    for (const auto& p : boundaries) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }
    //Random generation point
    std::random_device rd;
    std::mt19937 gen(rd());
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

Vertex&
PRM::get_nearests(const Vertex& v, DistanceFn distance) {
    return *( get_k_nearests(v, 1, distance)[0] );
}

//Find k nearest vertices to v
std::vector<Vertex*>
PRM::get_k_nearests(const Vertex& v, int k, DistanceFn distance) {
    // Distance list to store pairs of (distance, vertex pointer)
    std::vector<std::pair<double, Vertex*>> dist_list;

    // Iterate through all nodes and calculate distance to v
    for (Vertex& other : nodes) {
        if (other.coord.x == v.coord.x && other.coord.y == v.coord.y) continue;
        double d = distance(v.coord, other.coord);
        dist_list.emplace_back(d, &other);
    }
    // Sort the list by distance (increseasing order)
    std::sort(dist_list.begin(), dist_list.end(),
              [](auto& a, auto& b){ return a.first < b.first; });
    // Take the first k elements
    std::vector<Vertex*> res;
    for (int i = 0; i < std::min(k, (int)dist_list.size()); i++) {
        res.push_back(dist_list[i].second);
    }

    return res;
}