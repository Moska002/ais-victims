#include <robotplanning/voronoi.hpp>
#include <robotplanning/collisions.hpp>

#include <cmath>
#include <limits>
#include <algorithm>

Voronoi::Voronoi(DistanceFn _distance) 
    : Roadmap(_distance) {}

void
Voronoi::create(
    const clipper::PathD& boundaries, 
    const clipper::PathsD& obstacles
) {
    create(boundaries, obstacles, {});
}

void
Voronoi::create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, const std::vector<clipper::PointD>& key_points) {
    nodes.clear();
    
    auto segments = extract_segments(obstacles);
    
    if (!boundaries.empty()) {
        for (size_t i = 0; i < boundaries.size(); ++i) {
            size_t next_i = (i + 1) % boundaries.size();
            auto p1 = to_boost_point(boundaries[i]);
            auto p2 = to_boost_point(boundaries[next_i]);
            segments.emplace_back(p1.x, p1.y, p2.x, p2.y);
        }
    }
    
    if (segments.empty()) {
        if (!key_points.empty()) {
            for (const auto& kp : key_points) {
                nodes.emplace_back(kp);
            }
            // Connect all key points to each other
            for (size_t i = 0; i < nodes.size(); ++i) {
                for (size_t j = i + 1; j < nodes.size(); ++j) {
                    nodes[i].add_edge(nodes[j]);
                }
            }
        }
        return;
    }
    
    VoronoiDiagram vd;
    bp::construct_voronoi(segments.begin(), segments.end(), &vd);
    
    extract_voronoi_edges(vd, boundaries, obstacles);
    
    if (!key_points.empty()) {
        connect_key_points(key_points, boundaries, obstacles);
    }
}

Voronoi::BoostPoint 
Voronoi::to_boost_point(const clipper::PointD& p) const {
    return BoostPoint(
        static_cast<int>(std::round(p.x * SCALE_FACTOR)),
        static_cast<int>(std::round(p.y * SCALE_FACTOR))
    );
}

clipper::PointD 
Voronoi::to_clipper_point(double x, double y) const {
    return clipper::PointD(x / SCALE_FACTOR, y / SCALE_FACTOR);
}

std::vector<Voronoi::BoostSegment> 
Voronoi::extract_segments(const clipper::PathsD& obstacles) const {
    std::vector<BoostSegment> segments;
    
    for (const auto& obstacle : obstacles) {
        if (obstacle.size() < 2) continue;
        
        for (size_t i = 0; i < obstacle.size(); ++i) {
            size_t next_i = (i + 1) % obstacle.size();
            auto p1 = to_boost_point(obstacle[i]);
            auto p2 = to_boost_point(obstacle[next_i]);
            
            if (p1.x == p2.x && p1.y == p2.y) continue;
            
            segments.emplace_back(p1.x, p1.y, p2.x, p2.y);
        }
    }
    
    return segments;
}

void Voronoi::extract_voronoi_edges(
    const VoronoiDiagram& vd,
    const clipper::PathD& boundaries,
    const clipper::PathsD& obstacles
) {
    for (const auto& edge : vd.edges()) {
        if (!edge.is_primary() || !edge.is_finite()) continue;

        const auto* v0 = edge.vertex0();
        const auto* v1 = edge.vertex1();

        if (!v0 || !v1) continue;

        clipper::PointD p0 = to_clipper_point(v0->x(), v0->y());
        clipper::PointD p1 = to_clipper_point(v1->x(), v1->y());

        std::vector<clipper::PointD> points;
        points.push_back(p0);

        if (edge.is_curved()) {
            points.push_back(get_voronoi_midpoint(edge));
        }
        
        points.push_back(p1);

        // Process each segment of the edge
        for (size_t i = 0; i < points.size() - 1; ++i) {
            const auto& cur_p0 = points[i];
            const auto& cur_p1 = points[i+1];

            // Boundary Check
            if (!boundaries.empty()) {
                if (!collisions::is_point_inside_polygon(cur_p0, boundaries) ||
                    !collisions::is_point_inside_polygon(cur_p1, boundaries)) continue;
            }

            // Obstacle Check
            if (collisions::is_point_inside_any_polygon(cur_p0, obstacles) ||
                collisions::is_point_inside_any_polygon(cur_p1, obstacles)) continue;

            // Intersection Check
            if (line_intersects_obstacles(cur_p0, cur_p1, obstacles)) continue;

            Vertex* vertexA = find_or_create_vertex(cur_p0);
            Vertex* vertexB = find_or_create_vertex(cur_p1);

            if (vertexA && vertexB && !vertexA->is_connected_with(*vertexB)) {
                vertexA->add_edge(*vertexB);
            }
        }
    }
}

clipper::PointD
Voronoi::get_voronoi_midpoint(const VoronoiDiagram::edge_type& edge) const {
    const auto* v0 = edge.vertex0();
    const auto* v1 = edge.vertex1();
    
    double mid_x = (v0->x() + v1->x()) / 2.0;
    double mid_y = (v0->y() + v1->y()) / 2.0;

    return to_clipper_point(mid_x, mid_y);
}

bool Voronoi::is_inside_boundaries(
    const clipper::PointD& point,
    const clipper::PathD& boundaries
) const {
    if (boundaries.empty()) return true;
    return collisions::is_point_inside_polygon(point, boundaries);
}

bool
Voronoi::line_intersects_obstacles(const clipper::PointD& p1, const clipper::PointD& p2, const clipper::PathsD& obstacles) const {
    for (const auto& obstacle : obstacles) {
        if (obstacle.size() < 2) continue;
        
        for (size_t i = 0; i < obstacle.size(); ++i) {
            size_t next_i = (i + 1) % obstacle.size();
            const auto& o1 = obstacle[i];
            const auto& o2 = obstacle[next_i];
            
            auto sign = [](double val) { return (val > 0) - (val < 0); };
            
            double d1 = (o2.x - o1.x) * (p1.y - o1.y) - (o2.y - o1.y) * (p1.x - o1.x);
            double d2 = (o2.x - o1.x) * (p2.y - o1.y) - (o2.y - o1.y) * (p2.x - o1.x);
            double d3 = (p2.x - p1.x) * (o1.y - p1.y) - (p2.y - p1.y) * (o1.x - p1.x);
            double d4 = (p2.x - p1.x) * (o2.y - p1.y) - (p2.y - p1.y) * (o2.x - p1.x);
            
            if (sign(d1) != sign(d2) && sign(d3) != sign(d4)) {
                if (d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0) {
                    return true;
                }
            }
        }
    }
    
    return false;
}

Vertex*
Voronoi::find_or_create_vertex(const clipper::PointD& point) {
    for (auto& node : nodes) {
        if (get_distance()(node.coord, point) < vertex_merge_tolerance) {
            return &node;
        }
    }
    
    nodes.emplace_back(point);
    return &nodes.back();
}

void
Voronoi::connect_key_points(const std::vector<clipper::PointD>& key_points, const clipper::PathD& boundaries, const clipper::PathsD& obstacles) {
    for (const auto& kp : key_points) {
        Vertex* kp_vertex = find_or_create_vertex(kp);
        
        auto candidates = get_k_nearests(*kp_vertex, 3);

        for (size_t i = 0; i < candidates.size(); ++i) {
            Vertex* nearest = candidates[i];
            if (!kp_vertex->is_connected_with(*nearest)) {
                kp_vertex->add_edge(*nearest);
            }
        }
    }
}