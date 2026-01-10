#include <ais-victims/voronoi.hpp>
#include <ais-victims/collisions.hpp>

#include <cmath>
#include <limits>
#include <algorithm>

Voronoi::Voronoi(DistanceFn _distance) 
    : Roadmap(_distance) {}

void Voronoi::create(const clipper::PathD& boundaries, 
                            const clipper::PathsD& obstacles) {
    create(boundaries, obstacles, {});
}

void Voronoi::create(const clipper::PathD& boundaries, 
                            const clipper::PathsD& obstacles,
                            const std::vector<clipper::PointD>& key_points) {
    nodes.clear();
    
    // Extract obstacle segments
    auto segments = extract_segments(obstacles);
    
    // Also add boundary segments to create proper Voronoi diagram
    if (!boundaries.empty()) {
        for (size_t i = 0; i < boundaries.size(); ++i) {
            size_t next_i = (i + 1) % boundaries.size();
            auto p1 = to_boost_point(boundaries[i]);
            auto p2 = to_boost_point(boundaries[next_i]);
            segments.emplace_back(p1.x, p1.y, p2.x, p2.y);
        }
    }
    
    if (segments.empty()) {
        // No obstacles or boundaries, just connect key points directly if provided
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
    
    // Build Voronoi diagram
    VoronoiDiagram vd;
    bp::construct_voronoi(segments.begin(), segments.end(), &vd);
    
    // Extract valid Voronoi edges
    extract_voronoi_edges(vd, boundaries, obstacles);
    
    // Connect key points to the graph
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
            
            // Skip degenerate segments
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

        // We will store the sequence of points representing this edge
        std::vector<clipper::PointD> points;
        points.push_back(p0);

        if (edge.is_curved()) {
            // Add the parabolic midpoint to better approximate the curve
            points.push_back(get_voronoi_midpoint(edge));
        }
        
        points.push_back(p1);

        // Process each segment of the (potentially linearized) edge
        for (size_t i = 0; i < points.size() - 1; ++i) {
            const auto& cur_p0 = points[i];
            const auto& cur_p1 = points[i+1];

            // 1. Length Check
            // if (get_distance()(cur_p0, cur_p1) < vertex_merge_tolerance) continue;

            // 2. Boundary Check
            if (!boundaries.empty()) {
                if (!collisions::is_point_inside_polygon(cur_p0, boundaries) ||
                    !collisions::is_point_inside_polygon(cur_p1, boundaries)) continue;
            }

            // 3. Obstacle Containment Check
            if (collisions::is_point_inside_any_polygon(cur_p0, obstacles) ||
                collisions::is_point_inside_any_polygon(cur_p1, obstacles)) continue;

            // 4. Intersection Check
            if (line_intersects_obstacles(cur_p0, cur_p1, obstacles)) continue;

            // 5. Add to Graph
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
    
    // Simple geometric midpoint in scaled space
    double mid_x = (v0->x() + v1->x()) / 2.0;
    double mid_y = (v0->y() + v1->y()) / 2.0;

    // Note: For high precision, one should solve the parabola equation 
    // using edge.cell()->source_index(), but for a roadmap, 
    // the linear midpoint of the vertices is the standard first-order approximation.
    return to_clipper_point(mid_x, mid_y);
}

bool Voronoi::is_inside_boundaries(
    const clipper::PointD& point,
    const clipper::PathD& boundaries
) const {
    if (boundaries.empty()) return true;
    return collisions::is_point_inside_polygon(point, boundaries);
}

bool Voronoi::line_intersects_obstacles(const clipper::PointD& p1,
                                               const clipper::PointD& p2,
                                               const clipper::PathsD& obstacles) const {
    // Simple straight line intersection check
    for (const auto& obstacle : obstacles) {
        if (obstacle.size() < 2) continue;
        
        for (size_t i = 0; i < obstacle.size(); ++i) {
            size_t next_i = (i + 1) % obstacle.size();
            const auto& o1 = obstacle[i];
            const auto& o2 = obstacle[next_i];
            
            // Check line segment intersection using cross products
            auto sign = [](double val) { return (val > 0) - (val < 0); };
            
            double d1 = (o2.x - o1.x) * (p1.y - o1.y) - (o2.y - o1.y) * (p1.x - o1.x);
            double d2 = (o2.x - o1.x) * (p2.y - o1.y) - (o2.y - o1.y) * (p2.x - o1.x);
            double d3 = (p2.x - p1.x) * (o1.y - p1.y) - (p2.y - p1.y) * (o1.x - p1.x);
            double d4 = (p2.x - p1.x) * (o2.y - p1.y) - (p2.y - p1.y) * (o2.x - p1.x);
            
            // Proper intersection if signs are different
            if (sign(d1) != sign(d2) && sign(d3) != sign(d4)) {
                // Allow touching at endpoints (sign could be 0)
                if (d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0) {
                    return true;
                }
            }
        }
    }
    
    return false;
}

Vertex* Voronoi::find_or_create_vertex(const clipper::PointD& point) {
    // Check if vertex already exists nearby
    for (auto& node : nodes) {
        if (get_distance()(node.coord, point) < vertex_merge_tolerance) {
            return &node;
        }
    }
    
    // Create new vertex
    nodes.emplace_back(point);
    return &nodes.back();
}

void Voronoi::connect_key_points(const std::vector<clipper::PointD>& key_points,
                                       const clipper::PathD& boundaries,
                                       const clipper::PathsD& obstacles) {
    for (const auto& kp : key_points) {
        // Find or create vertex for key point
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