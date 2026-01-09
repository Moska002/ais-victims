#include <ais-victims/voronoi.hpp>
#include <ais-victims/collisions.hpp>

#include <cmath>
#include <limits>
#include <algorithm>

#include <ros/ros.h>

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

bool Voronoi::is_inside_boundaries(const clipper::PointD& point,
                                         const clipper::PathD& boundaries) const {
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

bool Voronoi::is_too_close_to_obstacles(const clipper::PointD& point,
                                               const clipper::PathsD& obstacles,
                                               double min_clearance) const {
    // Check if point is inside any obstacle
    if (collisions::is_point_inside_any_polygon(point, obstacles)) {
        return true;
    }
    
    // Check distance to all obstacle vertices and edges
    for (const auto& obstacle : obstacles) {
        for (size_t i = 0; i < obstacle.size(); ++i) {
            // Check distance to vertex
            if (get_distance()(point, obstacle[i]) < min_clearance) {
                return true;
            }
            
            // Check distance to edge
            size_t next_i = (i + 1) % obstacle.size();
            const auto& p1 = obstacle[i];
            const auto& p2 = obstacle[next_i];
            
            // Calculate distance from point to line segment
            double dx = p2.x - p1.x;
            double dy = p2.y - p1.y;
            double len_sq = dx * dx + dy * dy;
            
            if (len_sq < 1e-10) continue; // Degenerate edge
            
            // Project point onto line segment
            double t = std::max(0.0, std::min(1.0, 
                ((point.x - p1.x) * dx + (point.y - p1.y) * dy) / len_sq));
            
            clipper::PointD closest(p1.x + t * dx, p1.y + t * dy);
            
            if (get_distance()(point, closest) < min_clearance) {
                return true;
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
        // Ensure key point is valid
        if (!boundaries.empty() && !collisions::is_point_inside_polygon(kp, boundaries)) {
            continue; // Skip key points outside boundaries
        }
        
        if (collisions::is_point_inside_any_polygon(kp, obstacles)) {
            continue; // Skip key points inside obstacles
        }
        
        // Find or create vertex for key point
        Vertex* kp_vertex = find_or_create_vertex(kp);
        
        // Find nearest existing vertices to connect to
        std::vector<std::pair<double, Vertex*>> candidates;
        
        for (auto& node : nodes) {
            if (&node == kp_vertex) continue;
            
            double dist = get_distance()(kp, node.coord);
            
            // Check if straight line connection is valid
            if (!line_intersects_obstacles(kp, node.coord, obstacles)) {
                // Verify both endpoints are not inside obstacles
                if (!collisions::is_point_inside_any_polygon(node.coord, obstacles)) {
                    candidates.emplace_back(dist, &node);
                }
            }
        }
        
        // Sort by distance and connect to nearest valid vertices
        std::sort(candidates.begin(), candidates.end());
        
        // Connect to up to 3 nearest vertices for redundancy
        size_t max_connections = std::min(size_t(3), candidates.size());
        for (size_t i = 0; i < max_connections; ++i) {
            Vertex* nearest = candidates[i].second;
            if (!kp_vertex->is_connected_with(*nearest)) {
                kp_vertex->add_edge(*nearest);
            }
        }
    }
}

Vertex* Voronoi::find_nearest_vertex(const clipper::PointD& point) const {
    if (nodes.empty()) return nullptr;
    
    Vertex* nearest = const_cast<Vertex*>(&nodes[0]);
    double min_dist = get_distance()(point, nearest->coord);
    
    for (const auto& node : nodes) {
        double dist = get_distance()(point, node.coord);
        if (dist < min_dist) {
            min_dist = dist;
            nearest = const_cast<Vertex*>(&node);
        }
    }
    
    return nearest;
}