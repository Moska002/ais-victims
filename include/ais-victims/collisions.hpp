#pragma once

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

namespace collisions {

inline bool
is_point_inside_polygon(const clipper::PointD& point, const clipper::PathD& polygon) {
    int n = polygon.size();
    if (n < 3) return false;
    
    double px = point.x, py = point.y;
    bool inside = false;
    
    for (int i = 0, j = n - 1; i < n; j = i++) {
        double xi = polygon[i].x, yi = polygon[i].y;
        double xj = polygon[j].x, yj = polygon[j].y;
        
        // Check if point lies on the edge
        double minx = std::min(xi, xj);
        double maxx = std::max(xi, xj);
        double miny = std::min(yi, yj);
        double maxy = std::max(yi, yj);
        
        if (px >= minx && px <= maxx && py >= miny && py <= maxy) {
            // Check collinearity using cross product
            double cross = (xj - xi) * (py - yi) - (yj - yi) * (px - xi);
            if (std::abs(cross) < 1e-10) { // tolerance for floating point
                return true; // Point is on the boundary
            }
        }
        
        // Ray casting algorithm
        bool intersect = ((yi >= py) != (yj >= py)) && 
                        (px <= (xj - xi) * (py - yi) / (yj - yi) + xi);
        if (intersect) inside = !inside;
    }
    
    return inside;
}

inline bool
is_point_inside_any_polygon(const clipper::PointD& point, const clipper::PathsD& polygons) {
    
    for (const auto& polygon : polygons) {
        if (is_point_inside_polygon(point, polygon)) {
            return true;
        }
    }
    return false;
}

inline bool
is_path_touching(const clipper::PathD& curve, const clipper::PathsD& polygons) {
    if (curve.empty() || polygons.empty())
        return false;
    
    clipper::ClipperD helper;

    clipper::ClipperD c;
    c.AddOpenSubject({curve});
    c.AddClip(polygons);

    clipper::PathsD closed, open;
    c.Execute(
        clipper::ClipType::Intersection,
        clipper::FillRule::NonZero,
        closed, open
    );
    
    return !open.empty();
}

inline bool
is_path_completely_inside(const clipper::PathD& curve,
                          const clipper::PathD& polygon)
{
    if (curve.empty() || polygon.empty())
        return false;

    // Subtract the polygon from the curve.
    // If any bits of curve remains, it means that it was not fully contained
    clipper::ClipperD c;
    c.AddOpenSubject({curve});
    c.AddClip({polygon});

    clipper::PathsD closed, open;
    c.Execute(
        clipper::ClipType::Difference,
        clipper::FillRule::NonZero,
        closed, open
    );

    return open.empty();
}

inline bool 
is_path_viable(
    const clipper::PathD& curve, 
    const clipper::PathD& borders, const clipper::PathsD& obstacles
) {
    if (is_path_touching(curve, obstacles)) {
        return false;
    }

    if (!borders.empty()) {
        return is_path_completely_inside(curve, borders);
    }

    return true;
}

}