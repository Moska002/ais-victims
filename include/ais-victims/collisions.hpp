#pragma once

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

namespace collisions {

inline bool
is_point_inside_polygon(const clipper::PointD& point, const clipper::PathD& polygon) {
    auto res = clipper::PointInPolygon(point, polygon);
    return res == clipper::PointInPolygonResult::IsInside ||
           res == clipper::PointInPolygonResult::IsOn;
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

    if (borders.empty()) {
        return !is_path_touching(curve, obstacles);
    }

    return true;
}

}