#pragma once

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

namespace collisions {

inline bool
is_point_inside_polygon(const clipper::PointD& point, const clipper::PathD polygon) {
    return clipper::PointInPolygon(point, polygon) == clipper::PointInPolygonResult::IsInside;
}

inline bool
is_point_inside_any_polygon(const clipper::PointD& point, const clipper::PathsD polygons) {
    bool inside = false;
    
    size_t i = 0;
    while (i < polygons.size() && !inside) {
        inside = is_point_inside_polygon(point, polygons[i]);
        ++i;
    }
    
    return inside;
}

inline bool
is_path_touching(const clipper::PathD& curve, const clipper::PathsD& polygons) {
    clipper::ClipperD helper;

    helper.AddOpenSubject({curve});
    helper.AddClip(polygons);

    clipper::PathsD solution, open_solution;
    helper.Execute(
        clipper::ClipType::Intersection, clipper::FillRule::NonZero,
        solution, open_solution
    );

    return !open_solution.empty();
}


}