#pragma once

#include <robotplanning/roadmap.hpp>

#include <boost/polygon/voronoi.hpp>
#include <set>
#include <functional>

namespace bp = boost::polygon;

class Voronoi : public Roadmap {
public:
    Voronoi(DistanceFn _distance = euclidean_distance);
    
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) override;
    void create(const clipper::PathD& boundaries, const clipper::PathsD& obstacles, 
                const std::vector<clipper::PointD>& key_points) override;

    using VoronoiDiagram = bp::voronoi_diagram<double>;
    
    struct BoostPoint {
        int x, y;
        BoostPoint(int x_, int y_) : x(x_), y(y_) {}
    };
    
    struct BoostSegment {
        BoostPoint p0, p1;
        BoostSegment(int x1, int y1, int x2, int y2) 
            : p0(x1, y1), p1(x2, y2) {}
    };
private:
    
    static constexpr double SCALE_FACTOR = 1.0e6;
    
    BoostPoint to_boost_point(const clipper::PointD& p) const;
    clipper::PointD to_clipper_point(double x, double y) const;

    std::vector<BoostSegment> extract_segments(const clipper::PathsD& obstacles) const;
    
    void extract_voronoi_edges(const VoronoiDiagram& vd, const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

    clipper::PointD get_voronoi_midpoint(const VoronoiDiagram::edge_type& edge) const;
    
    bool is_inside_boundaries(const clipper::PointD& point, const clipper::PathD& boundaries) const;
    
    bool line_intersects_obstacles(const clipper::PointD& p1, const clipper::PointD& p2, const clipper::PathsD& obstacles) const;
    
    Vertex* find_or_create_vertex(const clipper::PointD& point);
    
    void connect_key_points(const std::vector<clipper::PointD>& key_points, const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

    double vertex_merge_tolerance = 0.01;
};

namespace boost { namespace polygon {
    template <>
    struct geometry_concept<Voronoi::BoostPoint> {
        typedef point_concept type;
    };

    template <>
    struct point_traits<Voronoi::BoostPoint> {
        typedef int coordinate_type;

        static inline coordinate_type get(
            const Voronoi::BoostPoint& point, orientation_2d orient) {
            return (orient == HORIZONTAL) ? point.x : point.y;
        }
    };

    template <>
    struct geometry_concept<Voronoi::BoostSegment> {
        typedef segment_concept type;
    };

    template <>
    struct segment_traits<Voronoi::BoostSegment> {
        typedef int coordinate_type;
        typedef Voronoi::BoostPoint point_type;

        static inline point_type get(const Voronoi::BoostSegment& segment, direction_1d dir) {
            return dir.to_int() ? segment.p1 : segment.p0;
        }
    };
}}
