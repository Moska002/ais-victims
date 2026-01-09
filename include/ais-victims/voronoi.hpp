#pragma once

#include <ais-victims/roadmap.hpp>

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

    // Voronoi diagram type
    using VoronoiDiagram = bp::voronoi_diagram<double>;
    
    // Convert clipper points to boost polygon points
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
    
    // Scaling factor for converting double to int coordinates
    static constexpr double SCALE_FACTOR = 1000.0;
    
    // Convert clipper point to boost point
    BoostPoint to_boost_point(const clipper::PointD& p) const;
    
    // Convert boost point back to clipper point
    clipper::PointD to_clipper_point(double x, double y) const;
    
    // Extract obstacle segments from paths
    std::vector<BoostSegment> extract_segments(const clipper::PathsD& obstacles) const;
    
    // Build the Voronoi diagram
    VoronoiDiagram build_voronoi(const std::vector<BoostSegment>& segments) const;
    
    // Extract valid Voronoi edges and create graph
    void extract_voronoi_edges(const VoronoiDiagram& vd, 
                               const clipper::PathD& boundaries,
                               const clipper::PathsD& obstacles);
    
    // Check if a point is inside the boundaries
    bool is_inside_boundaries(const clipper::PointD& point, 
                             const clipper::PathD& boundaries) const;
    
    // Check if a segment intersects with any obstacle (simple line check)
    bool line_intersects_obstacles(const clipper::PointD& p1, 
                                   const clipper::PointD& p2,
                                   const clipper::PathsD& obstacles) const;
    
    // Check if a point is too close to obstacles
    bool is_too_close_to_obstacles(const clipper::PointD& point,
                                   const clipper::PathsD& obstacles,
                                   double min_clearance) const;
    
    // Find or create a vertex at the given position
    Vertex* find_or_create_vertex(const clipper::PointD& point);
    
    // Connect key points to the nearest graph vertices
    void connect_key_points(const std::vector<clipper::PointD>& key_points,
                           const clipper::PathD& boundaries,
                           const clipper::PathsD& obstacles);
    
    // Find the nearest vertex to a given point
    Vertex* find_nearest_vertex(const clipper::PointD& point) const;
    
    // Minimum clearance from obstacles (adjust as needed)
    double min_clearance = 0.5;
    
    // Maximum edge length to consider (to avoid infinite edges)
    double max_edge_length = 1000.0;
    
    // Tolerance for vertex merging
    double vertex_merge_tolerance = 0.01;
};

// Traits for boost::polygon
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
