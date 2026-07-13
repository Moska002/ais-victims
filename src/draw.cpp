#include <robotplanning/draw.hpp>

void
draw::drawVictimsProblem(const VictimsProblem& problem, cv::Mat& img) {
    drawPolylines(problem.obstacles, true, img, cv::Scalar(0, 255, 0));
    drawPolyline(problem.borders, true, img, cv::Scalar(255, 255, 255));

    int v_idx = 1;
    for (const auto& victim : problem.victims) {
        drawCircle(
            victim.position, 0.25,
            img, cv::Scalar(0, 0, 255)
        );

        int cx = img.cols / 2;
        int cy = img.rows / 2;
        int x = int(cx + victim.position.x * draw::SCALE);
        int y = int(cy - victim.position.y * draw::SCALE);
        
        cv::putText(
            img, std::to_string(v_idx) + " (" + std::to_string(victim.value) + ")", 
            cv::Point(x, y), 
            cv::FONT_HERSHEY_SIMPLEX, 0.5, 
            cv::Scalar(255, 255, 255), 1
        );
        v_idx++;
    }
    
    drawArrow(
        problem.exit_gate.position,
        problem.exit_gate.angle, 
        2, img, cv::Scalar(0, 255, 255)
    );
}

void 
draw::drawRoadmap(const Roadmap& roadmap, cv::Mat& img,
    const cv::Scalar& point_color, const cv::Scalar& edge_color
) {
    using CanonicalEdge = std::tuple<double, double, double, double>;
    std::set<CanonicalEdge> drawn_edges;
    
    for (const auto& v : roadmap.get_nodes()) {
        // draw::drawPoint(v.coord, img, point_color); 

        for (const auto& neighbor_ptr : v.get_neighbors()) { 
            clipper::PointD q_coord = neighbor_ptr->coord;
            
            clipper::PointD p1, p2;
            if (v.coord.x < q_coord.x || (v.coord.x == q_coord.x && v.coord.y < q_coord.y)) {
                p1 = v.coord;
                p2 = q_coord;
            } else {
                p1 = q_coord;
                p2 = v.coord;
            }

            CanonicalEdge current_edge = {p1.x, p1.y, p2.x, p2.y};

            if (drawn_edges.find(current_edge) == drawn_edges.end()) {
                clipper::PathD edge_path = make_segment(v.coord, q_coord);
                draw::drawPolyline(edge_path, false, img, edge_color); 
                drawn_edges.insert(current_edge);
            }
        }
    }

    for (const auto& v : roadmap.get_nodes()) {
        draw::drawPoint(v.coord, img, point_color); 
    }
}

void
draw::drawArrow(const clipper::PointD& origin, double rotation, double lenght, 
    cv::Mat& img, const cv::Scalar& color
) {
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;  

    int x = int(cx + origin.x * SCALE);
    int y = int(cy - origin.y * SCALE); 
    cv::Point start{x, y};
    cv::Point end{int(x + cos(rotation) * lenght * SCALE), int(y - sin(rotation) * lenght * SCALE)};

    cv::arrowedLine(img, start, end, color, 2);
}

void
draw::drawCircle(const clipper::PointD& point, double radius, cv::Mat& img, const cv::Scalar& color){
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;  

    int x = int(cx + point.x * SCALE);
    int y = int(cy - point.y * SCALE); 
    cv::Point p{x, y};

    cv::circle(img, p, radius * SCALE, color);
}

void 
draw::drawPoint(const clipper::PointD& point, cv::Mat& img, const cv::Scalar& color) {
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;  

    int x = int(cx + point.x * SCALE);
    int y = int(cy - point.y * SCALE); 
    cv::Point p{x, y};

    cv::circle(img, p, 1, color, -1);
}

void 
draw::drawPoints(const std::vector<clipper::PointD>& points, cv::Mat& img, const cv::Scalar& color) {
    for (const auto& point : points) {
        drawPoint(point, img, color);
    }
}

void
draw::drawPolyline(const clipper::PathD& line, bool closed, cv::Mat& img, const cv::Scalar& color) {
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;

    std::vector<cv::Point> pts;
    for (const auto &p : line) {
        int x = int(cx + p.x * SCALE);
        int y = int(cy - p.y * SCALE); 

        pts.emplace_back(x, y);
    }
    cv::polylines(img, pts, closed, color, 2);
}

void
draw::drawPolylines(const clipper::PathsD& lines, bool closed, cv::Mat& img, const cv::Scalar& color) {
    for (const auto &line : lines) {
        drawPolyline(line, closed, img, color);
    }
}

void
draw::drawDubinsCurve(const dubins::DubinsCurve& curve, cv::Mat& img, const cv::Scalar& color) {
    drawPolyline(curve.dubins_to_path(DUBINS_DRAW_DISCRETIZATIONN), false, img, color);
}

void
draw::drawDubinsCurves(const std::vector<dubins::DubinsCurve>& curves, cv::Mat& img, const cv::Scalar& color) {
    for (const auto &curve : curves) {
        drawDubinsCurve(curve, img, color);
    }
}