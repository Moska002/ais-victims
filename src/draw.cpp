#include <ais-victims/draw.hpp>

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
draw::drawPolygon(const clipper::PathD& poly, cv::Mat& img, const cv::Scalar& color) {
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;

    std::vector<cv::Point> pts;
    for (const auto &p : poly) {
        // Convert polygon coordinates (math space) -> image space
        int x = int(cx + p.x * SCALE);
        int y = int(cy - p.y * SCALE); 

        pts.emplace_back(x, y);
    }
    cv::polylines(img, pts, true, color, 2); // true = closed polygon
}

void
draw::drawPolygons(const clipper::PathsD& polys, cv::Mat& img, const cv::Scalar& color) {

    for (const auto &poly : polys) {
        drawPolygon(poly, img, color);
    }
}