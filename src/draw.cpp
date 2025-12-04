#include <ais-victims/draw.hpp>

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
        // Convert polygon coordinates (math space) -> image space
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