#include <ais-victims/draw.hpp>

void draw::drawPolygons(const clipper::PathsD &polys, cv::Mat &img, const cv::Scalar &color) {
    const int cx = img.cols / 2;
    const int cy = img.rows / 2;
    const int scale = 20;

    for (const auto &poly : polys)
    {
        std::vector<cv::Point> pts;
        for (const auto &p : poly)
        {
            // Convert polygon coordinates (math space) -> image space
            int x = int(cx + p.x * scale);
            int y = int(cy - p.y * scale); // invert Y

            pts.emplace_back(x, y);
        }
        cv::polylines(img, pts, true, color, 2); // true = closed polygon
    }
}