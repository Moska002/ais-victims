#pragma once

#include <clipper2/clipper.h>
#include <opencv2/opencv.hpp>

namespace draw {

    namespace clipper = Clipper2Lib;

    const int SCALE = 20;

    void drawPoint(const clipper::PointD& point, cv::Mat& img, const cv::Scalar& color);
    void drawPoints(const std::vector<clipper::PointD>& points, cv::Mat& img, const cv::Scalar& color);
    void drawPolygon(const clipper::PathD& poly, cv::Mat& img, const cv::Scalar& color);
    void drawPolygons(const clipper::PathsD& polys, cv::Mat& img, const cv::Scalar& color);
}