#pragma once

#include <clipper2/clipper.h>
#include <opencv2/opencv.hpp>

namespace draw {

    namespace clipper = Clipper2Lib;

    const int SCALE = 20;

    void drawArrow(const clipper::PointD& origin, double rotation, double lenght,
        cv::Mat& img, const cv::Scalar& color);

    void drawCircle(const clipper::PointD& point, double radius, cv::Mat& img, const cv::Scalar& color);

    void drawPoint(const clipper::PointD& point, cv::Mat& img, const cv::Scalar& color);
    void drawPoints(const std::vector<clipper::PointD>& points, cv::Mat& img, const cv::Scalar& color);

    void drawPolyline(const clipper::PathD& line, bool closed, cv::Mat& img, const cv::Scalar& color);
    void drawPolylines(const clipper::PathsD& lines, bool closed, cv::Mat& img, const cv::Scalar& color);
}