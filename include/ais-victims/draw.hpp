#pragma once

#include <clipper2/clipper.h>
#include <opencv2/opencv.hpp>

namespace draw {

    namespace clipper = Clipper2Lib;

    void drawPolygons(const clipper::PathsD &polys, cv::Mat &img, const cv::Scalar &color);

}