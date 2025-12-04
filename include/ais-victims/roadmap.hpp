#pragma once

#include <ros/ros.h>

#include <opencv2/opencv.hpp>
#include <clipper2/clipper.h>

#include <vector>

#include <geometry_msgs/Pose.h>

namespace clipper = Clipper2Lib;

struct Victim {
    double x, y;
    int value;
};

class VictimsProblem {
    public:
        geometry_msgs::Pose gate;
        clipper::PathsD borders;
        clipper::PathsD obstacles;
        std::vector<Victim> victims;
        int exit_timeout;


        void initialize(ros::NodeHandle& nh);
        bool is_point_inside_borders(const clipper::PointD& point) const;
        bool is_point_inside_obstacles(const clipper::PointD& point) const;
        
        // https://github.com/agilexrobotics/limo-doc/blob/master/Limo%20user%20manual(EN).md
        const double ACK_TURNING_RADIUS{0.4}; 
        const double MAX_TRAJECTORY_CURVE = 1 / ACK_TURNING_RADIUS;
        const double ROBOT_OFFSET{0.35};
    private:
        const ros::Duration TIMEOUT{10.0};
        const int APPROX_SIDES{64};
};