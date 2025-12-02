#pragma once

#include <ros/ros.h>

#include <opencv2/opencv.hpp>
// #define CLIPPER2_HEADER_ONLY
#include <clipper2/clipper.h>

#include <vector>

#include <geometry_msgs/Pose.h>
#include <obstacles_msgs/ObstacleMsg.h>

namespace clipper = Clipper2Lib;

class VictimsProblem {
    public:
        geometry_msgs::Pose exit_gate;
        clipper::PathsD borders;
        clipper::PathsD obstacles;
        std::vector<obstacles_msgs::ObstacleMsg> victims;
        int exit_timeout;


        void initialize(ros::NodeHandle& nh);
        bool is_point_inside_borders(const clipper::PointD& point) const;
        bool is_point_inside_obstacles(const clipper::PointD& point) const;
        
        // https://github.com/agilexrobotics/limo-doc/blob/master/Limo%20user%20manual(EN).md
        const double ACK_TURNING_RADIUS{0.4}; 
        const double ROBOT_OFFSET{0.35};
    private:
        const ros::Duration TIMEOUT{10.0};
        const int APPROX_SIDES{64};
};