#pragma once

#include <robotplanning/roadmap.hpp>

#include <ros/ros.h>

#include <opencv2/opencv.hpp>
#include <clipper2/clipper.h>

#include <vector>

namespace clipper = Clipper2Lib;

struct PositionAndAngle {
    clipper::PointD position;
    double angle;
};

struct Victim {
    clipper::PointD position;
    int value;
};

struct PathWithCost {
    clipper::PathD path;
    double cost;
};

class VictimsProblem {
public:
    PositionAndAngle start_gate, exit_gate;
    clipper::PathD borders;
    clipper::PathsD obstacles, obstacles_roadmap;
    std::vector<Victim> victims;
    int exit_timeout;

    std::vector<std::vector<PathWithCost>> approx_graph;

    void initialize(ros::NodeHandle& nh);
    void build_approx_graph(const std::vector<clipper::PointD>& points, const Roadmap& roadmap);
    std::pair<clipper::PathD, std::vector<int>> solve_milp(double max_cost);
    std::pair<clipper::PathD, std::vector<int>> solve_bruteforce(double max_cost);

    clipper::PathD filter_path(const clipper::PathD& src, const std::vector<clipper::PointD>& key_points);
    
    // https://github.com/agilexrobotics/limo-doc/blob/master/Limo%20user%20manual(EN).md
    const double ACK_TURNING_RADIUS{0.4}; 
    const double MAX_TRAJECTORY_CURVE = 1 / ACK_TURNING_RADIUS;
    const double ROBOT_OFFSET{0.35};
private:
    const ros::Duration TIMEOUT{10.0};
    const int APPROX_SIDES{16};

    clipper::PathsD
    clip_obstacles_to_boundaries(const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

};