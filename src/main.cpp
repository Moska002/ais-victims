#include <thread>
#include <ros/ros.h>
#include <iostream>
#include <chrono>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <nav_msgs/Path.h>
#include <loco_planning/Reference.h>

#include <robotplanning/problem.hpp>
#include <robotplanning/draw.hpp>
#include <robotplanning/dubins.hpp>
#include <robotplanning/utils.hpp>

#include <robotplanning/collisions.hpp>
#include <robotplanning/roadmap.hpp>
#include <robotplanning/prm.hpp>
#include <robotplanning/voronoi.hpp>

nav_msgs::Path buildRVizPath(
    const std::vector<dubins::DubinsCurve>& path, double v_max, double dt
) {
    nav_msgs::Path path_msg;
    path_msg.header.frame_id = "map";
    path_msg.header.stamp = ros::Time::now();

    for (const auto& curve : path)
    {
        auto [x, y, t, v, o] = curve.dubins_to_ref(v_max, dt);

        for (size_t i = 0; i < x.size(); ++i)
        {
            geometry_msgs::PoseStamped pose;
            pose.header = path_msg.header;

            pose.pose.position.x = x[i];
            pose.pose.position.y = y[i];
            pose.pose.position.z = 0.0;

            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, t[i]);
            pose.pose.orientation = tf2::toMsg(q);

            path_msg.poses.push_back(pose);
        }
    }

    return path_msg;
}

void publishPath(const std::vector<dubins::DubinsCurve>& path, double v_max, double dt, ros::Publisher& pub) {
    ros::Rate rate(1.0 / dt);
    ROS_INFO("Publishing reference trajectory...");

    loco_planning::Reference msg;

    try {
        for (size_t i = 0; i < path.size() && ros::ok(); ++i) {

            auto [x, y, t, v, o] = path[i].dubins_to_ref(v_max, dt);
            for (size_t j = 0; j < x.size(); ++j) {
                msg.x_d     = x[j];
                msg.y_d     = y[j];
                msg.theta_d = t[j];
                msg.v_d     = v[j];
                msg.omega_d = o[j];

                pub.publish(msg);

                rate.sleep();
            }

        }
    } catch (const std::exception& e) {
        ROS_WARN("Exception while publishing reference.");
        return;
    }

    ROS_INFO("Reference trajectory published.");

    msg.v_d     = .0;
    msg.omega_d = .0;
    msg.plan_finished = true;
    pub.publish(msg);

    return;
}

int main(int argc, char* argv[]) {
    ros::init(argc, argv, "roadmap_node");
    ros::NodeHandle nh;
    VictimsProblem problem;
    std::unique_ptr<Roadmap> roadmap;

    ROS_INFO("--- START ---");
    
    if ( argc < 4 ) {
        ROS_ERROR("Usage: roadmap [prm|voronoi] [brute|milp] [cost] <velocity>");
        return 1;
    }

    double robot_vel = 0.3;
    if (argc == 5) {
        robot_vel = std::stod(argv[4]);
    }

    double max_cost  = std::stod(argv[3]);
    std::string roadmap_string = std::string(argv[1]);
    std::transform(roadmap_string.begin(), roadmap_string.end(), roadmap_string.begin(), [](unsigned char c) {
        return std::tolower(c);
    });
    if (roadmap_string == "prm") {
        roadmap = std::make_unique<PRM>(500, 10, euclidean_distance);
    } else if (roadmap_string == "voronoi") {
        roadmap = std::make_unique<Voronoi>(euclidean_distance);
    } else {
        ROS_ERROR("Roadmap type not in [prm|voronoi]");
        return 1;
    }
    std::string solver_type = std::string(argv[2]);
    std::transform(solver_type.begin(), solver_type.end(), solver_type.begin(), [](unsigned char c) {
        return std::tolower(c);
    });
    if (solver_type != "brute" && solver_type != "milp") {
        ROS_ERROR("Roadmap type not in [brute|milp]");
        return 1;
    }
    
    ROS_INFO("Initializing problem");
    ros::Duration(1.0).sleep();
    problem.initialize(nh);
    ros::Publisher ref_pub  = nh.advertise<loco_planning::Reference>("/limo0/ref", 10);
    ros::Publisher rviz_pub = nh.advertise<nav_msgs::Path>("/path", 1, true);
    
    std::vector<clipper::PointD> key_points = {};
    if (collisions::is_point_inside_any_polygon(problem.start_gate.position, problem.obstacles)) {
        ROS_ERROR("Starting gate (%f, %f) is clipped with inflated obstacle", 
            problem.start_gate.position.x, problem.start_gate.position.y
        );
        return 1;
    }

    key_points.push_back(problem.start_gate.position);
    for (const auto& v : problem.victims) {
        if (!collisions::is_point_inside_any_polygon(v.position, problem.obstacles)){
            key_points.push_back(v.position);
        } else {
            ROS_WARN("Skipping victim (%f, %f) with %d: clipped with inflated obstacle", 
                v.position.x, v.position.y, v.value
            );
        }
    }

    if (collisions::is_point_inside_any_polygon(problem.exit_gate.position, problem.obstacles)) {
        ROS_ERROR("Exit gate (%f, %f) is clipped with inflated obstacle", 
            problem.exit_gate.position.x, problem.exit_gate.position.y
        );
        return 1;
    }
    key_points.push_back(problem.exit_gate.position);

    cv::Mat problem_img = cv::Mat::zeros(800, 800, CV_8UC3);
    draw::drawVictimsProblem(problem, problem_img);
    draw::drawPolylines(problem.obstacles_roadmap, true, problem_img, cv::Scalar(255, 255, 100));
    cv::imwrite("base.png", problem_img);

    ROS_INFO("Constructing %s roadmap", roadmap_string.c_str());
    auto roadmap_start = std::chrono::steady_clock::now();
    roadmap->create(problem.borders, problem.obstacles_roadmap, key_points);
    auto roadmap_end = std::chrono::steady_clock::now();
    double roadmap_time_ms = std::chrono::duration<double, std::milli>(roadmap_end - roadmap_start).count();
    ROS_INFO("Roadmap completed in %f ms", roadmap_time_ms);
    
    cv::Mat p_img = problem_img.clone();
    draw::drawRoadmap(*roadmap, p_img, cv::Scalar(255, 0, 255),cv::Scalar(255, 0, 0));
    cv::imwrite("roadmap.png", p_img);

    ROS_INFO("Building and solving Orienteering problem");

    auto dijkstra_start = std::chrono::steady_clock::now();
    problem.build_approx_graph(key_points, *roadmap);
    auto dijkstra_end = std::chrono::steady_clock::now();
    double dijkstra_time_ms = std::chrono::duration<double, std::milli>(dijkstra_end - dijkstra_start).count();

    ROS_INFO("Dijkstra completed in %f ms", dijkstra_time_ms);

    cv::Mat graph_img = problem_img.clone();
    for (size_t i = 0; i < problem.approx_graph.size(); ++i) {
        for (size_t j = 1; j < problem.approx_graph.size(); ++j) {
            draw::drawPolyline(problem.approx_graph[i][j].path, false, graph_img, cv::Scalar(255, 255, 0));
        }
    }
    cv::imwrite("graph.png", graph_img);

    clipper::PathD final_path; std::vector<int> sequence; 
    auto solver_start = std::chrono::steady_clock::now();
    if(solver_type == "brute") {
        std::tie(final_path, sequence) = problem.solve_bruteforce(max_cost);
    } else {
        std::tie(final_path, sequence)= problem.solve_milp(max_cost);
    }
    auto solver_end = std::chrono::steady_clock::now();
    double solver_time_ms = std::chrono::duration<double, std::milli>(solver_end - solver_start).count();
    
    ROS_INFO("Solver execution time: %.3f ms", solver_time_ms);

    if (final_path.empty()) {
        ROS_ERROR("Infeasible problem detected");
        return 2;
    } else {
        for (size_t i = 0; i < sequence.size() - 1; ++i ) {
            ROS_INFO("Path Step: %d -> %d", sequence[i], sequence[i + 1]);
        }
    }
    
    // Remove first, last and all contiguos duplicates
    clipper::PathD cleared_path{};
    for (size_t i = 1; i < final_path.size() - 1; ++i) {
        if (final_path[i-1] != final_path[i]) {
            cleared_path.push_back(final_path[i]);
        }
    }

    auto multi_start = std::chrono::steady_clock::now();
    auto paths = dubins::multipoint_path_without_intersections(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        problem.filter_path(cleared_path, key_points),
        problem.MAX_TRAJECTORY_CURVE, problem.borders, problem.obstacles, 
        10, 4
    );
    auto multi_end = std::chrono::steady_clock::now();
    double multi_time_ms = std::chrono::duration<double, std::milli>(multi_end - multi_start).count();

    ROS_INFO("Multipoint execution time: %.3f ms", multi_time_ms);
    if (paths.has_value()) {
        cv::Mat curve = problem_img.clone();
        draw::drawDubinsCurves(*paths, curve, cv::Scalar(255, 0, 255));
        cv::imwrite("filtered_curve.png", curve);

        rviz_pub.publish(buildRVizPath(*paths, robot_vel, 0.01));
        std::thread t{publishPath, std::cref(*paths), robot_vel, 0.01, std::ref(ref_pub)};
        t.join();
    } else {
        ROS_WARN("No viable Dubins path found");
    }

    ROS_INFO("--- END ---");
}