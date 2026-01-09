#include <thread>
#include <ros/ros.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <nav_msgs/Path.h>
#include <loco_planning/Reference.h>

#include <ais-victims/problem.hpp>
#include <ais-victims/draw.hpp>
#include <ais-victims/dubins.hpp>
#include <ais-victims/utils.hpp>

#include <ais-victims/roadmap.hpp>
#include <ais-victims/prm.hpp>
#include <ais-victims/voronoi.hpp>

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

    ROS_INFO("--- START ---");
    ros::Publisher ref_pub  = nh.advertise<loco_planning::Reference>("/limo0/ref", 10);
    ros::Publisher rviz_pub = nh.advertise<nav_msgs::Path>("/path", 1, true);

    VictimsProblem problem;
    PRM roadmap(500, 10, euclidean_distance);
    
    ros::Duration(1.0).sleep();
    if ( argc < 2 ) {
        ROS_ERROR("Missing cost value");
        return 1;
    }
    double max_cost = std::stod(argv[1]);
    problem.initialize(nh);
    
    std::vector<clipper::PointD> key_points = {};
    key_points.push_back(problem.start_gate.position);
    for (const auto& v : problem.victims) {
        key_points.push_back(v.position);
    }
    key_points.push_back(problem.exit_gate.position);

    cv::Mat problem_img = cv::Mat::zeros(800, 800, CV_8UC3);
    draw::drawVictimsProblem(problem, problem_img);
    cv::imwrite("base.png", problem_img);

    cv::Mat v_img = problem_img.clone();
    Voronoi v(euclidean_distance);
    v.create(problem.borders, problem.obstacles);
    draw::drawRoadmap(v, v_img, cv::Scalar(255, 0, 255),cv::Scalar(255, 0, 0));
    cv::imwrite("voronoi.png", v_img);

    cv::Mat p_img = problem_img.clone();
    roadmap.create(problem.borders, problem.obstacles, key_points);
    draw::drawRoadmap(roadmap, p_img, cv::Scalar(255, 0, 255),cv::Scalar(255, 0, 0));
    cv::imwrite("prm.png", p_img);

    problem.build_approx_graph(key_points, roadmap);
    auto [final_path, sequence] = problem.solve_approx_graph(max_cost);

    // draw::drawPRM(roadmap, img, cv::Scalar(255, 0, 0),cv::Scalar(255, 0, 0));
    // draw::drawPolyline(final_path, false, img, cv::Scalar(255, 255, 255));
    
    // Remove first, last and all contiguos duplicates
    clipper::PathD cleared_path{};
    for (size_t i = 1; i < final_path.size() - 1; ++i) {
        if (final_path[i-1] != final_path[i]) {
            cleared_path.push_back(final_path[i]);
        }
    }

    auto paths = dubins::multipoint_path(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        cleared_path,
        problem.MAX_TRAJECTORY_CURVE, 10, 4
    );
    // if (paths.has_value())
        // draw::drawDubinsCurves(*paths, img, cv::Scalar(255, 255, 255));

    paths = dubins::multipoint_path_without_intersections(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        cleared_path,
        problem.MAX_TRAJECTORY_CURVE, problem.borders, problem.obstacles, 
        10, 4
    );
    if (paths.has_value()) {
        cv::Mat curve = problem_img.clone();
        draw::drawDubinsCurves(*paths, curve, cv::Scalar(255, 0, 255));
        cv::imwrite("base_curve.png", curve);
    }

    paths = dubins::multipoint_path_without_intersections(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        problem.filter_path(cleared_path, key_points),
        problem.MAX_TRAJECTORY_CURVE, problem.borders, problem.obstacles, 
        10, 4
    );
    if (paths.has_value()) {
        cv::Mat curve = problem_img.clone();
        draw::drawDubinsCurves(*paths, curve, cv::Scalar(255, 0, 255));
        cv::imwrite("filtered_curve.png", curve);
    }

    rviz_pub.publish(buildRVizPath(*paths, 0.5, 0.001));
    /*
    std::thread t{publishPath, std::cref(*paths), 0.5, 0.001, std::ref(ref_pub)};
    t.join();
    */
}