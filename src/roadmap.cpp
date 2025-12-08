
#include <ais-victims/roadmap.hpp>
#include <ais-victims/draw.hpp>
#include <ais-victims/dubins.hpp>
#include <ais-victims/prm.hpp>

#include <std_msgs/Int32.h> 
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/Point32.h>
#include <obstacles_msgs/ObstacleArrayMsg.h>
#include <obstacles_msgs/ObstacleMsg.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tuple>

using RollPitchYaw = std::tuple<double, double, double>;

RollPitchYaw quaternion_to_RPY(const geometry_msgs::Quaternion& q) {
    double roll, pitch, yaw;
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

    return std::make_tuple(roll, pitch, yaw);
}

template <typename T>
T 
get_from(const std::string& topic, ros::NodeHandle& nh, const ros::Duration& timeout)
{
    auto msg = ros::topic::waitForMessage<T>(topic, nh, timeout);
    if (!msg) {
        throw std::runtime_error("Timeout waiting for message on topic: " + topic);
    }
    return *msg;
}

clipper::PathD
polygon_to_clipper_path(const std::vector<geometry_msgs::Point32>& polygon) {
    clipper::PathD clipper_polygon;

    for (const auto& point : polygon) {
        clipper_polygon.push_back({point.x, point.y});
    }

    return clipper_polygon;
}

clipper::PathD
approximate_cylinder_to_path(double cx, double cy, double radius, int numSides)
{
    clipper::PathD path;
    path.reserve(numSides);

    for (int i = 0; i < numSides; ++i) {
        double angle = 2.0 * M_PI * i / numSides;
        double x = cx + radius * cos(angle);
        double y = cy + radius * sin(angle);
        path.push_back({x, y});
    }

    return path;
}

void
VictimsProblem::initialize(ros::NodeHandle& nh) {
    //initial = get_from<geometry_msgs::PoseArray>("/initialposition", nh, TIMEOUT).poses[0];
    gate = get_from<geometry_msgs::PoseArray>("/gates", nh, TIMEOUT).poses[0];

    auto borders_raw = get_from<geometry_msgs::Polygon>("/map_borders", nh, TIMEOUT);
    borders = polygon_to_clipper_path(borders_raw.points);
    
    borders = clipper::InflatePaths({borders}, -ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    )[0];
    
    auto obstacles_raw = get_from<obstacles_msgs::ObstacleArrayMsg>("/obstacles", nh, TIMEOUT).obstacles;
    for (const obstacles_msgs::ObstacleMsg& o : obstacles_raw) {
        if (o.radius == 0) {
            obstacles.push_back(polygon_to_clipper_path(o.polygon.points));
        } else {
            geometry_msgs::Point32 center = o.polygon.points[0];
            obstacles.push_back(clipper::Ellipse(
                clipper::PointD{center.x, center.y}, o.radius, o.radius, APPROX_SIDES
            ));
        }
    }
    
    obstacles = clipper::InflatePaths(obstacles, ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    );

    auto victims_raw = get_from<obstacles_msgs::ObstacleArrayMsg>("/victims", nh, TIMEOUT).obstacles;
    for (const obstacles_msgs::ObstacleMsg& victim : victims_raw) {
        geometry_msgs::Point32 center = victim.polygon.points[0];
        victims.push_back({center.x, center.y, victim.radius});
    }

    exit_timeout = get_from<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;

}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "roadmap_node");
    ros::NodeHandle nh;
    ROS_INFO("--- START ---");
    VictimsProblem problem;
    PRM roadmap(500,10, euclidean_distance);

    problem.initialize(nh);
    roadmap.create(problem.borders, problem.obstacles);
    ROS_INFO("--- PRM NODE COORDINATES ---");
        // 1. Get the vector of Vertex objects
        const std::vector<Vertex>& nodes = roadmap.get_nodes();

        ROS_INFO("Generated PRM with %zu nodes.", nodes.size());

        // 2. Loop through each node and print its coordinates
        size_t index = 0;
        for (const auto& v : nodes) {
            // ROS_INFO prints the message to the console/log
            ROS_INFO("Node %zu: (x=%.2f, y=%.2f)", index++, v.coord.x, v.coord.y);
            
            // Optional: Only print the first few nodes to avoid console spam
            if (index > 10) { 
                ROS_INFO("... (showing only first 10 nodes)");
                break;
            }
    }
    ROS_INFO("------------------------------");
    
    ros::Duration(1.0).sleep();
    ROS_INFO("%d", problem.exit_timeout);

    cv::Mat img = cv::Mat::zeros(800, 800, CV_8UC3);
    draw::drawPolylines(problem.obstacles, true, img, cv::Scalar(0, 255, 0));
    draw::drawPolyline(problem.borders, true, img, cv::Scalar(255, 255, 255));

    for (const auto& victim : problem.victims) {
        draw::drawPoint(
            clipper::PointD{victim.x, victim.y}, 
            img, cv::Scalar(0, 0, 255)
        );
    }

    for (const auto& v : roadmap.get_nodes()) {
         draw::drawPoint(v.coord, img, cv::Scalar(255, 0, 0)); 
    }

    using CanonicalEdge = std::tuple<double, double, double, double>;
    std::set<CanonicalEdge> drawn_edges;
    
    for (const auto& v : roadmap.get_nodes()) {
        draw::drawPoint(v.coord, img, cv::Scalar(255, 0, 0)); 

        for (const auto& neighbor_ptr : v.get_neighbors()) { 
            clipper::PointD q_coord = neighbor_ptr->coord;
            
            clipper::PointD p1, p2;
            if (v.coord.x < q_coord.x || (v.coord.x == q_coord.x && v.coord.y < q_coord.y)) {
                p1 = v.coord;
                p2 = q_coord;
            } else {
                p1 = q_coord;
                p2 = v.coord;
            }

            CanonicalEdge current_edge = {p1.x, p1.y, p2.x, p2.y};

            if (drawn_edges.find(current_edge) == drawn_edges.end()) {
                clipper::PathD edge_path = make_segment(v.coord, q_coord);
                draw::drawPolyline(edge_path, false, img, cv::Scalar(0, 0, 255)); 
                drawn_edges.insert(current_edge);
            }
        }
    }
    auto [gate_r, gate_p, gate_y] = quaternion_to_RPY(problem.gate.orientation);
    
    draw::drawArrow(
        clipper::PointD{problem.gate.position.x, problem.gate.position.y},
        gate_y, 
        2, img, cv::Scalar(0, 255, 255)
    );

    dubins::DubinsCurve dubins = dubins::dubins_shortest_path(
        {0, 0, 0}, 
        {problem.gate.position.x, problem.gate.position.y, gate_y},
        problem.MAX_TRAJECTORY_CURVE
    );
    draw::drawPolyline(dubins.dubins_to_path(64), false, img, cv::Scalar(255, 0, 0));
    
    dubins::DubinsCurve d_obs = dubins::dubins_shortest_path_without_intersections(
        {0, 0, 0}, 
        {problem.gate.position.x, problem.gate.position.y, gate_y},
        problem.MAX_TRAJECTORY_CURVE,
        problem.borders, problem.obstacles
    );
    draw::drawPolyline(d_obs.dubins_to_path(64), false, img, cv::Scalar(255, 0, 255));

    draw::drawCircle({0, 0}, 4 / problem.MAX_TRAJECTORY_CURVE, img, cv::Scalar(255, 255, 255));

    cv::imshow("Field", img);
    cv::waitKey();

    ROS_INFO("%d", problem.exit_timeout);

    ros::spin();
}