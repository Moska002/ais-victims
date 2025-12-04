
#include <ais-victims/roadmap.hpp>
#include <ais-victims/draw.hpp>

#include <ais-victims/dubins.hpp>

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

bool
VictimsProblem::is_point_inside_borders(const clipper::PointD& point) const {
    return clipper::PointInPolygon(point, borders[0]) == clipper::PointInPolygonResult::IsInside;
}

bool
VictimsProblem::is_point_inside_obstacles(const clipper::PointD& point) const {
    bool inside = false;
    
    size_t i = 0;
    while (i < obstacles.size() && !inside) {
        if (clipper::PointInPolygon(point, obstacles.at(i)) == clipper::PointInPolygonResult::IsInside){
            inside = true;
        }

        ++i;
    }
    
    return inside;
}

void
VictimsProblem::initialize(ros::NodeHandle& nh) {
    //initial = get_from<geometry_msgs::PoseArray>("/initialposition", nh, TIMEOUT).poses[0];
    gate = get_from<geometry_msgs::PoseArray>("/gates", nh, TIMEOUT).poses[0];

    auto borders_raw = get_from<geometry_msgs::Polygon>("/map_borders", nh, TIMEOUT);
    borders.push_back( polygon_to_clipper_path(borders_raw.points) );
    
    borders = clipper::InflatePaths(borders, ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    );
    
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

    VictimsProblem problem;

    ros::Duration(1.0).sleep();
    problem.initialize(nh);

    ROS_INFO("%d", problem.exit_timeout);

    cv::Mat img = cv::Mat::zeros(800, 800, CV_8UC3);
    draw::drawPolylines(problem.obstacles, true, img, cv::Scalar(0, 255, 0));
    draw::drawPolylines(problem.borders, true, img, cv::Scalar(255, 255, 255));

    for (const auto& victim : problem.victims) {
        draw::drawPoint(
            clipper::PointD{victim.x, victim.y}, 
            img, cv::Scalar(0, 0, 255)
        );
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
        problem.obstacles
    );
    draw::drawPolyline(d_obs.dubins_to_path(64), false, img, cv::Scalar(255, 0, 255));

    draw::drawCircle({0, 0}, 4 / problem.MAX_TRAJECTORY_CURVE, img, cv::Scalar(255, 255, 255));

    cv::imshow("Field", img);
    cv::waitKey();

    ROS_INFO("%d", problem.exit_timeout);

    ros::spin();
}