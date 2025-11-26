
#include <ros/ros.h>

#include <vector>

#include <std_msgs/Int32.h> 
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Polygon.h>
#include <obstacles_msgs/ObstacleArrayMsg.h>
#include <obstacles_msgs/ObstacleMsg.h>

class VictimsProblem {
    public:
        geometry_msgs::Pose exit_gate;
        geometry_msgs::Polygon borders;
        std::vector<obstacles_msgs::ObstacleMsg> obstacles;
        std::vector<obstacles_msgs::ObstacleMsg> victims;
        int exit_timeout;

        void initialize(ros::NodeHandle& nh);
    private:
        const ros::Duration TIMEOUT{10.0};
};

template <typename T>
T get_from(const std::string& topic, ros::NodeHandle& nh, const ros::Duration& timeout)
{
    auto msg = ros::topic::waitForMessage<T>(topic, nh, timeout);
    if (!msg) {
        throw std::runtime_error("Timeout waiting for message on topic: " + topic);
    }
    return *msg;
}

void VictimsProblem::initialize(ros::NodeHandle& nh) {
    exit_gate = get_from<geometry_msgs::PoseArray>("/gates", nh, TIMEOUT).poses[0];
    borders = get_from<geometry_msgs::Polygon>("/map_borders", nh, TIMEOUT);
    obstacles = get_from<obstacles_msgs::ObstacleArrayMsg>("/obstacles", nh, TIMEOUT).obstacles;
    victims = get_from<obstacles_msgs::ObstacleArrayMsg>("/victims", nh, TIMEOUT).obstacles;
    exit_timeout = get_from<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;
}


int main(int argc, char* argv[])
{
    ros::init(argc, argv, "vision_node");
    ros::NodeHandle nh;

    VictimsProblem problem;
    problem.initialize(nh);

    ROS_INFO("%d", problem.exit_timeout);

    // Don't exit the program.
    ros::spin();
}