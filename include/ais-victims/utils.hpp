#pragma once 

#include <tuple>

#include <geometry_msgs/Quaternion.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace utils {

using RollPitchYaw = std::tuple<double, double, double>;

inline RollPitchYaw
quaternion_to_RPY(const tf2::Quaternion& q) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    return std::make_tuple(roll, pitch, yaw);
}

inline RollPitchYaw
quaternion_to_RPY(const geometry_msgs::Quaternion& q) {
    double roll, pitch, yaw;
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

    return std::make_tuple(roll, pitch, yaw);
}

template <typename T>
inline T 
get_from_topic(const std::string& topic, ros::NodeHandle& nh, const ros::Duration& timeout)
{
    auto msg = ros::topic::waitForMessage<T>(topic, nh, timeout);
    if (!msg) {
        throw std::runtime_error("Timeout waiting for message on topic: " + topic);
    }
    return *msg;
}

}