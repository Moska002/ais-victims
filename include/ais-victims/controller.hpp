#pragma once

#include <vector>
#include <utility>
#include <cmath>

class PreviewPointController {
public:
    PreviewPointController(double lookahead_dist, double target_vel, double gain);

    void setPath(const std::vector<std::pair<double, double>>& path);
    
    // Returns {velocity, angular_velocity}
    std::pair<double, double> computeCommand(const std::pair<double, double>& current_pos, double current_yaw);

    bool completed() const;

private:
    std::vector<std::pair<double, double>> path_;
    double lookahead_dist_;
    double target_vel_;
    double gain_;
    
    size_t current_idx_;
    bool completed_;

    double getDistance(const std::pair<double, double>& p1, const std::pair<double, double>& p2) const;
};
