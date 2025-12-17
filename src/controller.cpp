#include <ais-victims/controller.hpp>
#include <limits>
#include <iostream>

PreviewPointController::PreviewPointController(double lookahead_dist, double target_vel, double gain)
    : lookahead_dist_(lookahead_dist), target_vel_(target_vel), gain_(gain), current_idx_(0), completed_(false) {}

void PreviewPointController::setPath(const std::vector<std::pair<double, double>>& path) {
    path_ = path;
    current_idx_ = 0;
    completed_ = false;
}

double PreviewPointController::getDistance(const std::pair<double, double>& p1, const std::pair<double, double>& p2) const {
    return std::hypot(p1.first - p2.first, p1.second - p2.second);
}

std::pair<double, double> PreviewPointController::computeCommand(const std::pair<double, double>& current_pos, double current_yaw) {
    if (path_.empty()) {
        return {0.0, 0.0};
    }

    // 1. Find closest point on path (starting search from current_idx_)
    double min_dist = std::numeric_limits<double>::max();
    size_t closest_idx = current_idx_;

    // Search a window ahead to allow progress, but allow finding closer points if we drifted
    // For simplicity, search from current_idx_ forward.
    // Optimization: Stop if distance starts increasing significantly? For now, linear scan is strictly safer 
    // but we can limit the window size if paths are huge. Assuming reasonable path sizes.
    // Actually, simple robust way: search from current_idx to end.
    
    for (size_t i = current_idx_; i < path_.size(); ++i) {
        double d = getDistance(current_pos, path_[i]);
        if (d < min_dist) {
            min_dist = d;
            closest_idx = i;
        }
    }
    
    // Update current_idx_ to closest to handle progress
    current_idx_ = closest_idx;

    // Check completion condition (close to end)
    if (current_idx_ >= path_.size() - 1 && min_dist < lookahead_dist_) {
        completed_ = true;
        return {0.0, 0.0};
    }

    // 2. Find target point lookahead_dist away from closest point
    size_t target_idx = closest_idx;
    for (size_t i = closest_idx; i < path_.size(); ++i) {
        double d = getDistance(path_[closest_idx], path_[i]);
        if (d >= lookahead_dist_) {
            target_idx = i;
            break;
        }
    }
    
    // If we ran off the end, pick the last one
    if (target_idx == closest_idx && closest_idx < path_.size() - 1) { // Didn't find one further, take last
         target_idx = path_.size() - 1;
    }

    std::pair<double, double> target = path_[target_idx];

    // 3. Compute Control
    double dx = target.first - current_pos.first;
    double dy = target.second - current_pos.second;
    double target_yaw = std::atan2(dy, dx);
    
    double yaw_error = target_yaw - current_yaw;
    
    // Normalize angle to [-pi, pi]
    while (yaw_error > M_PI) yaw_error -= 2 * M_PI;
    while (yaw_error < -M_PI) yaw_error += 2 * M_PI;

    double w = gain_ * yaw_error;
    
    return {target_vel_, w};
}

bool PreviewPointController::completed() const {
    return completed_;
}
