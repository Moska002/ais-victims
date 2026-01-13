#include <ais-victims/problem.hpp>
#include <ais-victims/dubins.hpp>
#include <ais-victims/collisions.hpp>
#include <ais-victims/utils.hpp>

#include <std_msgs/Int32.h> 
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Polygon.h>
#include <geometry_msgs/Point32.h>
#include <obstacles_msgs/ObstacleArrayMsg.h>
#include <obstacles_msgs/ObstacleMsg.h>

#include <tuple>
#include <algorithm>
#include <casadi/casadi.hpp>

clipper::PathD
polygon_to_clipper_path(const std::vector<geometry_msgs::Point32>& polygon) {
    clipper::PathD clipper_polygon;
    for (const auto& point : polygon) {
        clipper_polygon.push_back({point.x, point.y});
    }
    return clipper_polygon;
}

void
VictimsProblem::initialize(ros::NodeHandle& nh) {
    start_gate = {{.0, .0}, .0};

    auto exit_raw  = utils::get_from_topic<geometry_msgs::PoseArray>("/gates", nh, TIMEOUT).poses[0];
    auto [er, ep, ey] = utils::quaternion_to_RPY(exit_raw.orientation);
    exit_gate  = {{exit_raw.position.x, exit_raw.position.y}, ey};

    auto borders_raw = utils::get_from_topic<geometry_msgs::Polygon>("/map_borders", nh, TIMEOUT);
    borders = polygon_to_clipper_path(borders_raw.points);
    
    borders = clipper::InflatePaths({borders}, -ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    )[0];
    
    auto obstacles_raw = utils::get_from_topic<obstacles_msgs::ObstacleArrayMsg>("/obstacles", nh, TIMEOUT).obstacles;
    clipper::PathsD obstacles_list;
    for (const obstacles_msgs::ObstacleMsg& o : obstacles_raw) {
        if (o.radius == 0) {
            obstacles_list.push_back(polygon_to_clipper_path(o.polygon.points));
        } else {
            geometry_msgs::Point32 c = o.polygon.points[0];
            obstacles_list.push_back(clipper::Ellipse(
                clipper::PointD{c.x, c.y}, o.radius, o.radius, APPROX_SIDES
            ));
        }
    }
    
    obstacles  = clipper::InflatePaths(obstacles_list, ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    );
    obstacles_roadmap = clipper::InflatePaths(obstacles_list, 1.5 * ROBOT_OFFSET, 
        clipper::JoinType::Bevel, clipper::EndType::Polygon
    );

    obstacles = clip_obstacles_to_boundaries(borders, obstacles);
    obstacles_roadmap = clip_obstacles_to_boundaries(borders, obstacles_roadmap);

    auto victims_raw = utils::get_from_topic<obstacles_msgs::ObstacleArrayMsg>("/victims", nh, TIMEOUT).obstacles;
    for (const obstacles_msgs::ObstacleMsg& victim : victims_raw) {
        geometry_msgs::Point32 center = victim.polygon.points[0];
        victims.push_back({{center.x, center.y}, static_cast<int>(victim.radius)});
    }

    exit_timeout = utils::get_from_topic<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;
}

clipper::PathsD 
VictimsProblem::clip_obstacles_to_boundaries(const clipper::PathD& boundaries, const clipper::PathsD& obstacles) {
    if (boundaries.empty()) return obstacles;
    clipper::PathsD processed_obstacles;
    for (size_t i = 0; i < obstacles.size(); ++i) {
        const auto& obstacle = obstacles[i];
        bool all_inside = true;
        for (const auto& pt : obstacle)
            if (!collisions::is_point_inside_polygon(pt, boundaries)) all_inside = false;
        
        if (all_inside) {
            processed_obstacles.push_back(obstacle);
        } else {
            clipper::ClipperD clipper;
            clipper.AddSubject({obstacle});
            clipper.AddClip({boundaries});
            clipper::PathsD clipped_result;
            clipper.Execute(clipper::ClipType::Intersection, clipper::FillRule::NonZero, clipped_result);
            for (const auto& clipped_poly : clipped_result) {
                if (clipped_poly.size() >= 3) processed_obstacles.push_back(clipped_poly);
            }
        }
    }
    return processed_obstacles;
}

std::pair<clipper::PathD, std::vector<int>>
VictimsProblem::solve_approx_graph(double max_cost) {
    size_t N = approx_graph.size();
    casadi::Opti opti;

    // --- Decision Variables ---
    casadi::MX X = opti.variable(N, N);
    casadi::MX U = opti.variable(N);

    opti.set_domain(X, "integer");
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            opti.subject_to(X(i, j) >= 0);
            opti.subject_to(X(i, j) <= 1);
        }
    }

    // --- Flow constraints ---
    for (size_t i = 0; i < N; ++i) {
        casadi::MX out_degree = 0, in_degree = 0;
        for (size_t j = 0; j < N; ++j) {
            out_degree += X(i, j);
            in_degree  += X(j, i);
        }
        
        if (i == 0) { 
            // Start
            opti.subject_to(out_degree == 1);
            opti.subject_to(in_degree  == 0);
        } else if (i == N - 1) {
            // Exit
            opti.subject_to(in_degree  == 1);
            opti.subject_to(out_degree == 0);
        } else {
            // Victims
            opti.subject_to(out_degree <= 1);
            opti.subject_to(in_degree == out_degree);
        }

        // Loops
        opti.subject_to(X(i, i) == 0);
    }

    // --- Subtour deletion (MTZ) ---
    casadi::MX dN = (double) N;

    opti.subject_to(U(0) == 1);
    for (size_t i = 1; i < N; ++i) {
        opti.subject_to(U(i) >= 1);
        opti.subject_to(U(i) <= dN);
    }

    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 1; j < N; ++j) {
            if (i != j) {
                opti.subject_to(U(j) >= U(i) + 1 - (dN + 1) * (1 - X(i, j)));
            }
        }
    }

    // --- Obiettivo: Massimizzare Reward ---
    casadi::MX total_reward = 0;
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 1; j < N - 1; ++j) {
            total_reward += (double) victims[j - 1].value * X(i, j);
        }
    }
    opti.minimize(-total_reward);

    // --- Vincolo di Budget ---
    casadi::MX total_path_cost = 0;
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            total_path_cost += approx_graph[i][j].cost * X(i, j);
        }
    }
    opti.subject_to(total_path_cost <= max_cost);

    // --- Solver Setup ---
    casadi::Dict opts, bonmin_opts;
    bonmin_opts["milp_strategy"] = "solve_to_optimality";
    bonmin_opts["nlp_log_level"] = 0;
    opti.solver("bonmin", opts, bonmin_opts);

    clipper::PathD final_path;
    std::vector<int> sequence;

    try {
        casadi::OptiSol sol = opti.solve();
        // ROS_INFO("Optimization Successful! Score: %f", -sol.value(opti.f()));

        size_t i = 0;
        while (i != N - 1) {
            for (size_t j = 0; j < N; ++j) {
                if (static_cast<double>(sol.value(X(i, j))) > 0.5) {
                    auto segment = approx_graph[i][j].path;
                    if (i > j) {
                        std::reverse(segment.begin(), segment.end());
                    }
                    final_path.insert(final_path.end(), segment.begin(), segment.end());
                    ROS_INFO("Path Step: %zu -> %zu", i, j);
                    sequence.push_back(j);
                    i = j;
                    break;
                }
            }
        }

    } catch (const std::exception& e) {
        ROS_ERROR("CasADi Optimization Exception: %s", e.what());
    }

    return {final_path, sequence};
}

void
VictimsProblem::build_approx_graph(const std::vector<clipper::PointD>& points, const Roadmap& roadmap) {
    approx_graph.resize( points.size() );

    for (size_t i = 0; i < points.size(); ++i) {
        approx_graph[i].resize( points.size() );
    }

    for (size_t i = 0; i < points.size(); ++i) {
        for (size_t j = i; j < points.size(); ++j) {
            if (i != j) {
                auto [path, cost] = roadmap.dijkstra(points[i], points[j]);
                approx_graph[i][j] = approx_graph[j][i] = {path, cost};
            } else {
                approx_graph[i][j] = {{}, 0};
            }
        }
    }
}

clipper::PathD
VictimsProblem::filter_path(const clipper::PathD& src, const std::vector<clipper::PointD>& key_points) {
    if (src.empty()) return {};
    clipper::PathD ans = {src[0]};
    for (size_t i = 1; i < src.size(); ++i) {
        bool is_key = std::find(key_points.begin(), key_points.end(), src[i]) != key_points.end();
        if (is_key || euclidean_distance(ans.back(), src[i]) > 4.0 / MAX_TRAJECTORY_CURVE) {
            ans.push_back(src[i]);
        }
    }
    return ans;
}