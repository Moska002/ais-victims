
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
    //initial = get_from<geometry_msgs::PoseArray>("/initialposition", nh, TIMEOUT).poses[0];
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

    obstacles = clip_obstacles_to_boundaries(borders, obstacles);

    auto victims_raw = utils::get_from_topic<obstacles_msgs::ObstacleArrayMsg>("/victims", nh, TIMEOUT).obstacles;
    for (const obstacles_msgs::ObstacleMsg& victim : victims_raw) {
        geometry_msgs::Point32 center = victim.polygon.points[0];
        victims.push_back({{center.x, center.y}, victim.radius});
    }

    exit_timeout = utils::get_from_topic<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;

}

clipper::PathsD 
VictimsProblem::clip_obstacles_to_boundaries(
    const clipper::PathD& boundaries, 
    const clipper::PathsD& obstacles
) {
    if (boundaries.empty()) {
        return obstacles;
    }
    
    clipper::PathsD processed_obstacles;
    processed_obstacles.reserve(obstacles.size());
    
    for (size_t i = 0; i < obstacles.size(); ++i) {
        const auto& obstacle = obstacles[i];
        
        // Quick check: if all points are inside, keep as-is
        bool all_inside = true;
        
        for (const auto& pt : obstacle) {
            bool pt_inside = collisions::is_point_inside_polygon(pt, boundaries);
            if (!pt_inside) {
                all_inside = false;
            }
        }
        
        // If completely inside, keep as-is (optimization)
        if (all_inside) {
            processed_obstacles.push_back(obstacle);
        } else {
            // Obstacle intersects boundary - clip it
            ROS_INFO("Obstacle %zu intersects boundary, clipping...", i);
            
            clipper::ClipperD clipper;
            clipper.AddSubject({obstacle});
            clipper.AddClip({boundaries});
            
            clipper::PathsD clipped_result;
            clipper.Execute(
                clipper::ClipType::Intersection, 
                clipper::FillRule::NonZero, 
                clipped_result
            );
            
            // Add all resulting polygons
            for (const auto& clipped_poly : clipped_result) {
                if (clipped_poly.size() >= 3) {  // Valid polygon
                    processed_obstacles.push_back(clipped_poly);
                } else {
                    ROS_WARN("Clipped polygon has only %zu points, skipping", clipped_poly.size());
                }
            }
            
            // Warn if clipping resulted in no polygons
            if (clipped_result.empty()) {
                ROS_WARN("Obstacle %zu clipping resulted in empty polygon", i);
            }
        }
    }
    
    return processed_obstacles;
}


std::pair<clipper::PathD, std::vector<int>>
VictimsProblem::solve_approx_graph(double max_cost) {
    size_t N = approx_graph.size();

    casadi::Opti opti = casadi::Opti();

    // Decision Variables
    casadi::MX X = opti.variable(N, N);
    casadi::MX U = opti.variable(N);

    // X is Binary (Integer 0-1)
    opti.set_domain(X, "integer");
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            opti.subject_to(X(i, j) >= 0);
            opti.subject_to(X(i, j) <= 1);
        }
    }

    // U is Continuous (ordering variables)
    opti.set_domain(U, "real");

    // --- Objective Function ---
    // Maximize reward
    casadi::MX reward = 0;
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            if (j > 0 && j < N-1) {
                reward += victims[j].value * X(i, j);
            }
        }
    }
    opti.minimize(-reward);

    // --- Start and End Constraints ---
    casadi::MX start_outgoing = 0;
    casadi::MX goal_incoming = 0;
    for (size_t i = 0; i < N; ++i) {
        start_outgoing += X(0, i);
        goal_incoming += X(i, N - 1);
        
        // No edges into start, no edges out of goal
        opti.subject_to(X(i, 0) == 0);
        opti.subject_to(X(N - 1, i) == 0);
        
        // No self-loops
        opti.subject_to(X(i, i) == 0);
    }
    opti.subject_to(start_outgoing == 1);
    opti.subject_to(goal_incoming == 1);

    // --- Flow Conservation & Visit ---
    for (size_t k = 1; k < N - 1; ++k) {
        casadi::MX inflow = 0;
        casadi::MX outflow = 0;

        for (size_t i = 0; i < N - 1; ++i)
            inflow += X(i, k);

        for (size_t j = 1; j < N; ++j)
            outflow += X(k, j);

        opti.subject_to(inflow == outflow);  // flow conservation
        opti.subject_to(inflow <= 1);        // optional visit
    }

    // --- Budget Constraint ---
    casadi::MX path_cost = 0;
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            if (approx_graph[i][j].cost > 1e8) { // Handle disconnected edges
                opti.subject_to(X(i, j) == 0);
            } else {
                path_cost += approx_graph[i][j].cost * X(i, j);
            }
        }
    }
    opti.subject_to(path_cost <= max_cost);

    // --- MTZ Subtour Elimination ---
    opti.subject_to(U(0) == 1);
    opti.subject_to(U(N - 1) == N);
    // Bounds: 2 <= U_i <= N for victims
    for (size_t i = 1; i < N - 1; ++i) {
        opti.subject_to(U(i) >= 2);
        opti.subject_to(U(i) <= (double)N);
    }

    // MTZ only for victim-to-victim transitions
    for (size_t i = 1; i < N - 1; ++i) {
        for (size_t j = 1; j < N - 1; ++j) {
            if (i != j) {
                opti.subject_to(U(i) - U(j) + (double)N * X(i, j) <= (double)N - 1);
            }
        }
    }

   // --- Solver Setup ---
    casadi::Dict casadi_opts; 
    casadi::Dict bonmin_opts; 

    // Pass options directly. Bonmin knows these names.
    bonmin_opts["milp_strategy"] = "solve_to_optimality";
    // bonmin_opts["print_level"] = 5; 

    // If you need to silence the inner solver (Ipopt), 
    // use this specific key that Bonmin maps to Ipopt's print_level
    bonmin_opts["nlp_log_level"] = 0; 

    opti.solver("bonmin", casadi_opts, bonmin_opts);
    clipper::PathD final_path;
    std::vector<int> sequence;
    sequence.reserve(N); // Pre-allocate
    sequence.push_back(0); // Start is always 0

    try {
        casadi::OptiSol sol = opti.solve();
        ROS_INFO("Optimization Successful!");

        size_t i = 0;
        while (i != N - 1) {
            for (size_t j = 0; j < N; ++j) {
                if (double(sol.value(X(i, j))) > 0.5) {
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
    clipper::PathD ans = {src[0]};

    for (size_t i = 1; i < src.size(); ++i) {
        if(std::find(key_points.begin(), key_points.end(), src[i]) != key_points.end()) {
            ans.push_back(src[i]);
        } else {
            if(euclidean_distance(ans.back(), src[i]) > 4 / MAX_TRAJECTORY_CURVE ) {
                ans.push_back(src[i]);
            }
        }
    }

    return ans;
}