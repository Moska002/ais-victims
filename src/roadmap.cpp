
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

#include <casadi/casadi.hpp>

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
        victims.push_back({{center.x, center.y}, victim.radius});
    }

    exit_timeout = get_from<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;

}
std::pair<clipper::PathD, std::vector<int>> VictimsProblem::solve_approx_graph() {
    size_t N = approx_graph.size();
    // if (N < 2) return; // Need at least start and end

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

    // --- (1) Path Cost Calculation (Moved up for TSP Objective) ---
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

    // --- (2) Objective Function ---
    // Minimize total path cost (TSP)
    opti.minimize(path_cost);

    // --- (3) Start and End Constraints ---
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

    // --- (4) Flow Conservation & Visit Once ---
    for (size_t k = 1; k < N - 1; ++k) {
        casadi::MX inflow = 0;
        casadi::MX outflow = 0;
        for (size_t i = 0; i < N - 1; ++i) inflow += X(i, k);
        for (size_t j = 1; j < N; ++j) outflow += X(k, j);

        opti.subject_to(inflow == outflow);
        opti.subject_to(inflow == 1); // Must visit (TSP)
    }

    // --- (5) Budget Constraint ---
    // REMOVED for TSP
    // opti.subject_to(path_cost <= 69.0); // Example budget - REMOVED for TSP

    // --- (5) MTZ Subtour Elimination ---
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

   // --- (6) Solver Setup ---
    casadi::Dict casadi_opts; 
    casadi::Dict bonmin_opts; 

    // Pass options directly. Bonmin knows these names.
    bonmin_opts["milp_strategy"] = "solve_to_optimality";
    bonmin_opts["print_level"] = 5; 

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

    // Log chosen path for debugging
    //    for(size_t i=0; i<N; ++i) {
    //        for(size_t j=0; j<N; ++j) {
    //            if (double(sol.value(X(i, j))) > 0.5) {
    //                ROS_INFO("Edge chosen: %zu -> %zu", i, j);
    //            }
    //        }
    //    }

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
VictimsProblem::build_approx_graph(const std::vector<clipper::PointD>& points, const PRM& roadmap) {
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

int main(int argc, char* argv[]) {

    ros::init(argc, argv, "roadmap_node");
    ros::NodeHandle nh;
    ROS_INFO("--- START ---");
    VictimsProblem problem;
    PRM roadmap(500,10, euclidean_distance);
    
    ros::Duration(1.0).sleep();

    problem.initialize(nh);
    
    std::vector<clipper::PointD> key_points = {
        clipper::PointD{0, 0},
    };
    
    for (const auto& v : problem.victims) {
        key_points.push_back(v.position);
    }

    key_points.push_back(clipper::PointD{problem.gate.position.x, problem.gate.position.y});

    roadmap.create(problem.borders, problem.obstacles, key_points);
    problem.build_approx_graph(key_points, roadmap);
    
    cv::Mat img = cv::Mat::zeros(800, 800, CV_8UC3);
    
    draw::drawPolylines(problem.obstacles, true, img, cv::Scalar(0, 255, 0));
    draw::drawPolyline(problem.borders, true, img, cv::Scalar(255, 255, 255));
    

    
    int v_idx = 1;
    for (const auto& victim : problem.victims) {
        draw::drawCircle(
            victim.position, 0.25,
            img, cv::Scalar(0, 0, 255)
        );
        int cx = img.cols / 2;
        int cy = img.rows / 2;
        int x = int(cx + victim.position.x * draw::SCALE);
        int y = int(cy - victim.position.y * draw::SCALE);
        
        cv::putText(
            img, std::to_string(v_idx), 
            cv::Point(x, y), 
            cv::FONT_HERSHEY_SIMPLEX, 1.0, 
            cv::Scalar(255, 0, 0), 2
        );
        v_idx++;
    }
    
    // draw::drawPRM(roadmap, img, cv::Scalar(255, 0, 0), cv::Scalar(255, 0, 0));
    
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
    // draw::drawPolyline(dubins.dubins_to_path(64), false, img, cv::Scalar(255, 0, 0));
    
    dubins::DubinsCurve d_obs = dubins::dubins_shortest_path_without_intersections(
        {0, 0, 0}, 
        {problem.gate.position.x, problem.gate.position.y, gate_y},
        problem.MAX_TRAJECTORY_CURVE,
        problem.borders, problem.obstacles
    );
    //draw::drawPolyline(d_obs.dubins_to_path(64), false, img, cv::Scalar(255, 0, 255));
    
    // draw::drawCircle({0, 0}, 4 / problem.MAX_TRAJECTORY_CURVE, img, cv::Scalar(255, 255, 255));
    auto [final_path, sequence] = problem.solve_approx_graph();
    draw::drawPolyline(final_path, false, img, cv::Scalar(255, 255, 255));

    // Draw arrival arrows
    if (sequence.size() > 1) {
        for (size_t k = 1; k < sequence.size(); ++k) {
            int prev_idx = sequence[k-1];
            int curr_idx = sequence[k];
            
            // Reconstruct the segment effectively (or check if it's empty)
            // We just need the direction from the last few points of the path between prev and curr.
            // approx_graph[prev][curr] holds the path.
            auto segment = problem.approx_graph[prev_idx][curr_idx].path;
            if (segment.empty()) continue; // Should not happen if connected

            if (prev_idx > curr_idx) {
                std::reverse(segment.begin(), segment.end());
            }

            // Get last few points to determine arrival angle
            if (segment.size() >= 2) {
                auto p_end = segment.back(); 
                auto p_before = segment[segment.size() - 2];
                double angle = std::atan2(p_end.y - p_before.y, p_end.x - p_before.x);
                
                // We want the arrow TIP to be at p_end (which is key_points[curr_idx])
                // draw::drawArrow draws FROM origin with length.
                // So origin should be p_end - length * vector
                double arrow_len = 1.0;
                clipper::PointD origin = {
                    p_end.x - arrow_len * cos(angle),
                    p_end.y - arrow_len * sin(angle)
                };

                draw::drawArrow(origin, angle, arrow_len, img, cv::Scalar(0, 255, 255));
            }
        }
    }

    /* Old path arrows
    if (final_path.size() > 1) {
        for (size_t i = 0; i < final_path.size() - 1; i += 40) {
            // ...
        }
    }
    */

    cv::imshow("Field", img);
    
    cv::waitKey();
    
    ROS_INFO("%d", problem.exit_timeout);

    ros::spin();
}