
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
void VictimsProblem::solve_approx_graph() {
    size_t N = approx_graph.size();
    if (N < 2) return; // Need at least start and end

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

    // --- (1) Objective Function ---
    // Maximize score of visited victims (indices 1 to N-2)
    casadi::MX obj = 0;
    for (size_t i = 1; i < N - 1; ++i) {
        casadi::MX was_visited = 0;
        for (size_t j = 1; j < N; ++j) {
            was_visited += X(i, j);
        }
        // Assuming your 'victims' vector aligns: victims[0] is node 1, etc.
        // If victims[i] stores the value for node i:
        obj += victims[i].value * was_visited;
    }
    opti.minimize(-obj);

    // --- (2) Start and End Constraints ---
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

    // --- (3) Flow Conservation & Visit Once ---
    for (size_t k = 1; k < N - 1; ++k) {
        casadi::MX inflow = 0;
        casadi::MX outflow = 0;
        for (size_t i = 0; i < N - 1; ++i) inflow += X(i, k);
        for (size_t j = 1; j < N; ++j) outflow += X(k, j);

        opti.subject_to(inflow == outflow);
        opti.subject_to(inflow <= 1);
    }

    // --- (4) Budget Constraint ---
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
    opti.subject_to(path_cost <= 100000); 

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
    try {
        casadi::OptiSol sol = opti.solve();
        ROS_INFO("Optimization Successful!");

        // Log chosen path for debugging
        for(size_t i=0; i<N; ++i) {
            for(size_t j=0; j<N; ++j) {
                if (double(sol.value(X(i, j))) > 0.5) {
                    ROS_INFO("Edge chosen: %zu -> %zu", i, j);
                }
            }
        }

    } catch (const std::exception& e) {
        ROS_ERROR("CasADi Optimization Exception: %s", e.what());
    }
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

// void 
// VictimsProblem::solve_approx_graph() {
//     size_t N = approx_graph.size();

//     casadi::Opti opti = casadi::Opti();

//     casadi::MX X = opti.variable(N, N);
//     casadi::MX U = opti.variable(N);

//     opti.set_domain(X, "integer");
//     opti.set_domain(U, "real");

//     // Binary constraint
//     for (size_t i = 0; i < N; ++i) {
//         for (size_t j = 0; j < N; ++j) {
//             opti.subject_to(X(i, j) >= 0);
//             opti.subject_to(X(i, j) <= 1);
//         }
//     }

//     // Cost Function
//     casadi::MX obj = 0;
//     for (size_t i = 1; i < N - 1; ++i) {
//         for (size_t j = 0; j < N; ++j) {
//             obj += victims[i].value * X(i, j);
//         }
//     }
//     opti.minimize(-obj);

//     // Constrain 1: Start from node 0, end in node (N - 1)
//     casadi::MX start_incoming = 0, start_outgoing = 0;
//     casadi::MX goal_incoming  = 0,  goal_outgoing  = 0;
//     for (int i = 0; i < N; ++i) {
//         start_incoming += X(i, 0);
//         start_outgoing += X(0, i);

//         goal_incoming  += X(N - 1, i);
//         goal_outgoing  += X(i, N - 1);
//     }
//     opti.subject_to({start_incoming == 0, start_outgoing == 1});
//     opti.subject_to({goal_incoming  == 1, goal_outgoing  == 0});

//     // Constrain 1bis: Self-loops
//     for (size_t i = 0; i < N; ++i) {
//         opti.subject_to(X(i, i) == 0);
//     }

//     // Constrain 2: Visit at least once, path connected
//     for (size_t k = 1; k < N - 1; ++k) {
//         casadi::MX sum_ik = 0;
//         casadi::MX sum_kj = 0;
//         for (size_t i = 0; i < N - 1; ++i) {
//             sum_ik += X(i, k);
//         }
//         for (size_t j = 1; j < N; ++j) {
//             sum_kj += X(k, j);
//         }
//         //CHECK FOR ERROR HERE
//         opti.subject_to(sum_ik == sum_kj);
//         opti.subject_to(sum_kj <= 1);
//     }
    
//     // Constrain 3: Total budget limit
//     casadi::MX path_cost = 0;
//     for (size_t i = 0; i < N; ++i) {
//         for (size_t j = 0; j < N; ++j) {
//             path_cost += approx_graph[i][j].cost * X(i, j);
//         }
//     }
//     opti.subject_to(path_cost <= 100000); //TODO

//     // Constrain 4: Subtour elimination
//     opti.subject_to(U(0) == 1);
//     for (size_t i = 1; i < N; ++i) {
//         opti.subject_to(U(i) >= 2);
//         opti.subject_to(U(i) <= N);
//     }
//     for (size_t i = 0; i < N- 1 ; ++i) { // Victims only: i = 1 to N-2
//         for (size_t j = 1; j < N ; ++j) { // Victims only: j = 1 to N-2
//             if (i != j) {
//                 // Use N = total key nodes count, as in the Vansteenwegen formulation.
//                 opti.subject_to(U(i) - U(j) + N * X(i, j) <= N - 1); 
//             }
//         }
//     }
//     casadi::Dict casadi_opts;
//     casadi::Dict bonmin_opts;

//     bonmin_opts["print_level"] = 5; 
//     // To see the inner Ipopt output as well:
//     bonmin_opts["milp_strategy"] = "B-BB"; 

//     opti.solver("bonmin", casadi_opts, bonmin_opts);
//     try {
//         casadi::OptiSol sol = opti.solve();
//     } catch (const std::exception& e) {
//         ROS_ERROR("CasADi Optimization Exception: %s", e.what());
//         ROS_INFO("Debug Info (Model Dump): %s", opti.advanced().get_str(true).c_str());
//     }

// }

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
        clipper::PointD{problem.gate.position.x, problem.gate.position.y}, 
    };
    
    for (const auto& v : problem.victims) {
        key_points.push_back(v.position);
    }

    roadmap.create(problem.borders, problem.obstacles, key_points);
    problem.build_approx_graph(key_points, roadmap);
    
    cv::Mat img = cv::Mat::zeros(800, 800, CV_8UC3);
    
    draw::drawPolylines(problem.obstacles, true, img, cv::Scalar(0, 255, 0));
    draw::drawPolyline(problem.borders, true, img, cv::Scalar(255, 255, 255));
    
    const auto& map = problem.approx_graph;
    for (size_t i = 0; i < key_points.size(); ++i) {
        for (size_t j = i; j < key_points.size(); ++j) {
            if (i != j) {
                draw::drawPolyline(map[i][j].path, false, img, cv::Scalar(0, 255, 255));
            } 
        }
    }
    
    for (const auto& victim : problem.victims) {
        draw::drawCircle(
            victim.position, 0.25,
            img, cv::Scalar(0, 0, 255)
        );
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
    
    cv::imshow("Field", img);
    problem.solve_approx_graph();
    cv::waitKey();
    
    ROS_INFO("%d", problem.exit_timeout);

    ros::spin();
}