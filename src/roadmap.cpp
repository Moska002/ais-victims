
#include <ais-victims/roadmap.hpp>
#include <ais-victims/draw.hpp>
#include <ais-victims/dubins.hpp>
#include <ais-victims/prm.hpp>
#include <ais-victims/utils.hpp>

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

    auto victims_raw = utils::get_from_topic<obstacles_msgs::ObstacleArrayMsg>("/victims", nh, TIMEOUT).obstacles;
    for (const obstacles_msgs::ObstacleMsg& victim : victims_raw) {
        geometry_msgs::Point32 center = victim.polygon.points[0];
        victims.push_back({{center.x, center.y}, victim.radius});
    }

    exit_timeout = utils::get_from_topic<std_msgs::Int32>("/victims_timeout", nh, TIMEOUT).data;

}

std::pair<clipper::PathD, std::vector<int>> VictimsProblem::solve_approx_graph(double max_cost) {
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
    

int main(int argc, char* argv[]) {

    ros::init(argc, argv, "roadmap_node");
    ros::NodeHandle nh;

    ROS_INFO("--- START ---");
    VictimsProblem problem;
    PRM roadmap(500, 10, euclidean_distance);
    
    ros::Duration(1.0).sleep();
    if ( argc < 2 ) {
        ROS_ERROR("Missing cost value");
        return 1;
    }
    double max_cost = std::stod(argv[1]);
    problem.initialize(nh);
    
    std::vector<clipper::PointD> key_points = {};
    key_points.push_back(problem.start_gate.position);
    for (const auto& v : problem.victims) {
        key_points.push_back(v.position);
    }
    key_points.push_back(problem.exit_gate.position);

    roadmap.create(problem.borders, problem.obstacles, key_points);
    problem.build_approx_graph(key_points, roadmap);
    auto [final_path, sequence] = problem.solve_approx_graph(max_cost);
    
    cv::Mat problem_img = cv::Mat::zeros(800, 800, CV_8UC3);
    draw::drawVictimsProblem(problem, problem_img);
    cv::imwrite("base.png", problem_img);

    // draw::drawPRM(roadmap, img, cv::Scalar(255, 0, 0),cv::Scalar(255, 0, 0));
    // draw::drawPolyline(final_path, false, img, cv::Scalar(255, 255, 255));
    
    // Remove first, last and all contiguos duplicates
    clipper::PathD cleared_path{};
    for (size_t i = 1; i < final_path.size() - 1; ++i) {
        if (final_path[i-1] != final_path[i]) {
            cleared_path.push_back(final_path[i]);
        }
    }

    auto paths = dubins::multipoint_path(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        cleared_path,
        problem.MAX_TRAJECTORY_CURVE, 10, 4
    );
    // if (paths.has_value())
        // draw::drawDubinsCurves(*paths, img, cv::Scalar(255, 255, 255));

    paths = dubins::multipoint_path_without_intersections(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        cleared_path,
        problem.MAX_TRAJECTORY_CURVE, problem.borders, problem.obstacles, 
        10, 4
    );
    if (paths.has_value()) {
        cv::Mat curve = problem_img.clone();
        draw::drawDubinsCurves(*paths, curve, cv::Scalar(255, 0, 255));
        cv::imwrite("base_curve.png", curve);
    }

    paths = dubins::multipoint_path_without_intersections(
        {problem.start_gate.position.x, problem.start_gate.position.y, problem.start_gate.angle},
        {problem.exit_gate.position.x, problem.exit_gate.position.y, problem.exit_gate.angle}, 
        problem.filter_path(cleared_path, key_points),
        problem.MAX_TRAJECTORY_CURVE, problem.borders, problem.obstacles, 
        10, 4
    );
    if (paths.has_value()) {
        cv::Mat curve = problem_img.clone();
        draw::drawDubinsCurves(*paths, curve, cv::Scalar(255, 0, 255));
        cv::imwrite("filtered_curve.png", curve);
    }
    
    /*
    cv::imwrite("")
    cv::imshow("Field", img); 
    cv::waitKey();
    */
    
    ROS_INFO("%d", problem.exit_timeout);

    ros::spin();
}