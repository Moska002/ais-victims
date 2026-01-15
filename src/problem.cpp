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
VictimsProblem::solve_bruteforce(double max_cost)
{
    size_t N = approx_graph.size();
    size_t num_victims = victims.size();

    double best_score = -1.0;
    double best_cost  = 0.0;
    std::vector<int> best_sequence;

    // Victim indices are [1 .. N-2]
    std::vector<int> victim_indices;
    for (size_t i = 1; i <= num_victims; ++i) {
        victim_indices.push_back(i);
    }

    // Enumerate all subsets of victims
    for (size_t k = 0; k <= num_victims; ++k) {
        std::vector<bool> select(num_victims, false);
        std::fill(select.begin(), select.begin() + k, true);

        do {
            std::vector<int> subset;
            for (size_t i = 0; i < num_victims; ++i) {
                if (select[i]) {
                    subset.push_back(victim_indices[i]);
                }
            }

            // Enumerate all permutations of this subset
            std::sort(subset.begin(), subset.end());
            do {
                double cost = 0.0;
                double score = 0.0;

                int prev = 0; // start

                bool feasible = true;

                for (int v : subset) {
                    cost += approx_graph[prev][v].cost;
                    score += victims[v - 1].value;
                    if (cost > max_cost) {
                        feasible = false;
                        break;
                    }
                    prev = v;
                }

                // Add exit leg
                cost += approx_graph[prev][N - 1].cost;

                if (!feasible || cost > max_cost)
                    continue;

                if (score > best_score) {
                    best_score = score;
                    best_cost = cost;

                    best_sequence.clear();
                    best_sequence.push_back(0);
                    for (int v : subset)
                        best_sequence.push_back(v);
                    best_sequence.push_back(N - 1); // exit
                }

            } while (std::next_permutation(subset.begin(), subset.end()));

        } while (std::prev_permutation(select.begin(), select.end()));
    }

    // --- Reconstruct full geometric path ---
    clipper::PathD final_path;
    int prev = 0;

    for (int idx : best_sequence) {
        auto segment = approx_graph[prev][idx].path;
        if (prev > idx) {
            std::reverse(segment.begin(), segment.end());
        }

        if (final_path.empty()) {
            final_path.insert(final_path.end(), segment.begin(), segment.end());
        } else {
            final_path.insert(final_path.end(), segment.begin() + 1, segment.end());
        }

        prev = idx;
    }

    return {final_path, best_sequence};
}
std::pair<clipper::PathD, std::vector<int>>
VictimsProblem::solve_milp(double max_cost) {
    size_t N = approx_graph.size();
    
    // --- 1. Variabili di Ritorno ---
    clipper::PathD final_path;
    std::vector<int> sequence;

    // --- 2. Setup Modello CasADi ---
    casadi::Opti opti;
    casadi::MX X = opti.variable(N, N);
    casadi::MX U = opti.variable(N); 

    opti.set_domain(X, "integer"); 
    opti.set_domain(U, "real");    

    // --- 3. Vincoli ---
    
    // Vincoli Binari e Pruning Costi
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            opti.subject_to(X(i, j) >= 0);
            opti.subject_to(X(i, j) <= 1);
            
            // Se il costo del singolo arco supera il budget, forzalo a 0 (Pruning)
            if (i == j || approx_graph[i][j].cost > max_cost) {
                 opti.subject_to(X(i, j) == 0);
            }
        }
    }

    // Vincoli Flusso (Start/Goal/Vittime)
    for (size_t i = 0; i < N; ++i) {
        casadi::MX in_degree = 0;
        casadi::MX out_degree = 0;
        for(size_t j=0; j<N; ++j) {
            in_degree += X(j, i);
            out_degree += X(i, j);
        }

        if (i == 0) { // Start
            opti.subject_to(out_degree == 1);
            opti.subject_to(in_degree == 0);
        } else if (i == N - 1) { // Goal
            opti.subject_to(in_degree == 1);
            opti.subject_to(out_degree == 0);
        } else { // Vittime
            opti.subject_to(in_degree <= 1);
            opti.subject_to(in_degree == out_degree);
        }
    }

    // Vincoli MTZ (Prevenzione Sottotour)
    double bigM = (double)N;
    for (size_t i = 1; i < N - 1; ++i) {
        opti.subject_to(U(i) >= 2);
        opti.subject_to(U(i) <= bigM);
    }
    for (size_t i = 1; i < N - 1; ++i) {
        for (size_t j = 1; j < N - 1; ++j) {
            if (i != j) {
                opti.subject_to(U(i) - U(j) + bigM * X(i, j) <= bigM - 1);
            }
        }
    }

    // --- 4. Obiettivo ---
    casadi::MX total_reward = 0;
    casadi::MX total_dist = 0;

    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            total_dist += approx_graph[i][j].cost * X(i, j);
            if (j > 0 && j < N - 1) {
                total_reward += (double)victims[j - 1].value * X(i, j);
            }
        }
    }

    // Vincolo Budget Rigido
    opti.subject_to(total_dist <= max_cost);

    // Minimizzo (Reward negativo + piccolo costo distanza)
    opti.minimize(-total_reward * 10.0 + total_dist * 1e-4); 

    // --- 5. Configurazione Solver (FIXED) ---
    casadi::Dict casadi_opts;
    casadi::Dict bonmin_opts;
    
    // Algoritmo standard Branch-and-Bound
    bonmin_opts["algorithm"] = "B-BB"; 
    
    // Tolleranze e Gap
    bonmin_opts["allowable_gap"] = 0.05; // 5% gap ok
    bonmin_opts["integer_tolerance"] = 1e-4; 
    
    // Logging silenzioso
    bonmin_opts["print_level"] = 0; 
    bonmin_opts["nlp_log_level"] = 0; 

    // TIMEOUT HARD
    double timeout_sec = 10.0;
    bonmin_opts["time_limit"] = timeout_sec; 
    // RIMOSSA la riga "ipopt.max_cpu_time" che causava l'errore

    casadi_opts["print_time"] = false;

    opti.solver("bonmin", casadi_opts, bonmin_opts);

    // --- 6. Funzione Ricostruzione Percorso ---
    auto perform_reconstruction = [&](const casadi::DM& X_mat) {
        final_path.clear();
        sequence.clear();
        sequence.push_back(0);
        
        size_t curr = 0;
        std::vector<bool> visited(N, false);
        visited[0] = true;

        for (size_t step = 0; step < N + 2; ++step) {
            if (curr == N - 1) break; // Arrivati al goal

            bool found_next = false;
            for (size_t next = 0; next < N; ++next) {
                if (double(X_mat(curr, next)) > 0.5) {
                    
                    if (visited[next] && next != N-1) continue; // Evita cicli

                    auto segment = approx_graph[curr][next].path;
                    if (segment.empty()) {
                         // Fallback se segmento vuoto
                         clipper::PointD p = approx_graph[curr][next].path.empty() ? 
                            clipper::PointD{0,0} : segment[0];
                         final_path.push_back(p);
                    } else {
                        // Inverti se necessario
                        if (curr > next) std::reverse(segment.begin(), segment.end());
                        
                        // Appendi punti
                        if (final_path.empty()) final_path.insert(final_path.end(), segment.begin(), segment.end());
                        else final_path.insert(final_path.end(), segment.begin() + 1, segment.end());
                    }

                    visited[next] = true;
                    sequence.push_back(next);
                    curr = next;
                    found_next = true;
                    break;
                }
            }
            if (!found_next) break; // Percorso interrotto
        }
    };

    // --- 7. Esecuzione ---
    try {
        casadi::OptiSol sol = opti.solve();
        // SUCCESSO: Soluzione ottima trovata
        perform_reconstruction(sol.value(X));

    } catch (const std::exception& e) {
        std::string err_msg = e.what();
        
        // TIMEOUT: Tenta di recuperare la "Miglior soluzione trovata finora"
        if (err_msg.find("LIMIT_EXCEEDED") != std::string::npos) {
            ROS_WARN("MILP Timeout (%fs). Recupero soluzione parziale...", timeout_sec);
            try {
                // opti.debug().value(X) contiene l'ultimo intero valido trovato dal B-BB
                perform_reconstruction(opti.debug().value(X));
                
                // Verifica se la soluzione recuperata è valida (arriva alla fine?)
                if (sequence.back() != (int)N - 1) {
                    ROS_ERROR("Soluzione parziale non valida (non raggiunge il goal).");
                    final_path.clear(); sequence.clear();
                }
            } catch (...) {
                ROS_ERROR("Impossibile recuperare dati di debug.");
            }
        } else {
            // ALTRI ERRORI (es. Infeasible)
            ROS_ERROR("MILP Failed: %s", e.what());
        }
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