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
    obstacles_roadmap = clipper::InflatePaths(obstacles_list, 1.5 *  ROBOT_OFFSET, 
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
    // Inizializza come problema conico (lineare)
    casadi::Opti opti("conic");
    
    casadi::MX X = opti.variable(N, N);
    casadi::MX U = opti.variable(N); 

    opti.set_domain(X, "integer"); 
    opti.set_domain(U, "real");    

    // --- 3. Vincoli ---
    
    // Binari + Pruning (Fondamentale per N=30)
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            opti.subject_to(X(i, j) >= 0);
            opti.subject_to(X(i, j) <= 1);
            
            // Pruning aggressivo: se l'arco supera il budget, rimuovilo
            if (i == j || approx_graph[i][j].cost > max_cost) {
                 opti.subject_to(X(i, j) == 0);
            }
        }
    }

    // Flusso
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

    // MTZ Constraints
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

    opti.subject_to(total_dist <= max_cost);
    // Peso molto alto sul reward per evitare che il solver si "accontenti"
    opti.minimize(-total_reward ); 
    //* 100.0 + total_dist * 1e-4
    // --- 5. Configurazione Solver (CBC ROBUST) ---
    casadi::Dict casadi_opts;
    casadi::Dict cbc_opts;
    
    // CRUCIALE: Evita che CasADi lanci eccezioni se CBC si ferma per timeout/gap
    casadi_opts["error_on_fail"] = false; 
    casadi_opts["print_time"] = true; // Vediamo quanto ci mette

    // Opzioni CBC
    //cbc_opts["seconds"] = 60.0;         // 60 secondi per 30 vittime è il minimo sindacale
    cbc_opts["logLevel"] = 1;           // Abilitiamo il log per vedere se sta lavorando
    cbc_opts["allowableGap"] = 0.05;    // 5% gap
    // cbc_opts["ratioGap"] = 0.05;     
    
    opti.solver("cbc", casadi_opts, cbc_opts);

    // --- 6. Ricostruzione ---
    auto perform_reconstruction = [&](const casadi::DM& X_mat) {
        final_path.clear();
        sequence.clear();
        sequence.push_back(0);
        
        size_t curr = 0;
        std::vector<bool> visited(N, false);
        visited[0] = true;

        for (size_t step = 0; step < N + 2; ++step) {
            if (curr == N - 1) break; 
            bool found_next = false;
            for (size_t next = 0; next < N; ++next) {
                // Soglia leggermente più alta per evitare rumore numerico
                if (double(X_mat(curr, next)) > 0.9) {
                    
                    if (visited[next] && next != N-1) continue;

                    auto segment = approx_graph[curr][next].path;
                    if (segment.empty()) {
                         clipper::PointD p = approx_graph[curr][next].path.empty() ? 
                            clipper::PointD{0,0} : segment[0];
                         final_path.push_back(p);
                    } else {
                        if (curr > next) std::reverse(segment.begin(), segment.end());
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
            if (!found_next) break;
        }
    };

    // --- 7. Esecuzione ---
    try {
        casadi::OptiSol sol = opti.solve();
        
        // Controlliamo lo stato di ritorno direttamente
        std::string status = sol.stats().at("return_status").to_string();
        ROS_INFO("CBC Status: %s", status.c_str());

        // Con "error_on_fail"=false, arriviamo qui anche se non è "Success"
        perform_reconstruction(sol.value(X));

    } catch (const std::exception& e) {
        // Se arriviamo qui, è successo qualcosa di grave (non solo un fail del solver)
        ROS_WARN("Exception non gestita: %s. Tento recupero values...", e.what());
        try {
            // 1. Recupera il percorso
            // Usa opti.debug().value(X) che è più sicuro in caso di crash rispetto a opti.value(X)
            perform_reconstruction(opti.debug().value(X)); 
            
            // 2. VALIDAZIONE (La parte nuova fondamentale)
            double recovered_cost = 0.0;
            if (!sequence.empty()) {
                int prev = sequence[0];
                for (size_t k = 1; k < sequence.size(); ++k) {
                    int curr = sequence[k];
                    recovered_cost += approx_graph[prev][curr].cost;
                    prev = curr;
                }
            }

            // Se il costo sfora il budget (con piccola tolleranza), BUTTA TUTTO
            if (recovered_cost > max_cost + 1.0) { // +1 metro tolleranza
                ROS_ERROR("Soluzione recuperata NON valida: Costo %.2f > Budget %.2f", recovered_cost, max_cost);
                final_path.clear();
                sequence.clear();
            } else if (!sequence.empty() && sequence.back() == (int)N - 1) {
                ROS_INFO("Soluzione recuperata valida (Costo: %.2f)", recovered_cost);
            } else {
                ROS_ERROR("Soluzione recuperata incompleta (non raggiunge il goal).");
                final_path.clear(); sequence.clear();
            }

        } catch (...) {
            ROS_ERROR("Impossibile recuperare soluzione.");
            final_path.clear(); sequence.clear();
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
    ROS_INFO("Approx graph cost: %f.", approx_graph[0][points.size()-1].cost);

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