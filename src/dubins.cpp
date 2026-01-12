
#include <ais-victims/dubins.hpp>
#include <ais-victims/collisions.hpp>

#include <cmath>
#include <optional>

std::tuple<double, double, double, double>
dubins::scaleToStandard(
    DubinsPoint start,
    DubinsPoint finish,
    double Kmax
) {
    double dx = std::get<0>(finish) - std::get<0>(start);
    double dy = std::get<1>(finish) - std::get<1>(start);
    assert(!(dx==0.0 && dy==0.0) && "ERROR: start/goal coincident");
    double phi = std::atan2(dy, dx);
    double lambda_ = std::hypot(dx, dy)/2.0;
    double sc_Kmax = Kmax * lambda_;
    double sc_th0 = mod2pi(std::get<2>(start) - phi);
    double sc_thf = mod2pi(std::get<2>(finish) - phi);
    
    return {sc_th0, sc_thf, sc_Kmax, lambda_};
}

std::tuple<double, double, double>
dubins::scaleFromStandard(
    double lambda_,
    double sc_s1, double sc_s2, double sc_s3
) {
    return {sc_s1 * lambda_, sc_s2 * lambda_, sc_s3 * lambda_};
}

constexpr dubins::PrimitiveFn 
dubins::get_primitive(const dubins::CurveTypes& type) {
    switch (type) {
        case CurveTypes::LSL: return LSL;
        case CurveTypes::RSR: return RSR; 
        case CurveTypes::LSR: return LSR;
        case CurveTypes::RSL: return RSL;
        case CurveTypes::RLR: return RLR;
        case CurveTypes::LRL: return LRL;
    }
    return nullptr;
}

[[nodiscard]] 
constexpr std::tuple<double, double, double>
dubins::get_k_values(const dubins::CurveTypes& type) {
    switch (type) {
        case CurveTypes::LSL: return { 1,  0,  1};
        case CurveTypes::RSR: return {-1,  0, -1}; 
        case CurveTypes::LSR: return { 1,  0, -1};
        case CurveTypes::RSL: return {-1,  0,  1};
        case CurveTypes::RLR: return {-1,  1, -1};
        case CurveTypes::LRL: return { 1, -1,  1};
    }
}

bool
dubins::LSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(thf) - std::cos(th0);
    double S = 2*Kmax + std::sin(th0) - std::sin(thf);
    double temp1 = std::atan2(C,S);
    s1 = invK * mod2pi(temp1 - th0);
    double temp2 = 2 + 4*Kmax*Kmax - 2*std::cos(th0-thf) + 4*Kmax*(std::sin(th0)-std::sin(thf));
    if (temp2 < 0) return false;
    s2 = invK * std::sqrt(temp2);
    s3 = invK * mod2pi(thf - temp1);
    return true;
}

bool
dubins::RSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(th0) - std::cos(thf);
    double S = 2*Kmax - std::sin(th0) + std::sin(thf);
    double temp1 = std::atan2(C,S);
    s1 = invK * mod2pi(th0 - temp1);
    double temp2 = 2 + 4*Kmax*Kmax - 2*std::cos(th0-thf) - 4*Kmax*(std::sin(th0)-std::sin(thf));
    if (temp2 < 0) return false;
    s2 = invK * std::sqrt(temp2);
    s3 = invK * mod2pi(temp1 - thf);
    return true;
}

bool
dubins::LSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(th0) + std::cos(thf);
    double S = 2*Kmax + std::sin(th0) + std::sin(thf);
    double temp1 = std::atan2(-C, S);
    double temp3 = 4*Kmax*Kmax - 2 + 2*std::cos(th0-thf) + 4*Kmax*(std::sin(th0)+std::sin(thf));
    if (temp3 < 0) return false;
    s2 = invK * std::sqrt(temp3);
    double temp2 = -std::atan2(-2, s2*Kmax);
    s1 = invK * mod2pi(temp1 + temp2 - th0);
    s3 = invK * mod2pi(temp1 + temp2 - thf);
    return true;
}

bool
dubins::RSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(th0) + std::cos(thf);
    double S = 2*Kmax - std::sin(th0) - std::sin(thf);
    double temp1 = std::atan2(C,S);
    double temp3 = 4*Kmax*Kmax - 2 + 2*std::cos(th0-thf) - 4*Kmax*(std::sin(th0)+std::sin(thf));
    if (temp3 < 0) return false;
    s2 = invK * std::sqrt(temp3);
    double temp2 = std::atan2(2, s2*Kmax);
    s1 = invK * mod2pi(th0 - temp1 + temp2);
    s3 = invK * mod2pi(thf - temp1 + temp2);
    return true;
}

bool
dubins::RLR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(th0) - std::cos(thf);
    double S = 2*Kmax - std::sin(th0) + std::sin(thf);
    double temp1 = std::atan2(C,S);
    double temp2 = 0.125*(6 - 4*Kmax*Kmax + 2*std::cos(th0-thf) + 4*Kmax*(std::sin(th0)-std::sin(thf)));
    if (std::abs(temp2) > 1) return false;
    s2 = invK * mod2pi(2*M_PI - std::acos(temp2));
    s1 = invK * mod2pi(th0 - temp1 + 0.5*s2*Kmax);
    s3 = invK * mod2pi(th0 - thf + Kmax*(s2 - s1));
    return true;
}

bool 
dubins::LRL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
    double invK = 1.0 / Kmax;
    double C = std::cos(thf) - std::cos(th0);
    double S = 2*Kmax + std::sin(th0) - std::sin(thf);
    double temp1 = std::atan2(C,S);
    double temp2 = 0.125*(6 - 4*Kmax*Kmax + 2*std::cos(th0-thf) - 4*Kmax*(std::sin(th0)-std::sin(thf)));
    if (std::abs(temp2) > 1) return false;
    s2 = invK * mod2pi(2*M_PI - std::acos(temp2));
    s1 = invK * mod2pi(temp1 - th0 + 0.5*s2*Kmax);
    s3 = invK * mod2pi(thf - th0 + Kmax*(s2 - s1));
    return true;
}

    
clipper::PathD
dubins::DubinsArc::discretize_arc(int n_pts) const {
    clipper::PathD arc_pts;
    
    for (int i = 0; i <= n_pts; i++) {
        double s = L * i / n_pts;
        double x, y, th;
        std::tie(x, y, th) = DubinsArc::circline(s, start, k);
        arc_pts.emplace_back(x, y);
    }

    return arc_pts;
}

dubins::DubinsPoint
dubins::DubinsArc::circline(double s, dubins::DubinsPoint start, double k) {
    double x = std::get<0>(start) + s * sinc(k*s/2.0) * std::cos(std::get<2>(start) + k*s/2.0);
    double y = std::get<1>(start) + s * sinc(k*s/2.0) * std::sin(std::get<2>(start) + k*s/2.0);
    double th = mod2pi(std::get<2>(start) + k*s);
    return {x, y, th};
}

dubins::RefTuple
dubins::DubinsCurve::dubins_to_ref(double v_max, double dt) const {
    double t1 = a1.L / v_max;
    double t2 = (a1.L + a2.L) / v_max;
    double tf = L() / v_max;

    std::vector<double> x_ref;
    std::vector<double> y_ref;
    std::vector<double> t_ref;
    std::vector<double> v_ref;
    std::vector<double> o_ref;
    
    // Unicycle 
    double x = std::get<0>(a1.start), y = std::get<1>(a1.start), theta = std::get<2>(a1.start);
    double t = .0;
    while (t <= tf + 1e-12) {
        double o_curr = .0;
        if ( t < t1) {
            o_curr = this->a1.k * v_max;
        } else if ( t < t2) {
            o_curr = this->a2.k * v_max;
        } else {
            o_curr = this->a3.k * v_max;
        }

        x += v_max * dt * sinc(o_curr * dt / 2) * std::cos(theta + o_curr * dt / 2);
        y += v_max * dt * sinc(o_curr * dt / 2) * std::sin(theta + o_curr * dt / 2);
        theta += o_curr * dt;
        t += dt;

        x_ref.push_back(x);
        y_ref.push_back(y);
        t_ref.push_back(theta);
        o_ref.push_back(o_curr);
        v_ref.push_back(v_max);   
    }

    return {x_ref, y_ref, t_ref, v_ref, o_ref};
}

clipper::PathD 
dubins::DubinsCurve::dubins_to_path(int pts_per_arc) const {
    clipper::PathD path;
    
    auto p1 = a1.discretize_arc(pts_per_arc);
    auto p2 = a2.discretize_arc(pts_per_arc);
    auto p3 = a3.discretize_arc(pts_per_arc);
    
    // Merge arcs into one path
    path.insert(path.end(), p1.begin(), p1.end());
    path.insert(path.end(), p2.begin(), p2.end());
    path.insert(path.end(), p3.begin(), p3.end());
    
    return path;
}

bool
dubins::is_dubins_touching(const DubinsCurve& curve, const clipper::PathsD& polygons) {
    auto discretized_curve = curve.dubins_to_path(64);
    return collisions::is_path_touching(discretized_curve, polygons);
}

std::optional<dubins::DubinsCurve>
dubins::shortest_path(DubinsPoint start, DubinsPoint finish, double Kmax) {
    return shortest_path_without_intersections(start, finish, Kmax, {}, {});
}

std::optional<dubins::DubinsCurve>
dubins::shortest_path_without_intersections(
    DubinsPoint start, DubinsPoint finish, double Kmax, 
    const clipper::PathD& boundaries, const clipper::PathsD& obstacles
) {
    auto [sc_th0, sc_thf, sc_Kmax, lambda_] = scaleToStandard(start, finish, Kmax);

    std::optional<DubinsCurve> best_c = std::nullopt;

    double bestL = 1e12;
    double currL;
    double s1, s2, s3;

    for (const auto& type : all_curve_types){

        if (get_primitive(type)(sc_th0, sc_thf, sc_Kmax, s1, s2, s3)){
            currL = s1 + s2 + s3;

            if (currL < bestL){
                auto [s1_scal, s2_scal, s3_scal] = scaleFromStandard(lambda_, s1, s2, s3);
                auto [k0, k1, k2] = get_k_values(type);
                
                k0 *= Kmax; k1 *= Kmax; k2 *= Kmax;
                DubinsCurve current_c{start, s1_scal, s2_scal, s3_scal, k0, k1, k2};

                if (collisions::is_path_viable(current_c.dubins_to_path(64), boundaries, obstacles)) {
                    bestL = currL;
                    best_c = current_c;
                }
            }
        }

    }

    return best_c;
}

std::optional<std::vector<dubins::DubinsCurve>>
dubins::multipoint_path(
    DubinsPoint start, DubinsPoint finish, const std::vector<clipper::PointD>& midpoints,
    double Kmax, int refine_iterations, int angle_subdivision
) {
    return multipoint_path_without_intersections(
        start, finish, midpoints,
        Kmax, {}, {}, 
        refine_iterations, angle_subdivision
    );
}

std::optional<std::vector<dubins::DubinsCurve>>
dubins::multipoint_path_without_intersections(
    DubinsPoint start, DubinsPoint finish, const std::vector<clipper::PointD>& midpoints,
    double Kmax, const clipper::PathD& boundaries, const clipper::PathsD& obstacles,
    int refine_iterations, int angle_subdivision
) {
    const double dtheta = TWOPI / angle_subdivision;

    // Point list
    std::vector<DubinsPoint> base;
    base.push_back(start);
    for (auto& p : midpoints)
        base.emplace_back(p.x, p.y, 0.0);
    base.push_back(finish);

    const int N = base.size();

    // Structure to store DP cell info
    struct DPCell {
        double cost = std::numeric_limits<double>::max();
        int parent_idx = -1;
        std::optional<dubins::DubinsCurve> curve;  // Curve from parent to this cell
    };

    /* ----------------------------------------------------
       Helper: solve_dp_inner - returns best path curves
    ---------------------------------------------------- */
    auto solve_dp_inner = [&](const std::vector<std::vector<double>>& headings) 
        -> std::pair<double, std::vector<dubins::DubinsCurve>> {
        
        // Initialize DP table
        std::vector<std::vector<DPCell>> dp(N);

        for (int i = 0; i < N; ++i) {
            dp[i].resize(headings[i].size());
        }

        dp[0][0].cost = 0.0;

        // Forward DP pass
        for (int i = 1; i < N; ++i) {
            for (size_t j = 0; j < headings[i].size(); ++j) {
                DubinsPoint to{
                    std::get<0>(base[i]),
                    std::get<1>(base[i]),
                    headings[i][j]
                };

                for (size_t k = 0; k < headings[i - 1].size(); ++k) {
                    if (dp[i - 1][k].cost == std::numeric_limits<double>::max())
                        continue;

                    DubinsPoint from{
                        std::get<0>(base[i - 1]),
                        std::get<1>(base[i - 1]),
                        headings[i - 1][k]
                    };

                    auto curve = shortest_path_without_intersections(
                        from, to, Kmax, boundaries, obstacles
                    );

                    if (curve.has_value()) {
                        double cost = dp[i - 1][k].cost + (*curve).L();
                        
                        if (cost < dp[i][j].cost) {
                            dp[i][j].cost = cost;
                            dp[i][j].parent_idx = k;
                            dp[i][j].curve = curve;  // Store the curve
                        }
                    }
                }
            }
        }

        // Find best final angle
        int best_idx = 0;
        double best_cost = dp[N - 1][0].cost;

        if (best_cost == std::numeric_limits<double>::max())
            return {best_cost, {}};

        // Backtrack and extract curves along the optimal path
        std::vector<dubins::DubinsCurve> path_curves;
        path_curves.reserve(N - 1);
        
        int curr_idx = best_idx;
        for (int i = N - 1; i > 0; --i) {
            if (dp[i][curr_idx].curve.has_value()) {
                path_curves.push_back(*dp[i][curr_idx].curve);
            } else {
                return {std::numeric_limits<double>::max(), {}};  // Should not happen
            }
            curr_idx = dp[i][curr_idx].parent_idx;
        }

        // Reverse since we backtracked
        std::reverse(path_curves.begin(), path_curves.end());

        return {best_cost, path_curves};
    };

    /* ----------------------------------------------------
       Initial solve with full angle range
    ---------------------------------------------------- */
    std::vector<std::vector<double>> headings(N);

    headings[0] = { std::get<2>(start) };
    headings[N - 1] = { std::get<2>(finish) };

    for (int i = 1; i < N - 1; ++i) {
        for (int k = 0; k < angle_subdivision; ++k)
            headings[i].push_back(k * dtheta);
    }

    auto [opt_len, best_curves] = solve_dp_inner(headings);
    
    if (best_curves.empty())
        return {};

    /* ----------------------------------------------------
       Refinement rounds
    ---------------------------------------------------- */
    for (int r = 0; r < refine_iterations; ++r) {
        // Extract current best angles from the curves
        std::vector<double> opt_angles(N);
        opt_angles[0] = std::get<2>(start);
        opt_angles[N - 1] = std::get<2>(finish);
        
        for (int i = 0; i < N - 1; ++i) {
            opt_angles[i] = std::get<2>(best_curves[i].a1.start);
            opt_angles[i + 1] = std::get<2>(best_curves[i].a3.finish);
        }

        // Reset headings and resample around optimal angles
        headings.assign(N, std::vector<double>());
        
        headings[0] = { std::get<2>(start) };
        headings[N - 1] = { std::get<2>(finish) };

        // Sample around each optimal angle with range π
        for (int i = 1; i < N - 1; ++i) {
            double center = opt_angles[i];
            double range = M_PI;
            
            for (int k = 0; k < angle_subdivision; ++k) {
                double angle = center - range/2.0 + k * range / angle_subdivision;
                angle = std::fmod(angle + 2.0 * M_PI, 2.0 * M_PI);
                headings[i].push_back(angle);
            }
        }

        // Solve DP with refined angles
        auto [new_len, new_curves] = solve_dp_inner(headings);
        
        if (new_curves.empty())
            break;

        // Update if improved
        if (new_len < opt_len) {
            opt_len = new_len;
            best_curves = std::move(new_curves);
        } else {
            // No improvement, stop refining
            break;
        }
    }

    return best_curves;
}