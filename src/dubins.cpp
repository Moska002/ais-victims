
#include <ais-victims/dubins.hpp>
#include <ais-victims/roadmap.hpp>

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
dubins::is_dubins_touching(const DubinsCurve& curve, const clipper::PathsD polygons) {
    clipper::ClipperD helper;
    auto discretized_curve = curve.dubins_to_path(64);

    helper.AddOpenSubject({discretized_curve});
    helper.AddClip(polygons);

    clipper::PathsD solution, open_solution;
    helper.Execute(
        clipper::ClipType::Intersection, clipper::FillRule::NonZero,
        solution, open_solution
    );

    return !open_solution.empty();
}

dubins::DubinsCurve
dubins::dubins_shortest_path(DubinsPoint start, DubinsPoint finish, double Kmax) {
    return dubins_shortest_path_without_intersections(start, finish, Kmax, {});
}

dubins::DubinsCurve 
dubins::dubins_shortest_path_without_intersections(
    DubinsPoint start, DubinsPoint finish, double Kmax, 
    const clipper::PathsD& obstacles
) {
    auto [sc_th0, sc_thf, sc_Kmax, lambda_] = scaleToStandard(start, finish, Kmax);

    std::optional<DubinsCurve> best_c;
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

                if (!is_dubins_touching(current_c, obstacles)) {
                    bestL = currL;
                    best_c = current_c;
                }
            }
        }

    }

    // TODO Empty value
    return *best_c;
}