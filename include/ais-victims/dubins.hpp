#pragma once

#include <iostream>
#include <vector>
#include <cmath>
#include <cassert>
#include <tuple>
#include <numeric>

#include <clipper2/clipper.h>

namespace clipper = Clipper2Lib;

constexpr double TWOPI = 2.0 * M_PI;

// ----------------- Utility Functions -----------------
inline double mod2pi(double theta) {
    while (theta < 0) theta += TWOPI;
    while (theta >= TWOPI) theta -= TWOPI;
    return theta;
}

inline double rangeSymm(double ang) {
    while (ang <= -M_PI) ang += 2*M_PI;
    while (ang > M_PI) ang -= 2*M_PI;
    return ang;
}

inline double sinc(double t) {
    if (std::abs(t) < 0.002)
        return 1 - t*t/6.0 * (1 - t*t/20.0);
    return std::sin(t)/t;
}

namespace dubins {

// X, Y, theta
using DubinsPoint = std::tuple<double, double, double>;

class DubinsArc {
public: 
    DubinsPoint start, finish;
    double k, L;
    
    DubinsArc(DubinsPoint start_, double k_, double L_)
    : start(start_), k(k_), L(L_) {
        finish = circline(L, start, k);
    }
    
    clipper::PathD discretize_arc(int n_pts) const;

    static DubinsPoint circline(double s, DubinsPoint start, double k);
};

// ----------------- Dubins Curve -----------------
using RefTuple = std::tuple<std::vector<double>, std::vector<double>, std::vector<double>, std::vector<double>, std::vector<double>>;

class DubinsCurve {
public:
    DubinsArc a1, a2, a3;
    
    DubinsCurve(
        DubinsPoint start,
        double s1, double s2, double s3,
        double k0, double k1, double k2
    ) : a1(start, k0, s1),
        a2(a1.finish, k1, s2),
        a3(a2.finish, k2, s3) {}

    double L() const {
        return a1.L + a2.L + a3.L;
    }

    RefTuple dubins_to_ref(double v_max, double dt) const;
    clipper::PathD dubins_to_path(int pts_per_arc) const;
};

// ----------------- Scaling Functions -----------------
std::tuple<double, double, double, double> scaleToStandard(
    DubinsPoint start,
    DubinsPoint finish,
    double Kmax
);

std::tuple<double, double, double> scaleFromStandard(
    double lambda_,
    double sc_s1, double sc_s2, double sc_s3
);

// ----------------- Dubins Primitives -----------------
using PrimitiveFn = bool(*)(double,double,double,double&,double&,double&);
bool LSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);
bool RSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);
bool LSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);
bool RSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);
bool RLR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);
bool LRL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3);

enum class CurveTypes {
    LSL, RSR, LSR, RSL, RLR, LRL
};

constexpr CurveTypes all_curve_types[] = {
    CurveTypes::LSL,
    CurveTypes::RSR,
    CurveTypes::LSR,
    CurveTypes::RSL,
    CurveTypes::RLR,
    CurveTypes::LRL
};

[[nodiscard]] 
constexpr PrimitiveFn get_primitive(const CurveTypes& type);

[[nodiscard]] 
constexpr std::tuple<double, double, double> get_k_values(const CurveTypes& type);

bool is_dubins_touching(const DubinsCurve& curve, const clipper::PathsD& polygons);

std::optional<dubins::DubinsCurve>
shortest_path(DubinsPoint start, DubinsPoint finish, double Kmax);

std::optional<dubins::DubinsCurve>
shortest_path_without_intersections(DubinsPoint start, DubinsPoint finish, double Kmax,
    const clipper::PathD& boundaries, const clipper::PathsD& obstacles);

std::optional<std::vector<dubins::DubinsCurve>>
multipoint_path(
    DubinsPoint start, DubinsPoint finish, const std::vector<clipper::PointD>& midpoints,
    double Kmax, int refine_iterations, int angle_subdivision
);

std::optional<std::vector<dubins::DubinsCurve>>
multipoint_path_without_intersections(
    DubinsPoint start, DubinsPoint finish, const std::vector<clipper::PointD>& midpoints,
    double Kmax, const clipper::PathD& boundaries, const clipper::PathsD& obstacles,
    int refine_iterations, int angle_subdivision
);

}