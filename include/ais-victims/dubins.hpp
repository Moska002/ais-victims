#pragma once

#include <iostream>
#include <vector>
#include <cmath>
#include <cassert>
#include <tuple>
#include <numeric>

#include <clipper2/clipper.h>

namespace clipper2 = Clipper2Lib;

constexpr double TWOPI = 2.0 * M_PI;

// ----------------- Utility Functions -----------------
double mod2pi(double theta) {
    while (theta < 0) theta += TWOPI;
    while (theta >= TWOPI) theta -= TWOPI;
    return theta;
}

double rangeSymm(double ang) {
    while (ang <= -M_PI) ang += 2*M_PI;
    while (ang > M_PI) ang -= 2*M_PI;
    return ang;
}

double sinc(double t) {
    if (std::abs(t) < 0.002)
        return 1 - t*t/6.0 * (1 - t*t/20.0);
    return std::sin(t)/t;
}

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

    clipper2::PathD discretize_arc(int n_pts) const {
        clipper2::PathD arc_pts;

        for (int i = 0; i <= n_pts; i++) {
            double s = L * i / n_pts;
            double x, y, th;
            std::tie(x, y, th) = DubinsArc::circline(s, start, k);
            arc_pts.emplace_back(x, y);
        }

        return arc_pts;
    }

    static DubinsPoint circline(double s, DubinsPoint start, double k) {
        double x = std::get<0>(start) + s * sinc(k*s/2.0) * std::cos(std::get<2>(start) + k*s/2.0);
        double y = std::get<1>(start) + s * sinc(k*s/2.0) * std::sin(std::get<2>(start) + k*s/2.0);
        double th = mod2pi(std::get<2>(start) + k*s);
        return {x, y, th};
    }
};

// ----------------- Dubins Curve -----------------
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

        double L() {
            return a1.L + a2.L + a3.L;
        }

        clipper2::PathD dubins_to_path(int pts_per_arc) const {
            clipper2::PathD path;

            auto p1 = a1.discretize_arc(pts_per_arc);
            auto p2 = a2.discretize_arc(pts_per_arc);
            auto p3 = a3.discretize_arc(pts_per_arc);

            // Merge arcs into one path
            path.insert(path.end(), p1.begin(), p1.end());
            path.insert(path.end(), p2.begin(), p2.end());
            path.insert(path.end(), p3.begin(), p3.end());
            
            return path;
        }

};

// ----------------- Scaling Functions -----------------
std::tuple<double, double, double, double> scaleToStandard(double x0, double y0, double th0,
                                                           double xf, double yf, double thf,
                                                           double Kmax) {
    double dx = xf - x0;
    double dy = yf - y0;
    assert(!(dx==0.0 && dy==0.0) && "ERROR: start/goal coincident");
    double phi = std::atan2(dy, dx);
    double lambda_ = std::hypot(dx, dy)/2.0;
    double sc_Kmax = Kmax * lambda_;
    double sc_th0 = mod2pi(th0 - phi);
    double sc_thf = mod2pi(thf - phi);
    return {sc_th0, sc_thf, sc_Kmax, lambda_};
}

std::tuple<double, double, double> scaleFromStandard(double lambda_,
                                                     double sc_s1, double sc_s2, double sc_s3) {
    return {sc_s1 * lambda_, sc_s2 * lambda_, sc_s3 * lambda_};
}

// ----------------- Dubins Primitives -----------------
bool LSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

bool RSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

bool LSR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

bool RSL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

bool RLR(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

bool LRL(double th0, double thf, double Kmax, double &s1, double &s2, double &s3) {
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

DubinsCurve dubins_shortest_path(double x0, double y0, double th0,
                                 double xf, double yf, double thf,
                                 double Kmax) {
    auto [sc_th0, sc_thf, sc_Kmax, lambda_] = scaleToStandard(x0, y0, th0, xf, yf, thf, Kmax);

    using PrimitiveFn = bool(*)(double,double,double,double&,double&,double&);
    std::vector<PrimitiveFn> primitives = {LSL, RSR, LSR, RSL, RLR, LRL};
    std::vector<std::vector<int>> ksigns = {{1,0,1},{-1,0,-1},{1,0,-1},{-1,0,1},{-1,1,-1},{1,-1,1}};

    double bestL = 1e12;
    int bestIdx = -1;
    double s1_best=0, s2_best=0, s3_best=0;

    for (int i=0;i<primitives.size();i++){
        double s1,s2,s3;
        if (primitives[i](sc_th0, sc_thf, sc_Kmax, s1,s2,s3)){
            double Lcur = s1+s2+s3;
            if (Lcur < bestL){
                bestL = Lcur;
                bestIdx = i;
                s1_best = s1; s2_best = s2; s3_best = s3;
            }
        }
    }

    auto [s1, s2, s3] = scaleFromStandard(lambda_, s1_best, s2_best, s3_best);
    double k0 = ksigns[bestIdx][0]*Kmax;
    double k1 = ksigns[bestIdx][1]*Kmax;
    double k2 = ksigns[bestIdx][2]*Kmax;

    return DubinsCurve({x0,y0,th0}, s1, s2, s3, k0, k1, k2);
}