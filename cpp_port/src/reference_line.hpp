#pragma once

#include "risk_planner_api.h"
#include <vector>

namespace rp_core {

/* 参考线查询表（对齐 exp_setup.m + ref_xy2sd.m + ref_sd2xy.m）。 */
class ReferenceLine {
public:
    void init(const rp_refline &ref);

    /* 世界坐标 -> Frenet (s, d) */
    void xy2sd(double x, double y, double &s, double &d) const;

    // Keep longitudinal separation outside the sampled line by extending its end tangents.
    void xy2sd_extended(double x, double y, double &s, double &d, double &heading) const;

    /* Frenet (s, d) -> 世界坐标 (x, y, heading, kappa) */
    void sd2xy(double s, double d, double &x, double &y, double &fai, double &kap) const;

    bool is_straight_x() const { return straight_x_; }

private:
    bool straight_x_ = true;
    bool straight_general_ = false;
    double tx_ = 1.0, ty_ = 0.0;
    double ds_ = 0.1;
    double total_s_ = 3000.0;
    std::vector<double> x_;
    std::vector<double> y_;
    std::vector<double> s_;
    std::vector<double> fai_;
    std::vector<double> kap_;
};

} // namespace rp_core
