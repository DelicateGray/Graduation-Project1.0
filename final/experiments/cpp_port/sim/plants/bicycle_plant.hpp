#pragma once

#include "plant_interface.hpp"

namespace rp_sim {

/* 纯 C++ 动力学回退车模（对齐 cbf_mpc_model 的 4 轮力矩 + 线性侧偏动力学，附着受 mu 限幅）。 */
class BicyclePlant : public IPlant {
public:
    const char *name() const override { return "bicycle"; }
    double dt() const override { return 0.001; }

    bool init(double x0, double y0, double v0_ms, double mu, double stop_time,
              const std::string &work_dir, std::string &err) override;

    bool step(double t_next, const rp_ctrl_output &ctrl,
              rp_ego_state &ego_out, std::string &err) override;

    void close(double t_end) override { (void)t_end; }

private:
    void rhs(const double s[6], double delta_rad, const double T[4], double ds[6]) const;

    double t_ = 0.0;
    double mu_ = 0.85;
    double state_[6]{}; /* X, Y, yaw, vx, vy, r */
};

} // namespace rp_sim
