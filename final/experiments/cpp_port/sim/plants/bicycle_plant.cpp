#include "bicycle_plant.hpp"

#include <algorithm>
#include <cmath>

namespace rp_sim {

namespace {
constexpr double kMass = 1430.0;
constexpr double kIz = 2059.2;
constexpr double kCf = 144000.0;
constexpr double kCr = 115324.0;
constexpr double kLf = 1.05;
constexpr double kLr = 1.61;
constexpr double kRw = 0.325;
constexpr double kGrav = 9.81;
} // namespace

bool BicyclePlant::init(double x0, double y0, double v0_ms, double mu, double stop_time,
                        const std::string &work_dir, std::string &err) {
    (void)stop_time;
    (void)work_dir;
    (void)err;
    t_ = 0.0;
    mu_ = (mu > 0.05) ? mu : 0.85;
    state_[0] = x0;
    state_[1] = y0;
    state_[2] = 0.0;
    state_[3] = v0_ms;
    state_[4] = 0.0;
    state_[5] = 0.0;
    return true;
}

void BicyclePlant::rhs(const double s[6], double delta_rad, const double T[4], double ds[6]) const {
    const double yaw = s[2];
    const double vx = s[3];
    const double vy = s[4];
    const double r = s[5];
    const double vx_eff = std::max(vx, 0.5) + 0.1;

    const double af = (vy + kLf * r) / vx_eff - delta_rad;
    const double ar = (vy - kLr * r) / vx_eff;
    double fyf = -kCf * af;
    double fyr = -kCr * ar;

    double fx = (T[0] + T[1] + T[2] + T[3]) / kRw;

    /* 附着圆限幅：低 mu 工况反映物理侧偏/制动饱和 */
    const double fz_f = kMass * kGrav * kLr / (kLf + kLr);
    const double fz_r = kMass * kGrav * kLf / (kLf + kLr);
    const double fmax_f = mu_ * fz_f;
    const double fmax_r = mu_ * fz_r;
    const double fx_f = 0.5 * fx, fx_r = 0.5 * fx;
    const double mag_f = std::hypot(fx_f, fyf);
    double fx_f_c = fx_f;
    if (mag_f > fmax_f && mag_f > 1e-6) {
        const double sc = fmax_f / mag_f;
        fx_f_c *= sc;
        fyf *= sc;
    }
    const double mag_r = std::hypot(fx_r, fyr);
    double fx_r_c = fx_r;
    if (mag_r > fmax_r && mag_r > 1e-6) {
        const double sc = fmax_r / mag_r;
        fx_r_c *= sc;
        fyr *= sc;
    }
    const double fx_tot = fx_f_c + fx_r_c;

    const double cs = std::cos(yaw), sn = std::sin(yaw);
    ds[0] = vx * cs - vy * sn;
    ds[1] = vx * sn + vy * cs;
    ds[2] = r;
    ds[3] = (fx_tot - fyf * std::sin(delta_rad) + kMass * vy * r) / kMass;
    ds[4] = (fyr + fyf * std::cos(delta_rad) - kMass * vx * r) / kMass;
    ds[5] = (kLf * fyf - kLr * fyr) / kIz;
}

bool BicyclePlant::step(double t_next, const rp_ctrl_output &ctrl,
                        rp_ego_state &ego_out, std::string &err) {
    if (t_next <= t_) {
        ego_out = {state_[0], state_[1], state_[2], state_[3], state_[4], state_[5]};
        return true;
    }
    const int n = std::max(1, static_cast<int>(std::llround((t_next - t_) / dt())));
    const double h = (t_next - t_) / static_cast<double>(n);
    const double delta_rad = ctrl.u[0];
    const double T[4] = {ctrl.u[1], ctrl.u[2], ctrl.u[3], ctrl.u[4]};

    for (int step_i = 0; step_i < n; ++step_i) {
        double k1[6], k2[6], k3[6], k4[6], tmp[6];
        rhs(state_, delta_rad, T, k1);
        for (int i = 0; i < 6; ++i) tmp[i] = state_[i] + 0.5 * h * k1[i];
        rhs(tmp, delta_rad, T, k2);
        for (int i = 0; i < 6; ++i) tmp[i] = state_[i] + 0.5 * h * k2[i];
        rhs(tmp, delta_rad, T, k3);
        for (int i = 0; i < 6; ++i) tmp[i] = state_[i] + h * k3[i];
        rhs(tmp, delta_rad, T, k4);
        for (int i = 0; i < 6; ++i) {
            state_[i] += (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            if (!std::isfinite(state_[i])) {
                err = "BicyclePlant state diverged (non-finite)";
                return false;
            }
        }
    }
    t_ = t_next;
    ego_out = {state_[0], state_[1], state_[2], state_[3], state_[4], state_[5]};
    return true;
}

} // namespace rp_sim
