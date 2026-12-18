#include "risk_planner_api.h"
#include "mpc_preview.hpp"
#include "reference_line.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>

namespace {
using Commands = std::array<double, 3>;

bool check(bool condition, const char *label) {
    if (!condition) std::fprintf(stderr, "Road comfort band: %s\n", label);
    return condition;
}

// Track an intentionally offset lane. Its desired centre may itself be in the
// soft region. The actual road centre is set only by cfg.ref.
bool run(double offset, bool curved, double translation_y, Commands &commands) {
    rp_config cfg{};
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_LANE;
    cfg.prediction_mode = RP_PRED_CV;
    cfg.v_des = 10.0;
    cfg.ref_lane_y = offset;
    cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_CBF | RP_CTRL_RISK_COST;
    cfg.ctl.w_scale = 73; // An archived configuration can request the retired obstacle objective.
    if (curved) {
        cfg.ref.n = 241;
        constexpr double radius = 120.0;
        for (int i = 0; i < cfg.ref.n; ++i) {
            const double angle = .005 * i;
            cfg.ref.x[i] = radius * std::sin(angle);
            cfg.ref.y[i] = translation_y + radius * (1.0 - std::cos(angle));
        }
    }
    rp_core::ReferenceLine ref;
    ref.init(cfg.ref);
    rp_observation initial{};
    double curvature;
    ref.sd2xy(32.0, offset, initial.ego.x, initial.ego.y, initial.ego.yaw, curvature);
    initial.ego.vx = cfg.v_des;
    initial.ego.r = cfg.v_des * curvature / (1.0 - offset * curvature);

    rp_planner *handle = nullptr;
    if (!check(rp_create(&cfg, &handle) == RP_OK, "create")) return false;
    std::unique_ptr<rp_planner, decltype(&rp_destroy)> owner(handle, rp_destroy);
    rp_observation obs = initial;
    for (size_t i = 0; i < commands.size(); ++i) {
        if (i == 2) {
            if (!check(rp_reset(handle) == RP_OK, "reset")) return false;
            obs = initial;
        }
        rp_diag diag{};
        rp_ctrl_output ctrl{};
        if (!check(rp_step(handle, &obs, nullptr, &ctrl, &diag) == RP_OK &&
                   diag.solver_status == 0, "solve from a fixed measured position")) return false;
        if (!check(diag.ctl_p0[12] == 0.0 && diag.slack < 1e-6,
                   "raw obstacle cost stays disabled, road residual is separate from CBF slack")) return false;
        const auto preview = rp_core::last_mpc_path(*handle);
        if (!check(preview.size() == static_cast<size_t>(cfg.mpc.N + 1), "terminal preview")) return false;
        double station, terminal_d;
        ref.xy2sd(preview.back()[0], preview.back()[1], station, terminal_d);
        if (!curved && std::abs(offset) > RP_ROAD_COMFORT_HALF_WIDTH_M &&
            !check(std::abs(terminal_d) < std::abs(offset) - .02, "preview returns toward soft band")) return false;
        commands[i] = ctrl.u[0];
        obs.t += cfg.mpc.Ts;
        obs.ego = {ctrl.x_next[0], ctrl.x_next[1], ctrl.x_next[2],
                   ctrl.x_next[3], ctrl.x_next[4], ctrl.x_next[5]};
    }
    return check(std::abs(commands[0] - commands[2]) < 1e-7, "reset reproduces the cold command");
}
}

int main() {
    rp_config cfg{};
    rp_default_config(&cfg);
    if (!check(cfg.controller_mask == (RP_CTRL_TRACKING | RP_CTRL_CBF) && cfg.ctl.w_scale == 0,
               "default mask and inactive raw-risk weight")) return 1;
    if (!rp_controller_has_road_comfort_band()) return 0; // Historical generated capsule.
    Commands inside{}, left{}, right{}, curve{}, translated{};
    if (!run(3.8, false, 0.0, inside) || !run(4.18, false, 0.0, left) ||
        !run(-4.18, false, 0.0, right) || !run(4.08, true, 0.0, curve) ||
        !run(4.08, true, 20.0, translated)) return 1;
    bool ok = check(std::abs(inside[0]) < 1e-5, "offset reference inside band is force free");
    ok &= check(left[0] < -1e-4 && right[0] > 1e-4 && std::abs(left[0] + right[0]) < 1e-6,
                "symmetric offsets request opposite inward steer");
    for (size_t i = 0; i < curve.size(); ++i)
        ok &= check(std::abs(curve[i] - translated[i]) < 1e-6,
                    "curved road can be translated in world y at cold and warm start");
    return ok ? 0 : 1;
}
