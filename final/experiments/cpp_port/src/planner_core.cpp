/* =============================================================================
 * planner_core.cpp — C++ 双域风险映射规划与控制核主入口
 * -----------------------------------------------------------------------------
 * 职责：
 *   1. 提供冻结的 C ABI 生命周期函数（rp_default_config / rp_create / rp_reset
 *      / rp_step / rp_destroy / rp_get_last_prediction）。
 *   2. 按各自节拍串联 ReferenceLine、Predictor、LongHorizonPlanner 和 MpcController。
 *   3. 无全局可变状态，每个 rp_planner 实例相互独立，支持 C++ 静态直连与
 *      Python ctypes (risk_planner.dll) 调用。
 * ========================================================================== */
#include "risk_planner_api.h"
#include "long_horizon_planner.hpp"
#include "mpc_controller.hpp"
#include "predictor.hpp"
#include "reference_line.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

namespace {

bool is_finite_ego(const rp_ego_state &e) {
    return std::isfinite(e.x) && std::isfinite(e.y) && std::isfinite(e.yaw) &&
           std::isfinite(e.vx) && std::isfinite(e.vy) && std::isfinite(e.r);
}

bool valid_search_config(const rp_config &cfg) {
    const auto &p = cfg.plan;
    const auto &m = cfg.mcts;
    const double stages = p.T / p.stage_T;
    if (!std::isfinite(stages) || stages < 1.0 - 1e-9 || stages > RP_MAX_ACTIONS + 1e-9) return false;
    const int horizon = static_cast<int>(std::round(stages));
    if (std::fabs(stages - horizon) > 1e-9 || p.substeps < 1 || p.substeps > 32 ||
        horizon * p.substeps + 1 != p.N || !std::isfinite(p.dt) ||
        std::fabs(p.stage_T / p.dt - p.substeps) > 1e-9) return false;
    if (m.iterations < 0 || !(m.gamma > 0.0 && m.gamma <= 1.0) ||
        !std::isfinite(m.c_uct) || !std::isfinite(m.uct_scale) ||
        !std::isfinite(m.collision) || m.collision > 0.0 ||
        !std::isfinite(m.a_min) || !(m.a_min < 0.0) ||
        !(m.col_s > 0.0) || !(m.col_d > 0.0)) return false;

    // Stage costs are configured as nonnegative magnitudes and switch rewards as penalties.
    auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0.0; };
    if (!std::isfinite(cfg.lane_width) || cfg.lane_width <= 0.0 ||
        !std::isfinite(cfg.road_half_w) || cfg.road_half_w <= 0.0 ||
        !std::isfinite(cfg.veh.width) || cfg.veh.width <= 0.0 ||
        !std::isfinite(cfg.veh.length) || cfg.veh.length <= 0.0) return false;
    if (!nonnegative(m.w_speed) ||
        (m.use_lane && (!nonnegative(m.w_lane) || !std::isfinite(cfg.ref_lane_y))) ||
        (m.use_risk && (!nonnegative(m.w_risk) || !nonnegative(cfg.prisk.q)))) return false;
    if (m.use_comfort) {
        for (double r : m.comfort) if (!std::isfinite(r) || r > 0.0) return false;
    }
    return true;
}

bool valid_config(const rp_config *cfg) {
    if (!cfg || (cfg->abi_version != RP_ABI_VERSION && cfg->abi_version != 100)) return false;
    const auto &g = cfg->prisk.grid;
    if (g.nx < 2 || g.ny < 2 || !(g.x_max > g.x_min) || !(g.y_max > g.y_min)) return false;
    if (!(cfg->prisk.a_base >= 0.0) || !(cfg->prisk.sigma_min > 0.0)) return false;
    if (cfg->abi_version != 100) {
        const auto &risk = cfg->prisk;
        if (!std::isfinite(risk.time_tau) || risk.time_tau < 0.0f) return false;
        if (cfg->mcts.legacy_mean_output != 0 && cfg->mcts.legacy_mean_output != 1) return false;
        if (risk.time_tau > 0.0f &&
            (!std::isfinite(risk.q) || risk.q < 0.0 || !std::isfinite(risk.b) ||
             !std::isfinite(risk.c) || !std::isfinite(risk.sigma_min) ||
             !std::isfinite(risk.a_base))) return false;
    }
    if (cfg->plan.N < 2 || cfg->plan.N > RP_MAX_HORIZON) return false;
    if (!(cfg->plan.dt > 0.0) || !(cfg->plan.period > 0.0) || !(cfg->plan.stage_T > 0.0)) return false;
    const auto grid = rp_core::MpcController::time_grid();
    if (cfg->mpc.N != grid.N || !(std::abs(cfg->mpc.Ts - grid.Ts) < 1e-12)) return false;
    if (cfg->planner_mode == RP_PLANNER_DP &&
        (!std::isfinite(cfg->lane_width) || cfg->lane_width <= 0.0 ||
         !std::isfinite(cfg->veh.length) || cfg->veh.length <= 0.0 ||
         !std::isfinite(cfg->veh.width) || cfg->veh.width <= 0.0)) return false;
    return cfg->planner_mode != RP_PLANNER_MCTS || valid_search_config(*cfg);
}

} // namespace

struct rp_planner {
    rp_config cfg{};
    rp_core::ReferenceLine ref_line;
    rp_core::Predictor predictor;
    rp_core::LongHorizonPlanner planner;
    rp_core::MpcController mpc;

    bool has_plan = false;
    rp_status last_plan_status = RP_ERR_STATE;
    double last_plan_grid_t = -1e30;
    double last_plan_t = 0.0;
    int last_plan_nodes = 0;
    rp_plan_output last_plan{};

    std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> p1{};
    std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2> p2{};
    std::array<double, RP_MAX_AGENTS * 2> p2_cur{};
    double p2_time = -1e30;
    rp_core::PredictionSlotMask p2_valid{};
};

rp_core::PreviewPath rp_core::last_mpc_path(const rp_planner &planner) {
    return planner.mpc.preview_path();
}

rp_status rp_core::configure_conflict_amplitude(rp_planner *p, const ConflictAmplitudeOptions &options) {
    return p ? p->mpc.enable_conflict_amplitude(options) : RP_ERR_ARG;
}

const rp_core::ConflictDiagnostics &rp_core::last_conflict_amplitudes(const rp_planner &p) {
    return p.mpc.conflict_diagnostics();
}

rp_status rp_core::configure_predictive_barrier(rp_planner *p) {
    return p ? p->mpc.enable_predictive_barrier() : RP_ERR_ARG;
}

void rp_core::enable_barrier_activity(rp_planner *p) {
    if (p) p->mpc.enable_activity();
}

const rp_core::BarrierActivity &rp_core::last_barrier_activity(const rp_planner &p) {
    return p.mpc.barrier_activity();
}

rp_status rp_core::configure_front_rotated_kernel(rp_planner *p) {
    return p ? p->mpc.enable_front_rotated_kernel() : RP_ERR_ARG;
}

rp_status rp_core::configure_lane_half(rp_planner *p, double lane_half_m) {
    return p ? p->mpc.set_lane_half(lane_half_m) : RP_ERR_ARG;
}

const rp_core::KernelOrientations &rp_core::last_kernel_orientations(const rp_planner &p) {
    return p.mpc.kernel_orientations();
}

extern "C" {

int rp_abi_version(void) {
    return RP_ABI_VERSION;
}

const char *rp_build_info(void) {
    static const auto info = [] {
        std::array<char, 160> buffer{};
        const auto grid = rp_core::MpcController::time_grid();
        const char *variant = rp_controller_has_road_comfort_band()
            ? "acados CBF-MPC, road comfort band +/-4 m" : "legacy acados CBF-MPC";
        std::snprintf(buffer.data(), buffer.size(), "risk_planner C++17 frozen-edge UCT + %s, Ts=%.12gms, N=%d",
                      variant, 1000.0 * grid.Ts, grid.N);
        return buffer;
    }();
    return info.data();
}

void rp_default_config(rp_config *cfg) {
    if (!cfg) return;
    std::memset(cfg, 0, sizeof(*cfg));
    cfg->abi_version = RP_ABI_VERSION;
    cfg->planner_mode = RP_PLANNER_MCTS;
    cfg->controller_mask = RP_CTRL_TRACKING | RP_CTRL_CBF;
    cfg->prediction_mode = RP_PRED_LSTM;
    cfg->v_des = 60.0 / 3.6;
    cfg->lane_width = 3.5;
    cfg->road_half_w = 5.25;
    cfg->ref_lane_y = 0.0;
    cfg->stop_time = 15.0;
    cfg->seed = 1;

    cfg->plan.T = 3.0;
    cfg->plan.dt = 0.05;
    cfg->plan.N = 61;
    cfg->plan.period = 0.5;
    cfg->plan.stage_T = 0.5;
    cfg->plan.substeps = 10;

    cfg->mpc = rp_core::MpcController::time_grid();

    cfg->mcts.iterations = 300;
    cfg->mcts.c_uct = 2.0;
    cfg->mcts.uct_scale = 1.0;
    cfg->mcts.gamma = 0.6;
    cfg->mcts.w_risk = 400.0;
    cfg->mcts.w_speed = 10.0;
    cfg->mcts.collision = -8000.0;
    cfg->mcts.comfort[0] = -300.0;
    cfg->mcts.comfort[1] = -30.0;
    cfg->mcts.comfort[2] = -250.0;
    cfg->mcts.col_s = 5.0;
    cfg->mcts.col_d = 2.0;
    cfg->mcts.preview = 15.0;
    cfg->mcts.kp = 0.4;
    cfg->mcts.dv_cmd = 5.0;
    cfg->mcts.a_min = -4.0;
    cfg->mcts.a_max = 3.0;
    cfg->mcts.delta_max = 0.5;
    cfg->mcts.v_max = 33.0;
    cfg->mcts.use_risk = 1;
    cfg->mcts.use_comfort = 1;
    cfg->mcts.shaping = 0; /* bezier */
    cfg->mcts.lc_cooldown = 4;
    cfg->mcts.w_lane = 1.0;
    cfg->mcts.use_lane = 1;

    cfg->dp.l_set[0] = -3.5;
    cfg->dp.l_set[1] = 0.0;
    cfg->dp.l_set[2] = 3.5;
    cfg->dp.w_risk = 200.0;
    cfg->dp.w_lat = 0.5;
    cfg->dp.w_change = 15.0;
    cfg->dp.max_step = 4.5;
    cfg->dp.trigger_time = 1.5;
    cfg->dp.Lc_time = 2.1;

    cfg->prisk.q = 5e-4;
    cfg->prisk.b = 0.05;
    cfg->prisk.c = 0.5;
    cfg->prisk.a_base = 0.10;
    cfg->prisk.sigma_min = 0.5;
    cfg->prisk.normalize_max = 0;
    cfg->prisk.time_tau = 0.6f;
    cfg->prisk.grid.x_min = -10.0;
    cfg->prisk.grid.x_max = 120.0;
    cfg->prisk.grid.y_min = -10.0;
    cfg->prisk.grid.y_max = 10.0;
    cfg->prisk.grid.nx = 150;
    cfg->prisk.grid.ny = 60;

    cfg->ctl.q = 2e-3;
    cfg->ctl.b = 0.05;
    cfg->ctl.a_base = 0.05;
    cfg->ctl.sigma0 = 0.5;
    cfg->ctl.sigma_min = 1.5;
    cfg->ctl.w_scale = 0;
    cfg->ctl.gamma_cbf = 0.25;
    cfg->ctl.r_thr = 0.20;
    cfg->ctl.gamma_ell = 1.0 - std::pow(1.0 - 0.4, cfg->mpc.Ts / 0.05);
    cfg->ctl.far = 1e4;

    cfg->veh.lf = 1.05;
    cfg->veh.lr = 1.61;
    cfg->veh.length = 4.69;
    cfg->veh.width = 1.85;
    cfg->veh.wheel_radius = 0.325;

    cfg->noise.type = RP_NOISE_NONE;
    cfg->noise.pos_std = 0.0;
    cfg->noise.vel_std = 0.0;
    cfg->noise.delay = 0.0;
    cfg->noise.hold = 0.0;

    cfg->ref.n = 0;
}

rp_status rp_create(const rp_config *cfg, rp_planner **out) {
    return rp_create_with_mcts_policy(cfg, RP_MCTS_RISK_EXPOSURE, out);
}

rp_status rp_create_with_mcts_policy(const rp_config *cfg, rp_mcts_policy policy, rp_planner **out) {
    if (!out) return RP_ERR_ARG;
    *out = nullptr;
    if (!valid_config(cfg)) return RP_ERR_ARG;
    if (policy != RP_MCTS_REFERENCE_LANE && policy != RP_MCTS_DISTANCE_LANE) return RP_ERR_ARG;
    if (policy == RP_MCTS_DISTANCE_LANE && cfg->planner_mode != RP_PLANNER_MCTS) return RP_ERR_ARG;

    rp_planner *p = new (std::nothrow) rp_planner();
    if (!p) return RP_ERR_STATE;

    p->cfg = *cfg;
    if (cfg->abi_version == 100) {
        // These values occupied alignment padding in the original layout.
        p->cfg.prisk.time_tau = 0.0f;
        p->cfg.mcts.legacy_mean_output = 1;
    }
    p->ref_line.init(p->cfg.ref);
    p->predictor.init(p->cfg);
    p->planner.init(p->cfg, &p->ref_line);
    if (!p->mpc.init(p->cfg, p->ref_line)) {
        delete p;
        return RP_ERR_SOLVER;
    }
    *out = p;
    return RP_OK;
}

rp_status rp_reset(rp_planner *p) {
    if (!p) return RP_ERR_ARG;
    p->predictor.reset();
    p->planner.reset();
    p->mpc.reset();
    p->has_plan = false;
    p->last_plan_status = RP_ERR_STATE;
    p->last_plan_grid_t = -1e30;
    p->last_plan_t = 0.0;
    p->last_plan_nodes = 0;
    std::memset(&p->last_plan, 0, sizeof(p->last_plan));
    p->p1.fill(0.0);
    p->p2.fill(0.0);
    p->p2_cur.fill(0.0);
    p->p2_time = -1e30;
    p->p2_valid = {};
    return RP_OK;
}

rp_status rp_step(rp_planner *p,
                  const rp_observation *obs,
                  rp_plan_output *plan,
                  rp_ctrl_output *ctrl,
                  rp_diag *diag) {
    if (!p || !obs) return RP_ERR_ARG;
    p->mpc.clear_frame_diagnostics();
    if (!std::isfinite(obs->t) || !is_finite_ego(obs->ego)) return RP_ERR_DIVERGED;
    for (int i = rp_controller_obstacle_slots(); i < RP_MAX_AGENTS; ++i) {
        if (obs->agents[i].valid) return RP_ERR_ARG;
    }

    rp_diag local_diag;
    std::memset(&local_diag, 0, sizeof(local_diag));

    /* 1. P2 使用规划预测采样率，P1 对齐到控制器的 N+1 个节点。 */
    const auto tp0 = std::chrono::steady_clock::now();
    bool pred_refreshed = false;
    p->predictor.step(*obs, p->p1, p->p2, p->p2_cur, p->p2_time, pred_refreshed);
    for (int i = 0; i < RP_PREDICTION_AGENTS; ++i) {
        if (pred_refreshed || !obs->agents[i].valid) p->p2_valid[i] = obs->agents[i].valid != 0;
    }
    const auto tp1 = std::chrono::steady_clock::now();
    local_diag.t_pred_ms = std::chrono::duration<double, std::milli>(tp1 - tp0).count();

    /* 2. 长时域运动规划（每 plan.period = 0.5 s 触发一次） */
    const double period = p->cfg.plan.period;
    const double t_grid = std::floor(obs->t / period + 1e-9) * period;
    const bool due_replan = !p->has_plan || (t_grid > p->last_plan_grid_t + 1e-9) ||
                            (obs->t < p->last_plan_t - 1e-9);
    if (due_replan) {
        double t_risk = 0.0, t_plan = 0.0;
        int nodes = 0;
        p->last_plan_status = p->planner.plan(*obs, p->p2, p->p2_cur, p->p2_time,
                                              p->last_plan, t_risk, t_plan, nodes);
        p->has_plan = p->last_plan_status == RP_OK || rp_plan_is_emergency(p->last_plan_status);
        p->last_plan_grid_t = t_grid;
        p->last_plan_t = obs->t;
        p->last_plan_nodes = nodes;
        local_diag.replanned = 1;
        local_diag.t_risk_ms = t_risk;
        local_diag.t_plan_ms = t_plan;
    } else {
        local_diag.replanned = 0;
    }
    local_diag.plan_nodes = p->last_plan_nodes;

    if (plan) {
        *plan = p->last_plan;
    }
    if (!p->has_plan) {
        if (ctrl) *ctrl = {};
        if (diag) *diag = local_diag;
        return p->last_plan_status;
    }

    /* 3. 短时域风险感知 CBF-MPC（调用间隔由生成的求解器给定）。 */
    rp_status overall = RP_OK;
    if (ctrl) {
        overall = p->mpc.step(*obs, p->last_plan, p->last_plan_t, p->last_plan_status,
                              p->p1, p->p2, p->p2_time, p->p2_valid, *ctrl, local_diag);
    }

    if (diag) {
        *diag = local_diag;
    }
    return overall == RP_OK ? p->last_plan_status : overall;
}

rp_status rp_get_last_plan_status(const rp_planner *p) {
    return p ? p->last_plan_status : RP_ERR_ARG;
}

rp_status rp_get_last_control_state(const rp_planner *p, rp_control_state *state) {
    if (!p || !state) return RP_ERR_ARG;
    *state = p->mpc.control_state();
    return RP_OK;
}

void rp_destroy(rp_planner *p) {
    delete p;
}

rp_status rp_get_last_prediction(const rp_planner *p, double *p1_51x6, double *p2_61x6) {
    return rp_get_last_prediction_slots(p, 3, p1_51x6, p2_61x6);
}

rp_status rp_get_last_prediction_slots(const rp_planner *p, int slots, double *p1, double *p2) {
    if (!p || slots < 1 || slots > RP_PREDICTION_AGENTS) return RP_ERR_ARG;
    const int n1 = std::min(p->cfg.mpc.N + 1, RP_MAX_HORIZON);
    const int n2 = std::min(p->cfg.plan.N, RP_MAX_PRED);
    auto copy_rows = [slots](const double *src, int rows, double *dst) {
        if (!dst) return;
        for (int k = 0; k < rows; ++k)
            std::copy_n(src + 2 * RP_PREDICTION_AGENTS * k, 2 * slots, dst + 2 * slots * k);
    };
    copy_rows(p->p1.data(), n1, p1);
    copy_rows(p->p2.data(), n2, p2);
    return RP_OK;
}

} // extern "C"
