#include "mpc_controller.hpp"
#include "emergency_brake.hpp"
#include "lead_transport.hpp"
#include "safety_stage.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <vector>

extern "C" {
#include "acados_solver_cbf_mpc_model.h"
#include "acados/ocp_nlp/ocp_nlp_sqp_rti.h"
#include "acados/ocp_qp/ocp_qp_hpipm.h"
#include "acados/ocp_qp/ocp_qp_partial_condensing.h"
#include "cbf_mpc_model_constraints/cbf_mpc_model_constraints.h"
#include "cbf_mpc_model_model/cbf_mpc_model_model.h"
}

namespace {
constexpr int kControllerActors = CBF_MPC_MODEL_NSH - 1;
constexpr int kSettings = 4 * kControllerActors;
constexpr int kRiskConstraints = 3 + kControllerActors;
constexpr int kRoadCorners = CBF_MPC_MODEL_NHN;
constexpr int kYawOffset = kSettings + 4 + (kRoadCorners ? 5 : 0);
constexpr int kLaneHalfOffset = kYawOffset + kControllerActors;
constexpr bool kHasRoadComfortBand = CBF_MPC_MODEL_NYN == CBF_MPC_MODEL_NX + 1;
constexpr bool kHasPreview = CBF_MPC_MODEL_NP == rp_core::kPreviewNP;
constexpr bool kHasLocalRadius = CBF_MPC_MODEL_NP == rp_core::kCutinRadiusNP;
static_assert(!kHasLocalRadius || (kYawOffset == rp_core::kCutinYawOffset &&
              kLaneHalfOffset + 1 == rp_core::kCutinRadiusOffset &&
              kControllerActors == RP_PREDICTION_AGENTS), "Unexpected per-actor radius layout");
constexpr bool kHasKernelYaw = kControllerActors == RP_PREDICTION_AGENTS && kRoadCorners == 4 &&
                               (CBF_MPC_MODEL_NP == kLaneHalfOffset || CBF_MPC_MODEL_NP == kLaneHalfOffset + 1 || kHasLocalRadius || kHasPreview);
constexpr bool kHasLaneHalf = kHasKernelYaw && (CBF_MPC_MODEL_NP == kLaneHalfOffset + 1 || kHasLocalRadius || kHasPreview);
static_assert((kControllerActors == 3 || kControllerActors == RP_PREDICTION_AGENTS) &&
              (kRoadCorners == 0 || kRoadCorners == 4) &&
              (CBF_MPC_MODEL_NP == kYawOffset || kHasKernelYaw) &&
              CBF_MPC_MODEL_NH == kRiskConstraints + kRoadCorners &&
              (CBF_MPC_MODEL_NYN == CBF_MPC_MODEL_NX || (kHasRoadComfortBand && kRoadCorners == 4)),
              "Unsupported acados layout");
}

extern "C" int rp_controller_obstacle_slots(void) { return kControllerActors; }
extern "C" int rp_controller_has_road_comfort_band(void) { return kHasRoadComfortBand; }
extern "C" double rp_controller_road_comfort_weight(void) {
#if CBF_MPC_MODEL_NYN == CBF_MPC_MODEL_NX + 1
    return CBF_MPC_MODEL_ROAD_COMFORT_WEIGHT;
#else
    return 0.0;
#endif
}

namespace rp_core {

rp_mpc_params MpcController::time_grid() {
    static_assert(CBF_MPC_MODEL_N > 0 && CBF_MPC_MODEL_N < RP_MAX_HORIZON && CBF_MPC_MODEL_TS_S > 0.,
                  "Generated MPC time grid exceeds the prediction buffer");
    return {CBF_MPC_MODEL_TS_S, CBF_MPC_MODEL_N};
}

PreviewPath MpcController::preview_path() const {
    PreviewPath path;
    if (!initialized_ || !cap_ || braking_) return path;
    auto *config = cbf_mpc_model_acados_get_nlp_config(cap_);
    auto *dims = cbf_mpc_model_acados_get_nlp_dims(cap_);
    auto *out = cbf_mpc_model_acados_get_nlp_out(cap_);
    path.reserve(CBF_MPC_MODEL_N + 1);
    for (int i = 0; i <= CBF_MPC_MODEL_N; ++i) {
        double state[CBF_MPC_MODEL_NX]{};
        ocp_nlp_out_get(config, dims, out, i, "x", state);
        path.push_back({state[0], state[1]});
    }
    return path;
}

namespace {
constexpr double kPi = 3.14159265358979323846;

// X1 of the last applied solution corresponds to this observation. Align its
// pose to the measurement and extend the final node by one control interval.
bool shifted_mpc_path(ocp_nlp_config *config, ocp_nlp_dims *dims, ocp_nlp_out *out,
                      const rp_ego_state &ego, double ts, double *x, double *y, double *yaw) {
    constexpr int N = CBF_MPC_MODEL_N;
    double state[CBF_MPC_MODEL_NX]{};
    ocp_nlp_out_get(config, dims, out, 1, "x", state);
    const double x1 = state[0], y1 = state[1], angle = ego.yaw - state[2];
    const double cs = std::cos(angle), sn = std::sin(angle);
    for (int k = 0; k <= N; ++k) {
        if (k > 0 && k < N) ocp_nlp_out_get(config, dims, out, k + 1, "x", state);
        if (k == N) {
            const double c = std::cos(state[2]), s = std::sin(state[2]);
            state[0] += ts * (c * state[3] - s * state[4]);
            state[1] += ts * (s * state[3] + c * state[4]);
            state[2] += ts * state[5];
        }
        const double dx = state[0] - x1, dy = state[1] - y1;
        x[k] = ego.x + cs * dx - sn * dy;
        y[k] = ego.y + sn * dx + cs * dy;
        yaw[k] = state[2] + angle;
        if (!std::isfinite(x[k]) || !std::isfinite(y[k]) || !std::isfinite(yaw[k])) return false;
    }
    return true;
}

// NP40 risk-aware MCTS with tracking alone. Keep K2 driving logic separate.
bool use_tracking_qp_settings(const rp_config &cfg) {
    return CBF_MPC_MODEL_NP == 40 && cfg.planner_mode == RP_PLANNER_MCTS &&
           cfg.controller_mask == RP_CTRL_TRACKING && cfg.mcts.use_risk;
}

// A sentinel +/-1e9 is still a finite bound to HPIPM. Mask only the
// intentionally unused sides, never the tyre, road or live barrier rows.
void mask_inactive_barrier_sides(cbf_mpc_model_solver_capsule *cap, bool preview,
                                 bool tracking_only = false) {
    ocp_qp_in *qp = nullptr;
    ocp_nlp_get(cap->nlp_config, cap->nlp_solver, "qp_in", &qp);
    for (int k = 0; k < qp->dim->N; ++k) {
        std::array<double, CBF_MPC_MODEL_NH> lower{}, upper{};
        d_ocp_qp_get_lg_mask(k, qp, lower.data());
        d_ocp_qp_get_ug_mask(k, qp, upper.data());
        if (preview)
            lower[2] = 0.0;  // NP76 uses the individual obstacle rows.
        else {
            // K2 retains its live risk row 2. Tracking has no active barrier.
            const int first_inactive = tracking_only ? 2 : 3;
            std::fill(lower.begin() + first_inactive, lower.begin() + kRiskConstraints, 0.0);
        }
        std::fill(upper.begin() + 2, upper.begin() + kRiskConstraints, 0.0);
        d_ocp_qp_set_lg_mask(k, lower.data(), qp);
        d_ocp_qp_set_ug_mask(k, upper.data(), qp);
    }
}

d_ocp_qp_ipm_arg *ipm_args(cbf_mpc_model_solver_capsule *cap) {
    auto *rti = static_cast<ocp_nlp_sqp_rti_opts *>(cap->nlp_opts);
    auto *qp_opts = rti->nlp_opts->qp_solver_opts->qp_solver_opts;
    return static_cast<ocp_qp_hpipm_opts *>(qp_opts)->hpipm_opts;
}

// The exported SQP-RTI uses partial-condensing HPIPM. Keep the model's
// costs, bounds, KKT tolerances and normal iteration budget in ROBUST mode.
bool configure_preview_qp(cbf_mpc_model_solver_capsule *cap) {
    auto *rti = static_cast<ocp_nlp_sqp_rti_opts *>(cap->nlp_opts);
    auto *qp_opts = rti->nlp_opts->qp_solver_opts;
    auto *arg = ipm_args(cap);
    const auto original = *arg;
    d_ocp_qp_ipm_arg_set_default(ROBUST, arg);
    arg->res_g_max = original.res_g_max;
    arg->res_b_max = original.res_b_max;
    arg->res_d_max = original.res_d_max;
    arg->res_m_max = original.res_m_max;
    arg->iter_max = original.iter_max;
    arg->stat_max = std::max(original.stat_max, kPreviewRetryQpIterations);
    arg->warm_start = original.warm_start;
    // The robust factorization needs a larger workspace; the generated API
    // recreates it, keeping the original number of condensing blocks.
    const int blocks = static_cast<ocp_qp_partial_condensing_opts *>(qp_opts->xcond_opts)->N2;
    if (cbf_mpc_model_acados_update_qp_solver_cond_N(cap, blocks) != 0) return false;
    mask_inactive_barrier_sides(cap, true);
    return true;
}

// Construct a fresh linearization at the measured pose, velocity and actual
// actuators. The original NLP still evaluates its full vehicle dynamics.
bool reset_measured_iterate(cbf_mpc_model_solver_capsule *cap, const double *x0, const double *params) {
    cbf_mpc_model_acados_reset(cap, 1);
    std::array<double, CBF_MPC_MODEL_NX> state;
    std::copy_n(x0, state.size(), state.begin());
    double lower[CBF_MPC_MODEL_NU], upper[CBF_MPC_MODEL_NU];
    ocp_nlp_constraints_model_get(cap->nlp_config, cap->nlp_dims, cap->nlp_in, 0, "lbu", lower);
    ocp_nlp_constraints_model_get(cap->nlp_config, cap->nlp_dims, cap->nlp_in, 0, "ubu", upper);
    double held_rates[CBF_MPC_MODEL_NU]{}, derivative[CBF_MPC_MODEL_NX];
    const double *inputs[] = {state.data(), held_rates, nullptr};
    double *outputs[] = {derivative};
    for (int k = 0; k <= cap->nlp_dims->N; ++k) {
        ocp_nlp_out_set(cap->nlp_config, cap->nlp_dims, cap->nlp_out, k, "x", state.data());
        if (k == cap->nlp_dims->N) break;
        const double dt = cap->nlp_in->Ts[k];
        // Relax the measured actuators toward neutral within their true slew
        // bounds. The vehicle sees that node's command held for one interval.
        double rates[CBF_MPC_MODEL_NU];
        for (int j = 0; j < CBF_MPC_MODEL_NU; ++j) {
            rates[j] = std::max(lower[j], std::min(upper[j], -state[6+j]/dt));
            state[6+j] += dt * rates[j];
        }
        ocp_nlp_out_set(cap->nlp_config, cap->nlp_dims, cap->nlp_out, k, "u", rates);
        // Only the initialization uses these substeps. The optimization still
        // evaluates the original dynamics and active CBF on its own grid.
        const int steps = static_cast<int>(std::ceil(dt / 0.001));
        inputs[2] = params + k * CBF_MPC_MODEL_NP;
        for (int i = 0; i < steps; ++i) {
            if (cbf_mpc_model_expl_ode_fun(inputs, outputs, nullptr, nullptr, nullptr)) return false;
            for (int j = 0; j < 6; ++j) state[j] += dt * derivative[j] / steps;
            if (!std::all_of(state.begin(), state.begin()+6, [](double x) { return std::isfinite(x); }))
                return false;
        }
    }
    return true;
}

struct CompactRisk {
    double value, grad_long, grad_lat;
};

CompactRisk compact_risk(double u, double v, double sl, double radius, double amplitude) {
    if (std::abs(v) >= radius) return {};
    const double lateral = v / radius;
    const double inside = 1.0 - lateral * lateral;
    const double weighted_long = amplitude * std::exp(-0.5 * (u / sl) * (u / sl));
    const double value = weighted_long * inside * inside * inside;
    return {value, -value * u / (sl * sl),
            -6.0 * weighted_long * v * inside * inside / (radius * radius)};
}

double actor_kernel_radius(const double *p, int slot) {
    if (!kHasLaneHalf) return 0.0;
    return p[kLaneHalfOffset] + (kHasLocalRadius ? p[kLaneHalfOffset + 1 + slot] : 0.0);
}

// Count actor/stage pairs on the solved trajectory, excluding the terminal
// node. Close passes can widen a kernel even when the original amplitude wins.
void record_cutin_support(BarrierActivity &d, const double *x, const double *p,
                          const ConflictDiagnostics &base) {
    for (int i = 0; i < kControllerActors; ++i) {
        const double *actor = p + 4*i;
        if (!base[i].valid || base[i].parallel_amplified_nodes > 0) continue;
        const double radius = actor_kernel_radius(p, i);
        const bool widened = radius > p[kLaneHalfOffset] + 1e-12;
        const bool amplified = actor[2] > base[i].amplitude + 1e-12;
        if (!widened && !amplified) continue;
        const double yaw = p[kYawOffset + i];
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double dx = x[0] - actor[0], dy = x[1] - actor[1];
        const double u = c*dx + s*dy, v = -s*dx + c*dy;
        if (widened) {
            if (!d.cutin_widened_nodes || radius > d.cutin_peak_radius_m) d.cutin_peak_radius_m = radius;
            ++d.cutin_widened_nodes;
            if (std::abs(v) < radius) ++d.cutin_widened_supported_nodes;
        }
        if (!amplified) continue;
        if (d.cutin_amplified_nodes == 0 || std::abs(v) < d.cutin_min_abs_lateral)
            d.cutin_min_abs_lateral = std::abs(v);
        ++d.cutin_amplified_nodes;
        if (std::abs(v) >= radius) continue;
        ++d.cutin_supported_nodes;
        const auto term = compact_risk(u, v, 5.0 * actor[3], radius, actor[2]);
        d.cutin_max_kernel_gradient = std::max(d.cutin_max_kernel_gradient,
                                              std::hypot(term.grad_long, term.grad_lat));
    }
}

// Evaluate the unrelaxed nonlinear inequality at the returned iterate, and
// read the matching lower multiplier/slack from the same successful solve.
BarrierActivity read_activity(ocp_nlp_out *solution, bool preview,
                              const rp_observation &obs, const double *params,
                              const ConflictDiagnostics &base, const LeadMotion &motion) {
    BarrierActivity d;
    for (const auto &actor : base) {
        d.cutin_near_nodes += actor.cutin_near_nodes;
        d.cutin_tail_nodes += actor.cutin_tail_nodes;
    }
    const int first = preview ? 3 : 2;
    const int last = preview ? kRiskConstraints : 3;
    for (int k = 0; k < CBF_MPC_MODEL_N; ++k) {
        const double *u = solution->ux[k].pa;
        const double *x = u + CBF_MPC_MODEL_NU;
        const double *lower_slacks = x + CBF_MPC_MODEL_NX;
        const double *p = params + k * CBF_MPC_MODEL_NP;
        if (kHasLaneHalf && !preview && p[kLaneHalfOffset] > 0.0)
            record_cutin_support(d, x, p, base);
        const double *args[] = {x, u, nullptr, p};
        double values[CBF_MPC_MODEL_NH];
        double *result[] = {values};
        const int status = k == 0 ? cbf_mpc_model_constr_h_0_fun(args,result,nullptr,nullptr,nullptr)
                                  : cbf_mpc_model_constr_h_fun(args,result,nullptr,nullptr,nullptr);
        if (status) return {};
        const int lower_h = CBF_MPC_MODEL_NBU + (k == 0 ? CBF_MPC_MODEL_NBX0 : CBF_MPC_MODEL_NBX)
                            + CBF_MPC_MODEL_NG;
        for (int row = first; row < last; ++row) {
            if (preview && !obs.agents[row-3].valid) continue;
            const double residual = values[row] + (row == 2 && motion[k] != LeadSpeeds{}
                ? lead_transport(x, p, motion[k].data()).value : 0.);
            const double dual = solution->lam[k].pa[lower_h + row];
            const double slack = lower_slacks[row-2];
            if (!std::isfinite(residual) || !std::isfinite(dual) || !std::isfinite(slack)) return {};
            if (!d.valid) {
                d.max_lower_dual = d.max_lower_slack = d.max_binding_dual = 0.0;
            }
            if (!d.valid || residual < d.min_residual) {
                d.min_residual = residual;
                d.min_stage = k;
                d.min_slot = row-2;
            }
            d.valid = true;
            d.max_lower_dual = std::max(d.max_lower_dual,dual);
            d.max_lower_slack = std::max(d.max_lower_slack,slack);
            if (std::abs(residual+slack) <= 1e-4)
                d.max_binding_dual = std::max(d.max_binding_dual,dual);
        }
    }
    return d;
}

inline double linear_interp_extrap(const double *xg, const double *yg, int n, double xq) {
    if (n <= 0) return 0.0;
    if (n == 1) return yg[0];
    int i = 0;
    if (xq <= xg[0]) {
        i = 0;
    } else if (xq >= xg[n - 1]) {
        i = n - 2;
    } else {
        auto it = std::upper_bound(xg, xg + n, xq);
        i = static_cast<int>(it - xg) - 1;
        i = std::min(std::max(i, 0), n - 2);
    }
    const double dx = xg[i + 1] - xg[i];
    if (std::fabs(dx) < 1e-12) return yg[i];
    return yg[i] + (xq - xg[i]) / dx * (yg[i + 1] - yg[i]);
}

void unwrap_to_ego(double *arr, int n, double ego_yaw) {
    if (n <= 0) return;
    while (arr[0] - ego_yaw > kPi) arr[0] -= 2.0 * kPi;
    while (arr[0] - ego_yaw < -kPi) arr[0] += 2.0 * kPi;
    for (int i = 1; i < n; ++i) {
        double d = arr[i] - arr[i - 1];
        while (d > kPi) { arr[i] -= 2.0 * kPi; d -= 2.0 * kPi; }
        while (d < -kPi) { arr[i] += 2.0 * kPi; d += 2.0 * kPi; }
    }
}

} // namespace

MpcController::~MpcController() {
    if (cap_) {
        cbf_mpc_model_acados_free(cap_);
        cbf_mpc_model_acados_free_capsule(cap_);
        cap_ = nullptr;
    }
}

bool MpcController::init(const rp_config &cfg, const ReferenceLine &ref) {
    cfg_ = cfg;
    ref_ = &ref;
    conflict_enabled_ = false;
    front_rotated_ = false;
    predictive_barrier_ = activity_enabled_ = false;
    lane_half_ = 0.0;
    conflict_options_ = {};
    if (!cap_) {
        cap_ = cbf_mpc_model_acados_create_capsule();
        if (!cap_) return false;
        if (cbf_mpc_model_acados_create(cap_) != 0) {
            cbf_mpc_model_acados_free_capsule(cap_);
            cap_ = nullptr;
            return false;
        }
    }

    const double *steps = cbf_mpc_model_acados_get_nlp_in(cap_)->Ts;
    if (cfg.mpc.N != CBF_MPC_MODEL_N ||
        !std::all_of(steps, steps + CBF_MPC_MODEL_N,
                     [&](double ts) { return std::abs(ts - cfg.mpc.Ts) < 1e-12; }))
        return false;

    const double OFF = -1e9;
    const double cbf_lb = (cfg_.controller_mask & RP_CTRL_CBF) ? 0.0 : OFF;
    const double ell_lb = (cfg_.controller_mask & RP_CTRL_ELLIPSE) ? 0.0 : OFF;
    lh_[0] = -0.12;
    lh_[1] = -0.12;
    lh_[2] = cbf_lb;
    std::fill(lh_ + 3, lh_ + CBF_MPC_MODEL_NH, ell_lb);
    uh_[0] = 0.12;
    uh_[1] = 0.12;
    std::fill(uh_ + 2, uh_ + CBF_MPC_MODEL_NH, 1e9);
    const double road_limit = safety_stage() >= 1 ? cfg_.road_half_w : 1e9;
    std::fill(lh_ + kRiskConstraints, lh_ + CBF_MPC_MODEL_NH, -road_limit);
    std::fill(uh_ + kRiskConstraints, uh_ + CBF_MPC_MODEL_NH, road_limit);

    reset();
    if (use_tracking_qp_settings(cfg_))
        mask_inactive_barrier_sides(cap_, /*preview=*/false, /*tracking_only=*/true);
    return true;
}

rp_status MpcController::enable_conflict_amplitude(const ConflictAmplitudeOptions &options) {
    if (!valid_conflict_options(options) || !std::isfinite(cfg_.ctl.a_base) ||
        cfg_.ctl.a_base < 0.0 || !std::isfinite(cfg_.ctl.a_base + options.gain) ||
        !std::isfinite(cfg_.ctl.sigma_min) || cfg_.ctl.sigma_min <= 0.0) return RP_ERR_ARG;
    if (options.cutin_radius_m > 0.0) {
        if (!(cfg_.controller_mask & RP_CTRL_CBF) || !front_rotated_ || predictive_barrier_ ||
            lane_half_ <= 0.0 || options.cutin_radius_m < lane_half_ ||
            options.cutin_radius_m >= cfg_.lane_width) return RP_ERR_ARG;
        if (options.cutin_radius_m > lane_half_ && !kHasLocalRadius) return RP_ERR_NOT_IMPLEMENTED;
    }
    conflict_options_ = options;
    conflict_enabled_ = true;
    conflict_diagnostics_ = {};
    return RP_OK;
}

bool front_rotated_kernel_supported() { return kHasKernelYaw; }
bool lane_half_supported() { return kHasLaneHalf; }
bool cutin_local_radius_supported() { return kHasLocalRadius; }
bool predictive_barrier_supported() { return kHasPreview; }

rp_status MpcController::enable_predictive_barrier() {
    if (!kHasPreview) return RP_ERR_NOT_IMPLEMENTED;
    if (!(cfg_.controller_mask & RP_CTRL_CBF) || (cfg_.controller_mask & RP_CTRL_ELLIPSE) ||
        !conflict_enabled_ || !front_rotated_ || lane_half_ <= 0.0 ||
        conflict_options_.cutin_radius_m > 0.0) return RP_ERR_ARG;
    if (!predictive_barrier_ && !configure_preview_qp(cap_)) return RP_ERR_SOLVER;
    predictive_barrier_ = true;
    lh_[2] = -1e9;
    std::fill(lh_ + 3, lh_ + kRiskConstraints, 0.0);
    return RP_OK;
}

rp_status MpcController::enable_front_rotated_kernel() {
    if (!kHasKernelYaw) return RP_ERR_NOT_IMPLEMENTED;
    front_rotated_ = true;
    return RP_OK;
}

rp_status MpcController::set_lane_half(double lane_half_m) {
    if (!kHasLaneHalf) return RP_ERR_NOT_IMPLEMENTED;
#if CBF_MPC_MODEL_NP == 40
    if (!lead_transport_layout_valid()) return RP_ERR_NOT_IMPLEMENTED;
#endif
    if (!(lane_half_m > 1.0 && lane_half_m < 3.5 && lane_half_m < cfg_.lane_width))
        return RP_ERR_ARG;
    if (conflict_enabled_ && conflict_options_.cutin_radius_m > 0.0 &&
        (lane_half_m > conflict_options_.cutin_radius_m ||
         (!kHasLocalRadius && lane_half_m != conflict_options_.cutin_radius_m))) return RP_ERR_ARG;
    lane_half_ = lane_half_m;
    if (cap_ && uses_k2_qp()) mask_inactive_barrier_sides(cap_, false);
    return RP_OK;
}

bool MpcController::uses_k2_qp() const {
    return kHasLocalRadius && lane_half_ > 0. && (cfg_.controller_mask & RP_CTRL_CBF) &&
           !(cfg_.controller_mask & RP_CTRL_ELLIPSE);
}

void MpcController::reset() {
    cutin_tail_ = {};
    last_solve_time_ = std::numeric_limits<double>::quiet_NaN();
    activity_ = {};
    conflict_diagnostics_ = {};
    applied_kernel_yaws_.fill(std::numeric_limits<double>::quiet_NaN());
    fb_.fill(0.0);
    lead_brake_.reset();
    brake_.reset();
    control_state_ = {};
    latched_fault_ = RP_OK;
    braking_ = false;
    initialized_ = false;
    if (!cap_) return;
    cbf_mpc_model_acados_reset(cap_, 1);

    ocp_nlp_config *nlp_config = cbf_mpc_model_acados_get_nlp_config(cap_);
    ocp_nlp_dims *nlp_dims = cbf_mpc_model_acados_get_nlp_dims(cap_);
    ocp_nlp_in *nlp_in = cbf_mpc_model_acados_get_nlp_in(cap_);
    if (kRoadCorners == 4) {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, CBF_MPC_MODEL_N, "lh", lh_ + kRiskConstraints);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, CBF_MPC_MODEL_N, "uh", uh_ + kRiskConstraints);
        // The road-normal corner constraints replace the historical absolute world-y bound.
        double lower[CBF_MPC_MODEL_NX], upper[CBF_MPC_MODEL_NX];
        ocp_nlp_constraints_model_get(nlp_config, nlp_dims, nlp_in, 1, "lbx", lower);
        ocp_nlp_constraints_model_get(nlp_config, nlp_dims, nlp_in, 1, "ubx", upper);
        lower[1] = safety_stage() >= 1 ? -1e5 : -6.0;
        upper[1] = -lower[1];
        for (int k = 1; k < CBF_MPC_MODEL_N; ++k) {
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "lbx", lower);
            ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "ubx", upper);
        }
    }
    for (int k = 0; k < CBF_MPC_MODEL_N; ++k) {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "lh", lh_);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "uh", uh_);
    }
}

rp_status MpcController::compute_ctl_params(
    const rp_observation &obs,
    const std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_xy,
    const PredictionSlotMask &snapshot_valid, double *p_all) const {
    constexpr int Ns = CBF_MPC_MODEL_N + 1; /* 51 */
    constexpr int np = CBF_MPC_MODEL_NP;
    constexpr int nv = kControllerActors;
    const rp_ctl_params &P = cfg_.ctl;

    for (int k = 0; k < Ns; ++k) {
        double *pk = p_all + k * np;
        for (int i = 0; i < nv; ++i) {
            pk[4 * i + 0] = P.far;
            pk[4 * i + 1] = P.far;
            pk[4 * i + 2] = 0.0;
            pk[4 * i + 3] = P.sigma_min;
        }
        pk[kSettings] = 0.0; // Disable the raw obstacle cost even in a historical generated solver.
        pk[kSettings + 1] = P.gamma_cbf;
        pk[kSettings + 2] = P.r_thr;
        pk[kSettings + 3] = P.gamma_ell;
        if (kHasLaneHalf) pk[kLaneHalfOffset] = lane_half_;
    }

    double X[Ns], Y[Ns], s[Ns];
    for (int i = 0; i < nv; ++i) {
        const auto &actor = obs.agents[i];
        if (!actor.valid) continue;
        const bool new_actor = conflict_enabled_ && !snapshot_valid[i];
        bool all_zero = true;
        for (int k = 0; k < Ns; ++k) {
            const double tau = k * cfg_.mpc.Ts;
            const double x = new_actor ? actor.x + actor.vx * tau
                                       : p1_xy[static_cast<size_t>(k * RP_PREDICTION_AGENTS * 2 + 2 * i)];
            const double y = new_actor ? actor.y + actor.vy * tau
                                       : p1_xy[static_cast<size_t>(k * RP_PREDICTION_AGENTS * 2 + 2 * i + 1)];
            if (conflict_enabled_ && (!std::isfinite(x) || !std::isfinite(y))) return RP_ERR_DIVERGED;
            X[k] = x;
            Y[k] = y;
            if (x != 0.0 || y != 0.0) all_zero = false;
        }
        if (all_zero && !conflict_enabled_) continue;

        if (kHasKernelYaw && front_rotated_) {
            if (!std::isfinite(actor.x) || !std::isfinite(actor.y) || !std::isfinite(actor.yaw) ||
                !std::all_of(X, X + Ns, [](double v){ return std::isfinite(v); }) ||
                !std::all_of(Y, Y + Ns, [](double v){ return std::isfinite(v); })) return RP_ERR_DIVERGED;
            fill_front_kernel_orientations(obs.ego, actor, X, Y, Ns, p_all + kYawOffset + i, np,
                                           snapshot_valid[i]);
        }
        s[0] = 0.0;
        for (int k = 1; k < Ns; ++k) {
            s[k] = s[k - 1] + std::hypot(X[k] - X[k - 1], Y[k] - Y[k - 1]);
        }
        const double S = s[Ns - 1];
        for (int k = 0; k < Ns; ++k) {
            const double ds = s[k] - S;
            const double a = conflict_enabled_ ? conflict_diagnostics_[i].amplitude : P.a_base + P.q * ds * ds;
            const double sig = std::max(P.b * s[k] + P.sigma0, P.sigma_min);
            if ((conflict_enabled_ || front_rotated_) && (!std::isfinite(a) || !std::isfinite(sig) || sig <= 0.0))
                return RP_ERR_DIVERGED;
            double *pk = p_all + k * np + 4 * i;
            pk[0] = X[k];
            pk[1] = Y[k];
            pk[2] = a;
            pk[3] = sig;
        }
    }
    return RP_OK;
}

void MpcController::evaluate_stage0_cbf(const rp_observation &obs,
                                        const double *p0,
                                        double &h_val,
                                        double &cbf_res,
                                        double &rnorm) const {
    double raw = 0.0, gx = 0.0, gy = 0.0;
    for (int i = 0; i < kControllerActors; ++i) {
        const double radius = actor_kernel_radius(p0, i);
        const double *pi = p0 + 4 * i;
        const double sigma = std::max(pi[3], 1e-12);
        const double sl = 5.0 * sigma;
        const double st = 1.2 * sigma;
        const double ex = obs.ego.x - pi[0];
        const double ey = obs.ego.y - pi[1];
        const double yaw = kHasKernelYaw ? p0[kYawOffset + i] : 0.;
        if (radius > 0.0 || yaw != 0.0) {
            const double c = std::cos(yaw), s = std::sin(yaw);
            const double u = c * ex + s * ey, v = -s * ex + c * ey;
            if (radius > 0.0) {
                const auto term = compact_risk(u, v, sl, radius, pi[2]);
                raw += term.value;
                gx += c * term.grad_long - s * term.grad_lat;
                gy += s * term.grad_long + c * term.grad_lat;
                continue;
            }
            const double ri = pi[2] * std::exp(-0.5 * ((u / sl) * (u / sl) + (v / st) * (v / st)));
            raw += ri;
            gx -= ri * (c * u / (sl * sl) - s * v / (st * st));
            gy -= ri * (s * u / (sl * sl) + c * v / (st * st));
            continue;
        }
        const double ri = pi[2] * std::exp(-0.5 * ((ex / sl) * (ex / sl) + (ey / st) * (ey / st)));
        raw += ri;
        gx -= ri * ex / (sl * sl);
        gy -= ri * ey / (st * st);
    }
    const double clipped = std::min(std::max(raw, 0.0), 1e4);
    rnorm = clipped / (1.0 + clipped);
    h_val = p0[kSettings + 2] - rnorm;
    const double d_norm = (raw > 0.0 && raw < 1e4) ? (1.0 / ((1.0 + clipped) * (1.0 + clipped))) : 0.0;
    const double cs = std::cos(obs.ego.yaw);
    const double sn = std::sin(obs.ego.yaw);
    const double vwx = obs.ego.vx * cs - obs.ego.vy * sn;
    const double vwy = obs.ego.vx * sn + obs.ego.vy * cs;
    cbf_res = -d_norm * (gx * vwx + gy * vwy) + p0[kSettings + 1] * h_val;
}

void MpcController::record_applied_control(const rp_ctrl_output &ctrl) {
    fb_[0] = ctrl.u[0] / 0.1;
    for (int i = 1; i <= 4; ++i) fb_[i] = ctrl.u[i] / 100.0;
}

void MpcController::apply_brake(const rp_observation &obs, rp_control_source source, rp_ctrl_output &ctrl,
                                double release_torque) {
    const auto &ego = obs.ego;
    double s, d;
    ref_->xy2sd(ego.x, ego.y, s, d);
    if (!braking_) {
        const double limit = std::max(0.0, cfg_.road_half_w - 0.5 * cfg_.veh.width);
        const double lane = cfg_.lane_width > 0 ? std::round(d / cfg_.lane_width) * cfg_.lane_width : d;
        stop_lane_d_ = std::min(limit, std::max(-limit, lane));
        braking_ = true;
    }
    const double v = std::max(0.0, ego.vx);
    const double preview = std::max(5.0, 0.7 * v);
    double target_x, target_y, heading, curvature;
    ref_->sd2xy(s + preview, stop_lane_d_, target_x, target_y, heading, curvature);
    const double dx = target_x - ego.x, dy = target_y - ego.y;
    const double cross = -dx * std::sin(ego.yaw) + dy * std::cos(ego.yaw);
    const double wheelbase = cfg_.veh.lf + cfg_.veh.lr;
    const double steer = std::atan2(2.0 * wheelbase * cross, std::max(1.0, dx * dx + dy * dy));
    // Allow up to 3 m/s² of lateral demand while braking; respect the model's
    // physical steer rate (7 scaled units/s times 0.1 rad/unit).
    const double limit = std::min(0.5, std::atan(3.0 * wheelbase / std::max(1.0, v * v)));
    bool holding = false;
    const double torque = source == RP_CONTROL_BRAKE_RELEASE ? release_torque :
        brake_.torque(ego.vx, cfg_.mpc.Ts, holding);
    const double requested = holding ? 0.0 : std::min(limit, std::max(-limit, steer));
    const double old = fb_[0] * 0.1;
    const double change = 0.7 * cfg_.mpc.Ts;
    ctrl = {};
    ctrl.n = 5;
    ctrl.u[0] = std::min(old + change, std::max(old - change, requested));
    std::fill_n(ctrl.u + 1, 4, torque);
    record_applied_control(ctrl);
    control_state_ = {source, holding ? 1 : 0, latched_fault_};
}

rp_status MpcController::step(
    const rp_observation &obs,
    const rp_plan_output &plan,
    double plan_time,
    rp_status plan_status,
    const std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_xy,
    const PredictionPositions &p2, double p2_time, const PredictionSlotMask &snapshot_valid,
    rp_ctrl_output &ctrl,
    rp_diag &diag) {
    if (!cap_) return RP_ERR_STATE;

    const auto t0 = std::chrono::steady_clock::now();
    constexpr int N = CBF_MPC_MODEL_N;    /* 50 */
    constexpr int NX = CBF_MPC_MODEL_NX;  /* 11 */
    constexpr int NU = CBF_MPC_MODEL_NU;  /* 5 */
    constexpr int NP = CBF_MPC_MODEL_NP;
    constexpr int NY = CBF_MPC_MODEL_NY;  /* 17 */
    constexpr int NYN = CBF_MPC_MODEL_NYN;
    const bool tail_enabled = kHasLocalRadius && conflict_enabled_ && front_rotated_ &&
        lane_half_ > 0. && conflict_options_.cutin_radius_m > lane_half_ &&
        !predictive_barrier_ && (cfg_.controller_mask & RP_CTRL_CBF);
    const bool have_previous = initialized_ && !braking_ && std::isfinite(last_solve_time_) &&
        std::abs(obs.t - last_solve_time_ - cfg_.mpc.Ts) <= 1e-6 * cfg_.mpc.Ts + 1e-9;
    if (!tail_enabled || !have_previous) cutin_tail_ = {};
    last_solve_time_ = std::numeric_limits<double>::quiet_NaN();

    ocp_nlp_config *nlp_config = cbf_mpc_model_acados_get_nlp_config(cap_);
    ocp_nlp_dims *nlp_dims = cbf_mpc_model_acados_get_nlp_dims(cap_);
    ocp_nlp_in *nlp_in = cbf_mpc_model_acados_get_nlp_in(cap_);
    ocp_nlp_out *nlp_out = cbf_mpc_model_acados_get_nlp_out(cap_);
    ocp_nlp_solver *nlp_solver = cbf_mpc_model_acados_get_nlp_solver(cap_);
    void *nlp_opts = cbf_mpc_model_acados_get_nlp_opts(cap_);

    /* 1. 每个控制节点的障碍、权重、几何与可选核朝向参数 */
    double p_all[(N + 1) * NP]{};
    rp_status input_status = RP_OK;
    if (conflict_enabled_)
        input_status = forecast_conflict_amplitudes(cfg_, conflict_options_, obs, p2, p2_time,
                                                   snapshot_valid, conflict_diagnostics_);
    if (input_status == RP_OK)
        input_status = compute_ctl_params(obs, p1_xy, snapshot_valid, p_all);
    auto invalid_input = [&](rp_status input_status) {
        // No acados call or risk evaluation took place. Invalid actor data
        // never enters the independent brake actuator (ego input was checked).
        conflict_diagnostics_ = {};
        diag.solver_status = RP_SOLVER_NOT_RUN;
        const double unknown = std::numeric_limits<double>::quiet_NaN();
        diag.h_min = diag.cbf_res_min = diag.rnorm_max = diag.slack = unknown;
        ctrl = {};
        control_state_ = {RP_CONTROL_MPC, 0, input_status};
        if (safety_stage() >= 3) {
            if (latched_fault_ == RP_OK) latched_fault_ = input_status;
            apply_brake(obs, RP_CONTROL_FAULT_STOP, ctrl);
            input_status = latched_fault_;
        }
        diag.t_ctrl_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        return input_status;
    };
    if (input_status != RP_OK) return invalid_input(input_status);
    LeadMotion motion{};
    // Eligibility uses the measured road-parallel lead. Lateral drift in
    // the predictor only attenuates the affected translation intervals.
    if (uses_k2_qp() && cfg_.ref.n < 2) {
        for (int i = 0; i < kControllerActors; ++i) {
            const auto &a = obs.agents[i];
            if (!a.valid || !snapshot_valid[i] || a.x <= obs.ego.x ||
                std::abs(a.y - obs.ego.y) >= .5 * cfg_.lane_width ||
                std::abs(a.vy) > .05 || std::abs(a.yaw) > .01) continue;
            for (int k = 0; k < N; ++k) {
                const double *actor = p_all + k*NP + 4*i;
                const double speed = (actor[NP] - actor[0]) / cfg_.mpc.Ts;
                if (actor[2] > 0. && std::isfinite(speed) && speed > 0.) {
                    const double weight = lead_translation_weight(actor[1] - a.y, actor[NP+1] - a.y);
                    motion[k][i] = weight * speed;
                }
            }
        }
    }
    auto record_stage0 = [&]() {
        std::copy_n(p_all, 12, diag.ctl_p0);
        std::copy_n(p_all + kSettings, 4, diag.ctl_p0 + 12);
        if (predictive_barrier_)
            diag.h_min = diag.cbf_res_min = diag.rnorm_max = std::numeric_limits<double>::quiet_NaN();
        else {
            evaluate_stage0_cbf(obs, p_all, diag.h_min, diag.cbf_res_min, diag.rnorm_max);
            if (motion[0] != LeadSpeeds{}) {
                const double pos[] = {obs.ego.x, obs.ego.y};
                diag.cbf_res_min += lead_transport(pos, p_all, motion[0].data()).value;
            }
        }
    };

    // Align once before supervision. A skipped/failed solve must never
    // supply a path on the next tick, including the brake release tick.
    double path_x[N+1], path_y[N+1], path_yaw[N+1];
    CutinPathView executable{};
    if (have_previous && (tail_enabled || lead_brake_.has_protected_lead())) {
        if (shifted_mpc_path(nlp_config, nlp_dims, nlp_out, obs.ego, cfg_.mpc.Ts,
                             path_x, path_y, path_yaw))
            executable = {path_x, path_y, path_yaw};
        else
            cutin_tail_ = {};
    }
    const bool after_release = control_state_.source == RP_CONTROL_BRAKE_RELEASE;
    const bool releasing_lead = (control_state_.source == RP_CONTROL_LEAD_BRAKE || after_release)
        && !control_state_.holding;
    LeadBrakeDemand demand{};
    static const bool trace_side = std::getenv("RP_SIDE_TRACE") != nullptr;
    control_state_ = {};
    if (safety_stage() >= 2) {
        demand = lead_brake_.step(obs, cfg_, {executable.x, executable.y, executable.yaw,
                                             p1_xy.data(), snapshot_valid.data(), N + 1}, uses_k2_qp());
        if (trace_side && demand.corridor_slot)
            std::fprintf(stderr, "[RP_CORRIDOR] %.6f %d\n", obs.t, demand.corridor_slot);
        rp_control_source source = RP_CONTROL_MPC;
        if (latched_fault_ != RP_OK) source = RP_CONTROL_FAULT_STOP;
        else if (rp_plan_is_emergency(plan_status)) source = RP_CONTROL_PLAN_BRAKE;
        else if (demand.mode == LeadBrakeDemand::Mode::Emergency) source = RP_CONTROL_LEAD_BRAKE;
        if (source != RP_CONTROL_MPC || braking_) {
            record_stage0();
            diag.solver_status = RP_SOLVER_NOT_RUN;
            diag.slack = std::numeric_limits<double>::quiet_NaN();
            if (source != RP_CONTROL_MPC) {
                apply_brake(obs, source, ctrl);
            } else {
                // Only a continuously tracked lead qualifies for a gradual
                // release. Every tick rechecks emergency and fault priority.
                const double torque = releasing_lead && demand.following
                    ? BrakeActuator::release_torque(100. * fb_[1], obs.ego.vx, cfg_.mpc.Ts) : 0.;
                if (torque < 0.) {
                    apply_brake(obs, RP_CONTROL_BRAKE_RELEASE, ctrl, torque);
                } else {
                    ctrl = {};
                    ctrl.n = 5;
                    ctrl.u[0] = fb_[0] * 0.1;
                    record_applied_control(ctrl);
                    brake_.reset();
                    braking_ = false;
                    initialized_ = false;
                    cbf_mpc_model_acados_reset(cap_, 1);
                }
                control_state_.source = RP_CONTROL_BRAKE_RELEASE;
            }
            diag.t_ctrl_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            return latched_fault_;
        }
    }

    /* 2. 参考轨迹插值 (mpc_reference_patent.m) */
    const double Ts = cfg_.mpc.Ts;
    double ref_x[N + 1], ref_y[N + 1], ref_yaw[N + 1], ref_v[N + 1];
    if (cfg_.planner_mode == RP_PLANNER_MCTS && plan.n_actions == 0 && plan.n >= 2) {
        // A short search horizon can end before the MPC preview or before the stop.
        const double elapsed = std::max(0.0, obs.t - plan_time);
        for (int k = 0; k <= N; ++k) {
            const auto ref = braking_point(plan.plan[0], -cfg_.mcts.a_min, elapsed + k * Ts);
            ref_x[k] = ref.x;
            ref_y[k] = ref.y;
            ref_yaw[k] = ref.yaw;
            ref_v[k] = ref.v;
        }
    } else if ((cfg_.planner_mode == RP_PLANNER_LANE && cfg_.ref.n < 2) || plan.n < 2) {
        for (int k = 0; k <= N; ++k) {
            const double tk = static_cast<double>(k) * Ts;
            ref_x[k] = obs.ego.x + cfg_.v_des * tk;
            ref_y[k] = cfg_.ref_lane_y;
            ref_yaw[k] = 0.0;
            ref_v[k] = cfg_.v_des;
        }
    } else {
        const int np_plan = std::min(plan.n, RP_MAX_HORIZON);
        double tp[RP_MAX_HORIZON], tx[RP_MAX_HORIZON], ty[RP_MAX_HORIZON], tyaw[RP_MAX_HORIZON], tv[RP_MAX_HORIZON];
        const double dt_plan = (cfg_.plan.dt > 0.0) ? cfg_.plan.dt : 0.05;
        for (int j = 0; j < np_plan; ++j) {
            tp[j] = static_cast<double>(j) * dt_plan;
            tx[j] = plan.plan[j].x;
            ty[j] = plan.plan[j].y;
            tyaw[j] = plan.plan[j].yaw;
            tv[j] = plan.plan[j].v;
        }
        unwrap_to_ego(tyaw, np_plan, obs.ego.yaw);
        const double t_rel = std::max(0.0, obs.t - plan_time);
        for (int k = 0; k <= N; ++k) {
            const double tq = t_rel + static_cast<double>(k) * Ts;
            ref_x[k] = linear_interp_extrap(tp, tx, np_plan, tq);
            ref_y[k] = linear_interp_extrap(tp, ty, np_plan, tq);
            ref_yaw[k] = linear_interp_extrap(tp, tyaw, np_plan, tq);
            ref_v[k] = linear_interp_extrap(tp, tv, np_plan, tq);
        }
    }

    const bool lead_limit = demand.mode == LeadBrakeDemand::Mode::Slow;
    const bool cruise = std::isfinite(demand.cruise_lane) &&
        std::abs(ref_y[N] - demand.cruise_lane) < .5 * cfg_.lane_width;
    // Near the set point, a rolling "keep" action otherwise re-anchors
    // the speed to the latest measurement and loses speed to road load.
    // Only a straight keep-speed plan with clear space may get an upward
    // correction. A planned slowdown or a lead cap always has priority.
    bool cruise_hold = cruise && !lead_limit && plan.n_actions > 0 && plan.actions[0] == 1 &&
        std::abs(obs.ego.vx - cfg_.v_des) < LeadBrakeSupervisor::cruise_hold_band_mps;
    for (int k = 0; cruise_hold && k <= N; ++k) {
        if (ref_v[k] < ref_v[0] - 1.e-6 || std::abs(ref_y[k] - demand.cruise_lane) >= .5 * cfg_.lane_width) {
            cruise_hold = false;
            break;
        }
        const double x = obs.ego.x + k * Ts * demand.cruise_cap;
        for (int i = 0; i < kControllerActors; ++i) {
            if (!obs.agents[i].valid) continue;
            const auto *a = p_all + k * NP + 4 * i;
            const double distance = a[0] - x;
            if (a[2] > 0. || (distance >= -cfg_.veh.length &&
                distance <= cfg_.veh.length + cfg_.v_des * cfg_.plan.dt * cfg_.plan.N &&
                std::abs(a[1] - demand.cruise_lane) < .5 * (cfg_.lane_width + obs.agents[i].width))) {
                cruise_hold = false;
                break;
            }
        }
    }
    if (cruise_hold) {
        for (int k = 0; k <= N; ++k) {
            ref_v[k] = demand.cruise_cap;
            ref_x[k] = obs.ego.x + k * Ts * ref_v[k];
        }
    } else if (lead_limit || (cruise && *std::max_element(ref_v, ref_v + N + 1) > demand.cruise_cap)) {
        if (lead_limit) control_state_.source = RP_CONTROL_LEAD_SPEED_CAP;
        const double cap = lead_limit ? demand.speed_cap : demand.cruise_cap;
        // Re-time the spatial reference as well: an unchanged position target
        // would continue pulling the vehicle toward the original cruise speed.
        double distance[N + 1]{}, x[N + 1], y[N + 1], yaw[N + 1];
        std::copy_n(ref_x, N + 1, x);
        std::copy_n(ref_y, N + 1, y);
        std::copy_n(ref_yaw, N + 1, yaw);
        for (int k = 1; k <= N; ++k)
            distance[k] = distance[k - 1] + std::hypot(x[k] - x[k - 1], y[k] - y[k - 1]);
        double progress = 0.0;
        ref_v[0] = std::min(ref_v[0], cap);
        for (int k = 1; k <= N; ++k) {
            ref_v[k] = std::min(ref_v[k], cap);
            const double step = std::max(0.0, 0.5 * (ref_v[k - 1] + ref_v[k]) * Ts);
            progress += std::min(step, distance[k] - distance[k - 1]);
            ref_x[k] = linear_interp_extrap(distance, x, N + 1, progress);
            ref_y[k] = linear_interp_extrap(distance, y, N + 1, progress);
            ref_yaw[k] = linear_interp_extrap(distance, yaw, N + 1, progress);
        }
    }
    // Retain the plan during the lane change. Only finish centering when
    // it still requests the adjacent lane, before evaluating cut-in risk.
    const bool passing = std::isfinite(demand.pass_lane) &&
        std::abs(ref_y[N] - demand.pass_lane) < .5 * cfg_.lane_width;
    const bool align_pass = passing && !lead_limit && plan.n_actions > 0;
    const double align = align_pass ? LeadBrakeSupervisor::pass_alignment(demand.pass_lane - obs.ego.y) : 0.;
    if (align_pass) {
        const double pace = LeadBrakeSupervisor::pass_pacing(demand, obs.ego, N * Ts);
        for (int k = 1; k <= N; ++k) {
            ref_y[k] += align * (demand.pass_lane - ref_y[k]);
            ref_yaw[k] *= 1. - align;
            ref_v[k] -= pace * std::max(0., ref_v[k] - obs.ego.vx);
            ref_x[k] -= pace * std::max(0., ref_x[k] - obs.ego.x - obs.ego.vx * k * Ts);
        }
    }
    if (conflict_enabled_ && front_rotated_ && lane_half_ > 0.0 && !predictive_barrier_ &&
        (cfg_.controller_mask & RP_CTRL_CBF)) {
        input_status = apply_cutin_stage_amplitudes(cfg_, obs, *ref_, ref_x, ref_y, ref_yaw,
                                                   N+1, NP, p_all,
                                                   activity_enabled_ ? &conflict_diagnostics_ : nullptr,
                                                   std::max(0.0, conflict_options_.cutin_radius_m - lane_half_),
                                                   tail_enabled ? &cutin_tail_ : nullptr,
                                                   tail_enabled ? executable : CutinPathView{});
        if (input_status != RP_OK) return invalid_input(input_status);
        if (trace_side && activity_enabled_) {
            for (int i = 0; i < kControllerActors; ++i) {
                const int count = conflict_diagnostics_[i].parallel_amplified_nodes;
                if (count) std::fprintf(stderr, "[RP_SIDE] %.6f %d %d\n", obs.t, i+1, count);
            }
        }
    }
    record_stage0();
    if (predictive_barrier_) {
        input_status = fill_preview_witnesses(cfg_, obs, p2, p2_time, snapshot_valid,
                                              ref_x, ref_y, ref_yaw, ref_v, N+1, p_all);
        if (input_status != RP_OK) return invalid_input(input_status);
    }
    double ego_s = 0.0, ego_d = 0.0, road_heading = 0.0;
    const bool curved_geometry = kRoadCorners == 4 && !ref_->is_straight_x();
    if (curved_geometry)
        ref_->xy2sd_extended(obs.ego.x, obs.ego.y, ego_s, ego_d, road_heading);
    const double relative_yaw = obs.ego.yaw - road_heading;
    const double road_speed = obs.ego.vx * std::cos(relative_yaw) - obs.ego.vy * std::sin(relative_yaw);
    for (int k = 0; k <= N; ++k) {
        double *pk = p_all + k * NP;
        if (kRoadCorners == 4) {
            double *g = pk + kSettings + 4;
            g[0] = 0.0; g[1] = 1.0; g[2] = 0.0;
            if (curved_geometry) {
                // Locate a cross-section of the physical road at the nominal ego position.
                // At cold start advance along the road from the measured state. After a solve
                // use its one-control-step-ahead state as the next frame's nominal position.
                double station = ego_s + road_speed * Ts * k;
                if (initialized_ && k > 0) {
                    double state[NX], lateral;
                    ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, std::min(k + 1, N), "x", state);
                    if (std::isfinite(state[0]) && std::isfinite(state[1])) {
                        ref_->xy2sd(state[0], state[1], station, lateral);
                        if (k == N) station += road_speed * Ts;
                    }
                }
                double cx, cy, heading, curvature;
                ref_->sd2xy(station, 0.0, cx, cy, heading, curvature);
                g[0] = -std::sin(heading);
                g[1] = std::cos(heading);
                g[2] = g[0]*cx + g[1]*cy;
            }
            g[3] = cfg_.veh.length/2;
            g[4] = cfg_.veh.width/2;
        }
        cbf_mpc_model_acados_update_params(cap_, k, pk, NP);
    }
    // A zero steering-rate reference favours holding the wheel at the
    // emergency actuator's last angle. Rejoin the planned path gradually
    // at low speed. The rate is a tracking target, never a direct command.
    double follow_rate = 0.;
    constexpr double steering_decay_s = LeadBrakeSupervisor::follow_steering_decay_s;
    // A tangent extrapolated from the current pose can carry the vehicle
    // beyond the lane centre, then back toward the vehicle alongside. Use
    // the lane centre only when the retimed plan ends in that same lane.
    if (passing || (demand.following && obs.ego.vx < LeadBrakeSupervisor::follow_low_speed_mps)) {
        double dy = (passing ? demand.pass_lane :
            ref_y[0] + LeadBrakeSupervisor::follow_lookahead_m * std::sin(ref_yaw[0])) - obs.ego.y;
        // Blend in half the rear-axle offset as the vehicle straightens.
        // Keep the original lookahead during the initial low-speed turn.
        dy += align * .5 * cfg_.veh.lr * std::sin(obs.ego.yaw);
        const double far = std::max(LeadBrakeSupervisor::follow_lookahead_m,
                                    obs.ego.vx * LeadBrakeSupervisor::pass_lookahead_s);
        const double close = far * LeadBrakeSupervisor::pass_align_scale;
        const double dx = passing ? far + align * (close - far)
                                  : LeadBrakeSupervisor::follow_lookahead_m * std::cos(ref_yaw[0]);
        const double cross = dy * std::cos(obs.ego.yaw) - dx * std::sin(obs.ego.yaw);
        const double steer = std::atan2(2. * (cfg_.veh.lf + cfg_.veh.lr) * cross, dx * dx + dy * dy);
        follow_rate = std::max(-7., std::min(7., (steer / .1 - fb_[0]) / steering_decay_s));
    }
    double yref_stage[NY]{};
    for (int k = 0; k < N; ++k) {
        yref_stage[0] = ref_x[k];
        yref_stage[1] = ref_y[k];
        yref_stage[2] = ref_yaw[k];
        yref_stage[3] = ref_v[k];
        if (follow_rate != 0.) yref_stage[11] = follow_rate * std::exp(-k * Ts / steering_decay_s);
        ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, k, "yref", yref_stage);
    }
    double yref_e[NYN]{};
    yref_e[0] = ref_x[N];
    yref_e[1] = ref_y[N];
    yref_e[2] = ref_yaw[N];
    yref_e[3] = ref_v[N];
    ocp_nlp_cost_model_set(nlp_config, nlp_dims, nlp_in, N, "yref", yref_e);

    /* 3. 初始状态 x0 与冷启动轨迹预置 */
    double x0[NX] = {
        obs.ego.x, obs.ego.y, obs.ego.yaw, obs.ego.vx, obs.ego.vy, obs.ego.r,
        fb_[0], fb_[1], fb_[2], fb_[3], fb_[4]
    };
    // The cruise reference can be far above the measured release speed.
    // Linearize from the applied state without changing the tracking target.
    const bool shared_qp_settings = uses_k2_qp() || use_tracking_qp_settings(cfg_);
    const bool resumed = !initialized_ && after_release && shared_qp_settings &&
                         reset_measured_iterate(cap_, x0, p_all);
    static const bool trace_qp = std::getenv("RP_QP_TRACE") != nullptr;
    // The previous trajectory can approach standstill much faster than
    // the measured car. Rebuild only the linearization, never clamp vx.
    // Retain the prior primal trajectory as the alternate for one retry.
    bool refresh = false;
    double saved_x[N+1][NX], saved_u[N][NU];
    auto restore_previous = [&]() {
        cbf_mpc_model_acados_reset(cap_, 1);
        for (int k = 0; k <= N; ++k) {
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, k, "x", saved_x[k]);
            if (k < N) ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, k, "u", saved_u[k]);
        }
    };
    if (have_previous && demand.following && !passing && x0[3] < LeadBrakeSupervisor::follow_low_speed_mps) {
        double minimum = x0[3];
        for (int k = 1; k <= N; ++k) {
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "x", saved_x[k]);
            minimum = std::min(minimum, saved_x[k][3]);
        }
        if (LeadBrakeSupervisor::refresh_follow_guess(x0[3], minimum)) {
            ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 0, "x", saved_x[0]);
            for (int k = 0; k < N; ++k)
                ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "u", saved_u[k]);
            refresh = reset_measured_iterate(cap_, x0, p_all);
            if (!refresh) restore_previous();
            if (trace_qp) std::fprintf(stderr, "[REFRESH] %.6f %.6f %d\n", obs.t, minimum, int(refresh));
        }
    }
    if (resumed) initialized_ = true;
    if (!initialized_) {
        double u_zero[NU]{};
        for (int k = 0; k <= N; ++k) {
            double x_init[NX] = {
                ref_x[k], ref_y[k], ref_yaw[k], ref_v[k],
                (k == 0 ? obs.ego.vy : 0.0), (k == 0 ? obs.ego.r : 0.0),
                fb_[0], fb_[1], fb_[2], fb_[3], fb_[4]
            };
            if (k == 0) std::memcpy(x_init, x0, sizeof(x0));
            ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, k, "x", x_init);
            if (k < N) ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, k, "u", u_zero);
        }
        initialized_ = true;
    }

    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "lbx", x0);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "ubx", x0);

    for (int k = 0; k < N; ++k) {
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "lh", lh_);
        ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "uh", uh_);
    }

    int rti_phase = 0;
    ocp_nlp_solver_opts_set(nlp_config, nlp_opts, "rti_phase", &rti_phase);
    double time_tot = 0.0;
    int sqp_iter = 0;
    const bool strict_qp = predictive_barrier_ || shared_qp_settings;
#if CBF_MPC_MODEL_NP == 40
    LeadTransportScope lead_scope(cap_, p_all, motion);
#endif
    int attempt = 0;
    auto solve = [&]() {
        double min_vx = x0[3];
        if (trace_qp) {
            double state[NX];
            for (int k = 1; k <= N; ++k) {
                ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "x", state);
                min_vx = std::min(min_vx, state[3]);
            }
        }
        int status = cbf_mpc_model_acados_solve(cap_);
        double seconds = 0.0;
        int iterations = 0;
        ocp_nlp_get(nlp_config, nlp_solver, "time_tot", &seconds);
        ocp_nlp_get(nlp_config, nlp_solver, "sqp_iter", &iterations);
        time_tot += seconds;
        sqp_iter += iterations;
        if (trace_qp || (strict_qp && status == 0)) {
            // SQP-RTI can return success after HPIPM reaches its iteration limit.
            int qp_status = 0;
            ocp_nlp_get(nlp_config, nlp_solver, "qp_status", &qp_status);
            if (trace_qp) {
                int qp_iter = 0;
                ocp_nlp_get(nlp_config, nlp_solver, "qp_iter", &qp_iter);
                std::fprintf(stderr, "[RP_QP] %.6f %d %d %d %d %.6f %.6f\n",
                    obs.t, ++attempt, status, qp_status, qp_iter, x0[3], min_vx);
            }
            if (strict_qp && status == 0 && qp_status != 0) status = ACADOS_QP_FAILURE;
        }
        return status;
    };
    // Change the initial duality measure only for the first service-cap
    // solve. Keep all feasibility tolerances, slack costs and budgets.
    auto *ipm = shared_qp_settings && lead_limit && !demand.following ? ipm_args(cap_) : nullptr;
    const double normal_mu = ipm ? ipm->mu0 : 0.;
    if (ipm) ipm->mu0 = LeadBrakeSupervisor::service_ipm_mu0;
    int acados_status = solve();
    if (ipm) ipm->mu0 = normal_mu;
    if (strict_qp && !resumed && acados_status != 0) {
        // Retry once at the same measurement with the same objective and bounds.
        if (refresh) {
            restore_previous();
            acados_status = solve();
        } else if (reset_measured_iterate(cap_, x0, p_all)) {
            if (predictive_barrier_) {
                auto *arg = ipm_args(cap_);
                const int normal_limit = arg->iter_max;
                arg->iter_max = std::max(normal_limit, kPreviewRetryQpIterations);
                acados_status = solve();
                arg->iter_max = normal_limit;
            } else {
                acados_status = solve(); // NP40 keeps the generated iteration budget.
            }
        } else {
            acados_status = ACADOS_NAN_DETECTED;
        }
    }

    /* 4. 提取求解输出 */

    double u0[NU]{};
    double x1[NX]{};
    ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 0, "u", u0);
    ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 1, "x", x1);

    /* 计算控制域瞬时风险/CBF残差及最大软约束松弛 */
    double max_slack = 0.0;
    if (nlp_out->ux != nullptr) {
        /* ux[k] layout: [u(nu); x(nx); s_l(ns); s_u(ns)] */
        for (int k = 0; k <= N; ++k) {
            const int nu_k = nlp_dims->nu[k];
            const int nx_k = nlp_dims->nx[k];
            const int ns_k = nlp_dims->ns[k];
            if (ns_k > 0 && nlp_out->ux[k].pa != nullptr) {
                const double *s_ptr = nlp_out->ux[k].pa + nu_k + nx_k;
                for (int j = 0; j < 2 * ns_k; ++j) {
                    const double v = s_ptr[j];
                    if (std::isfinite(v) && v > max_slack) max_slack = v;
                }
            }
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    diag.solver_status = acados_status;
    diag.sqp_iter = sqp_iter;
    diag.solve_time_ms = time_tot * 1000.0;
    diag.t_ctrl_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    diag.slack = max_slack;

    bool finite_ok = true;
    for (int i = 0; i < NX; ++i) {
        if (!std::isfinite(x1[i])) {
            finite_ok = false;
            break;
        }
    }
    if (safety_stage() >= 3) {
        const bool finite_input = std::all_of(u0, u0 + NU, [](double u) { return std::isfinite(u); });
        if (acados_status != 0 || !finite_ok || !finite_input) {
            latched_fault_ = (acados_status != 0) ? RP_ERR_SOLVER : RP_ERR_DIVERGED;
            apply_brake(obs, RP_CONTROL_FAULT_STOP, ctrl);
            return latched_fault_;
        }
    }
    if (!finite_ok || (strict_qp && acados_status != 0)) {
        /* 保持上一帧物理控制量，防止 NaN 传染外部车模 */
        std::memset(&ctrl, 0, sizeof(ctrl));
        ctrl.n = 5;
        ctrl.u[0] = fb_[0] * 0.1;
        for (int i = 0; i < 4; ++i) ctrl.u[1 + i] = fb_[1 + i] * 100.0;
        if (strict_qp) initialized_ = false;
        return strict_qp && acados_status != 0 ? RP_ERR_SOLVER : RP_ERR_DIVERGED;
    }

    /* 更新延迟状态，输出物理量：delta = x1[6]*0.1 rad, T = x1[7..10]*100 N*m */
    for (int i = 0; i < 5; ++i) {
        fb_[i] = x1[6 + i];
    }
    std::memset(&ctrl, 0, sizeof(ctrl));
    ctrl.n = 5;
    ctrl.u[0] = x1[6] * 0.1;
    ctrl.u[1] = x1[7] * 100.0;
    ctrl.u[2] = x1[8] * 100.0;
    ctrl.u[3] = x1[9] * 100.0;
    ctrl.u[4] = x1[10] * 100.0;
    std::memcpy(ctrl.x_next, x1, sizeof(ctrl.x_next));
    if (acados_status == 0) {
        last_solve_time_ = obs.t;
        if (activity_enabled_ && (cfg_.controller_mask & RP_CTRL_CBF))
            activity_ = read_activity(nlp_out, predictive_barrier_, obs, p_all, conflict_diagnostics_, motion);
        for (int i = 0; i < kControllerActors; ++i) {
            if (obs.agents[i].valid)
                applied_kernel_yaws_[i] = kHasKernelYaw ? p_all[kYawOffset + i] : 0.0;
        }
    }

    return (acados_status == 0) ? RP_OK : RP_ERR_SOLVER;
}

} // namespace rp_core
