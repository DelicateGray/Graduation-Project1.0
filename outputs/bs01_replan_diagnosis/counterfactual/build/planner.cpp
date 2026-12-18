#include "long_horizon_planner.hpp"
#include <fstream>
#include <iomanip>
#include <stdexcept>
extern "C" rp_status __wrap_rp_risk_build_grid(const rp_risk_params *, const rp_polyline *, int, double, double *, double *, double *);

#include "bounded_search.hpp"
#include "depth_first_proof.hpp"
#include "emergency_brake.hpp"
#include "safety_stage.hpp"
#include "traffic_baselines.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#ifdef RP_MCTS_EARLY_MAP
extern "C" decltype(rp_risk_build_grid) rp_mcts_early_risk_build_grid;
#endif

#ifdef RP_MCTS_OFFLINE_EVAL
#include "mcts_root_offline.hpp"
#include "mcts_legacy_replay.hpp"
#endif

namespace rp_core {

namespace {
constexpr double kPi = 3.14159265358979323846;

/* RP_MCTS_TRACE 输出根动作访问次数、上下界、冻结数和获胜路径的发现深度。 */
bool mcts_trace_enabled() {
    static const bool enabled = (std::getenv("RP_MCTS_TRACE") != nullptr);
    return enabled;
}

bool mcts_proof_enabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("RP_MCTS_PROOF");
        return value && std::strcmp(value, "1") == 0;
    }();
    return enabled;
}

long long mcts_proof_budget(int iterations) {
    if (const char* value = std::getenv("RP_MCTS_PROOF_EDGES")) {
        char* end = nullptr;
        errno = 0;
        const long long parsed = std::strtoll(value, &end, 10);
        if (end != value && *end == '\0' && errno != ERANGE && parsed >= 0) return parsed;
    }
    return 4LL * iterations;
}

/* 9 语义动作：AK(0), CK(1), DK(2), AL(3), CL(4), DL(5), AR(6), CR(7), DR(8) */
constexpr int kNumActions = 9;
constexpr int kLat[kNumActions] = {0, 0, 0, 1, 1, 1, -1, -1, -1};
constexpr int kLon[kNumActions] = {1, 0, -1, 1, 0, -1, 1, 0, -1};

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

void unwrap_angles(double *arr, int n) {
    for (int i = 1; i < n; ++i) {
        double d = arr[i] - arr[i - 1];
        while (d > kPi) { arr[i] -= 2.0 * kPi; d -= 2.0 * kPi; }
        while (d < -kPi) { arr[i] += 2.0 * kPi; d += 2.0 * kPi; }
    }
}

} // namespace

void LongHorizonPlanner::init(const rp_config &cfg, const ReferenceLine *ref) {
    cfg_ = cfg;
    ref_ = ref;
    n_plan_ = std::min(std::max(cfg.plan.N, 2), RP_MAX_HORIZON);
    const size_t ngrid = static_cast<size_t>(cfg.prisk.grid.nx) * static_cast<size_t>(cfg.prisk.grid.ny);
    grid_.assign(ngrid, 0.0);
    xs_.assign(static_cast<size_t>(cfg.prisk.grid.nx), 0.0);
    ys_.assign(static_cast<size_t>(cfg.prisk.grid.ny), 0.0);
    reset();
}

void LongHorizonPlanner::reset() {
    mobil_target_lane_ = 0;
    mobil_changing_ = false;
    has_last_lane_ = false;
    last_lane_id_ = 0;
    lane_is_changed_ = 0;
    lane_change_reach_1s_ = 0;
    semantic_control_seq_ = -1;
    std::fill(grid_.begin(), grid_.end(), 0.0);
    rng_.seed(cfg_.seed == 0 ? 1u : cfg_.seed);
}

double LongHorizonPlanner::query_risk(const double *grid, const double *xs, const double *ys,
                                      double qx, double qy) const {
    const double r = rp_risk_sample_bilinear(grid, cfg_.prisk.grid.ny, cfg_.prisk.grid.nx,
                                             xs, ys, qx, qy);
    return std::isfinite(r) ? r : 0.0;
}

rp_status LongHorizonPlanner::plan(const rp_observation &obs,
                                   const std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2> &p2_xy,
                                   const std::array<double, RP_MAX_AGENTS * 2> &p2_cur,
                                   double p2_time,
                                   rp_plan_output &out,
                                   double &t_risk_ms_out,
                                   double &t_plan_ms_out,
                                   int &nodes_out) {
#ifdef RP_MCTS_OFFLINE_EVAL
    /* 离线工具在旧闭环快照上评估新版，副本的记忆与 RNG 不回写旧闭环。 */
    if (!offline_sample_probe_ && cfg_.planner_mode == RP_PLANNER_MCTS &&
        mcts_offline_frame_selected(obs.t)) {
        LongHorizonPlanner probe = *this;
        probe.offline_sample_probe_ = true;
        rp_plan_output probe_out{};
        double probe_risk_ms = 0.0, probe_plan_ms = 0.0;
        int probe_nodes = 0;
        const rp_status status = probe.plan(obs, p2_xy, p2_cur, p2_time, probe_out,
                                            probe_risk_ms, probe_plan_ms, probe_nodes);
        if (status != RP_OK && status != RP_ERR_PLAN_BUDGET && status != RP_ERR_PLAN_INFEASIBLE)
            return status;
    }
#endif
    const auto t0 = std::chrono::steady_clock::now();
    std::memset(&out, 0, sizeof(out));
    dbg_t_ = obs.t;

    /* 判断各周车激活状态 */
    std::vector<int> active(nv_use_, 0);
    for (int i = 0; i < nv_use_; ++i) {
        if (obs.agents[i].valid) {
            active[i] = 1;
            continue;
        }
        for (int j = 0; j < n_plan_; ++j) {
            const double px = p2_xy[static_cast<size_t>(j * nv_use_ * 2 + 2 * i)];
            const double py = p2_xy[static_cast<size_t>(j * nv_use_ * 2 + 2 * i + 1)];
            if (px != 0.0 || py != 0.0) {
                active[i] = 1;
                break;
            }
        }
    }

    /* 自车 Frenet */
    double es = 0.0, ed = 0.0;
    ref_->xy2sd(obs.ego.x, obs.ego.y, es, ed);
    const double ego_sd_xy[6] = {es, ed, obs.ego.yaw, obs.ego.vx, obs.ego.x, obs.ego.y};
    int lane_raw = static_cast<int>(std::llround(ed / cfg_.lane_width));
    lane_raw = std::max(-1, std::min(1, lane_raw));
    /* R1：车道编号滞回。跨道过程中 |ed - last_lane*LW| 在半个车道宽附近抖动时，
     * 保持上一周期判定的车道，避免 lane_is_changed 反复置位、冷却期反复重置。 */
    int lane = lane_raw;
    if (has_last_lane_) {
        const double dev = std::fabs(ed - static_cast<double>(last_lane_id_) * cfg_.lane_width);
        if (lane_raw != last_lane_id_ && dev < 0.7 * cfg_.lane_width) lane = last_lane_id_;
    }

    /* 换道冷却状态机（对齐 long_horizon_planner.m） */
    int last_act = -1;
    if (!has_last_lane_) {
        last_act = -1;
        lane_is_changed_ = 0;
        lane_change_reach_1s_ = 0;
        has_last_lane_ = true;
    } else if (last_lane_id_ == lane) {
        last_act = semantic_control_seq_;
        if (lane_is_changed_ == 1) {
            ++lane_change_reach_1s_;
            if (lane_change_reach_1s_ >= cfg_.mcts.lc_cooldown) {
                lane_is_changed_ = 0;
                lane_change_reach_1s_ = 0;
            }
        }
    } else {
        last_act = 1; /* "CK" */
        lane_is_changed_ = 1;
        lane_change_reach_1s_ = 0;
    }
    last_lane_id_ = lane;

    /* 重采样预测轨迹至当前时刻的 0..T (61 点) */
    const double t_off = (std::isfinite(p2_time) && p2_time > -1e20) ? std::max(0.0, obs.t - p2_time) : 0.0;
    std::vector<double> tg(static_cast<size_t>(n_plan_ + 1));
    tg[0] = 0.0;
    for (int j = 0; j < n_plan_; ++j) tg[j + 1] = cfg_.plan.dt * static_cast<double>(j + 1);

    std::vector<double> vx_buf(static_cast<size_t>(n_plan_ + 1));
    std::vector<double> vy_buf(static_cast<size_t>(n_plan_ + 1));
    std::vector<rp_polyline> trajs(static_cast<size_t>(nv_use_));
    std::vector<double> osx(static_cast<size_t>(n_plan_ * nv_use_), 0.0);
    std::vector<double> osy(static_cast<size_t>(n_plan_ * nv_use_), 0.0);

    for (int i = 0; i < nv_use_; ++i) {
        trajs[i].n = n_plan_;
        if (!active[i]) {
            std::memset(trajs[i].x, 0, sizeof(trajs[i].x));
            std::memset(trajs[i].y, 0, sizeof(trajs[i].y));
            continue;
        }
        const double cur_x = obs.agents[i].valid ? obs.agents[i].x : 0.0;
        const double cur_y = obs.agents[i].valid ? obs.agents[i].y : 0.0;
        vx_buf[0] = (t_off > 0.0) ? p2_cur[2 * i] : cur_x;
        vy_buf[0] = (t_off > 0.0) ? p2_cur[2 * i + 1] : cur_y;
        for (int j = 0; j < n_plan_; ++j) {
            vx_buf[j + 1] = p2_xy[static_cast<size_t>(j * nv_use_ * 2 + 2 * i)];
            vy_buf[j + 1] = p2_xy[static_cast<size_t>(j * nv_use_ * 2 + 2 * i + 1)];
        }
        for (int k = 0; k < n_plan_; ++k) {
            const double tau = cfg_.plan.dt * static_cast<double>(k);
            double qx = (k == 0) ? cur_x : linear_interp_extrap(tg.data(), vx_buf.data(), n_plan_ + 1, tau + t_off);
            double qy = (k == 0) ? cur_y : linear_interp_extrap(tg.data(), vy_buf.data(), n_plan_ + 1, tau + t_off);
            trajs[i].x[k] = qx;
            trajs[i].y[k] = qy;
            osx[static_cast<size_t>(k * nv_use_ + i)] = qx;
            osy[static_cast<size_t>(k * nv_use_ + i)] = qy;
        }
    }

    /* 规划域风险场 */
    auto build_grid = cfg_.planner_mode == RP_PLANNER_MCTS ? __wrap_rp_risk_build_grid : rp_risk_build_grid;
#ifdef RP_MCTS_EARLY_MAP
    if (cfg_.planner_mode == RP_PLANNER_MCTS) build_grid = rp_mcts_early_risk_build_grid;
#endif
    const rp_status rst = build_grid(&cfg_.prisk, trajs.data(), nv_use_,
                                             obs.ego.x, grid_.data(), xs_.data(), ys_.data());
    if (rst != RP_OK) return rst;
    const auto t1 = std::chrono::steady_clock::now();
    t_risk_ms_out = std::chrono::duration<double, std::milli>(t1 - t0).count();

    nodes_out = 0;
    rp_status plan_status = RP_OK;
    if (cfg_.planner_mode == RP_PLANNER_MCTS) {
        std::vector<double> os(static_cast<size_t>(n_plan_ * nv_use_), 0.0);
        std::vector<double> od(static_cast<size_t>(n_plan_ * nv_use_), 0.0);
        std::vector<rp_geometry::VehicleBox> boxes;
        boxes.reserve(safety_stage() >= 1 ? n_plan_*nv_use_ : 0);
        for (int i = 0; i < nv_use_; ++i) {
            const auto &agent = obs.agents[i];
            double yaw = std::isfinite(agent.yaw) ? agent.yaw : 0.0;
            for (int k = 0; k < n_plan_; ++k) {
                const size_t index = static_cast<size_t>(k*nv_use_ + i);
                if (safety_stage() >= 1) {
                    if (k > 0) {
                        const double dx = osx[index] - osx[index - nv_use_];
                        const double dy = osy[index] - osy[index - nv_use_];
                        if (std::hypot(dx, dy) > 1e-4) yaw = std::atan2(dy, dx);
                    }
                    boxes.emplace_back(osx[index], osy[index], yaw,
                                       agent.length > 0.0 ? agent.length : 5.0,
                                       agent.width > 0.0 ? agent.width : 1.9);
                }
                if (!active[i] || safety_stage() >= 1) continue;
                double s_val = 0.0, d_val = 0.0;
                ref_->xy2sd(osx[static_cast<size_t>(k * nv_use_ + i)],
                            osy[static_cast<size_t>(k * nv_use_ + i)],
                            s_val, d_val);
                os[static_cast<size_t>(k * nv_use_ + i)] = s_val;
                od[static_cast<size_t>(k * nv_use_ + i)] = d_val;
            }
        }
        MctsCtx ctx{lane, last_act, lane_is_changed_ == 1};
        plan_status = run_mcts(ego_sd_xy, os, od, boxes, active, grid_.data(), xs_.data(), ys_.data(), ctx, out, nodes_out);
        if (plan_status == RP_ERR_PLAN_INFEASIBLE || plan_status == RP_ERR_PLAN_BUDGET) {
            make_emergency_brake_reference(obs, cfg_, out);
        } else if (plan_status != RP_OK) {
            return plan_status;
        }
        semantic_control_seq_ = (out.n_actions > 0) ? out.actions[0] : -1;
    } else if (cfg_.planner_mode == RP_PLANNER_IDM_MOBIL || cfg_.planner_mode == RP_PLANNER_FRENET) {
        const bool feasible = plan_traffic_baseline(cfg_, *ref_, obs, trajs, mobil_target_lane_,
                                                     mobil_changing_, out, nodes_out);
        if (!feasible) {
            make_emergency_brake_reference(obs, cfg_, out);
            plan_status = RP_ERR_PLAN_BUDGET;  // No feasible sampled trajectory.
        }
        semantic_control_seq_ = -1;
    } else if (cfg_.planner_mode == RP_PLANNER_DP) {
        run_dp(ego_sd_xy, grid_.data(), xs_.data(), ys_.data(), out, nodes_out);
        semantic_control_seq_ = -1;
    } else {
        out.n = n_plan_;
        out.n_actions = 0;
        for (int k = 0; k < n_plan_; ++k) {
            const double tau = cfg_.plan.dt * static_cast<double>(k);
            if (cfg_.ref.n >= 2) {
                double x, y, heading, kappa;
                ref_->sd2xy(es + cfg_.v_des * tau, cfg_.ref_lane_y, x, y, heading, kappa);
                out.plan[k] = {x, y, heading, cfg_.v_des};
            } else {
                out.plan[k] = {obs.ego.x + cfg_.v_des * tau, cfg_.ref_lane_y, 0.0, cfg_.v_des};
            }
        }
        semantic_control_seq_ = -1;
    }

    /* 沿计划轨迹累计风险（诊断用） */
    double risk_sum = 0.0;
    for (int k = 0; k < out.n; ++k) {
        risk_sum += query_risk(grid_.data(), xs_.data(), ys_.data(), out.plan[k].x, out.plan[k].y);
    }
    out.risk_cost = risk_sum;

    const auto t2 = std::chrono::steady_clock::now();
    t_plan_ms_out = std::chrono::duration<double, std::milli>(t2 - t1).count();
    out.plan_time_ms = t_plan_ms_out;
    return plan_status;
}

rp_status LongHorizonPlanner::run_mcts(const double ego_sd_xy[6],
                                  const std::vector<double> &os,
                                  const std::vector<double> &od,
                                  const std::vector<rp_geometry::VehicleBox> &boxes,
                                  const std::vector<int> &active,
                                  const double *grid, const double *xs, const double *ys,
                                  const MctsCtx &ctx,
                                  rp_plan_output &out, int &nodes_out) {
    const rp_mcts_params &C = cfg_.mcts;
    const int H = static_cast<int>(std::llround(cfg_.plan.T / cfg_.plan.stage_T));
    const int M = std::max(1, cfg_.plan.substeps);
    const double dt = cfg_.plan.stage_T / static_cast<double>(M);
    const double LW = cfg_.lane_width;
    const double lf = cfg_.veh.lf;
    const double lr = cfg_.veh.lr;
    const double Lw = lf + lr;
    const double road_lim = cfg_.road_half_w - cfg_.veh.width * 0.5;
#ifdef RP_MCTS_OFFLINE_EVAL
    const bool trace_samples = mcts_trace_enabled() && offline_sample_probe_;
#else
    const bool trace_samples = mcts_trace_enabled();
#endif

    /* 合法动作集 */
    int legal_idx[kNumActions];
    int n_legal = 0;
    for (int a = 0; a < kNumActions; ++a) {
        bool ok = true;
        if (ctx.root_lane >= 1 && kLat[a] == 1) ok = false;
        if (ctx.root_lane <= -1 && kLat[a] == -1) ok = false;
        if (ctx.lane_locked && kLat[a] != 0) ok = false;
        if (ok) legal_idx[n_legal++] = a;
    }

    auto violates_constraint = [&](double s, double d, double yaw, int step) {
        if (!boxes.empty()) {
            double x, y, heading, curvature;
            ref_->sd2xy(s, d, x, y, heading, curvature);
            const rp_geometry::VehicleBox ego(x, y, yaw, cfg_.veh.length, cfg_.veh.width);
            if (ref_->is_straight_x()) {
                if (ego.outside_straight_road(cfg_.road_half_w)) return true;
            } else {
                rp_geometry::Vec2 corners[4];
                ego.corners(corners);
                for (const auto &corner : corners) {
                    double cs, cd;
                    ref_->xy2sd(corner.x, corner.y, cs, cd);
                    if (std::fabs(cd) > cfg_.road_half_w) return true;
                }
            }
            for (int i = 0; i < nv_use_; ++i) {
                if (active[i] && rp_geometry::overlap(ego, boxes[i*n_plan_ + step])) return true;
            }
            return false;
        }
        if (std::fabs(d) > road_lim) return true;
        for (int i = 0; i < nv_use_; ++i) {
            if (!active[i]) continue;
            const size_t index = static_cast<size_t>(step * nv_use_ + i);
            const double ds = (s - os[index]) / C.col_s;
            const double dd = (d - od[index]) / C.col_d;
            if (ds * ds + dd * dd < 1.0) return true;
        }
        return false;
    };
    // Non-null only when replaying the selected sequence into its raw reference.
    rp_traj_point *replay_points = nullptr;
    bool audit_nearest=false;
    std::array<double,5> audit_terms{}; int audit_step=0;
    auto edge = [&](const double x_in[4], int a, int parent_act, int depth,
                    double x_out[4], bool &term_out) -> double {
        double x[4] = {x_in[0], x_in[1], x_in[2], x_in[3]};
        const double d_tgt = static_cast<double>(ctx.root_lane + kLat[a]) * LW;
        // Each action takes its starting state from its parent in the tree.
        // CK, CL and CR all have zero longitudinal increment.
        const double target_v = x_in[3] + static_cast<double>(kLon[a]) * C.dv_cmd;
        const double v_cmd = std::min(std::max(target_v, 0.0), C.v_max);
        double smp_s[32], smp_d[32];
        term_out = false;
        int mlast = M;

        for (int m = 1; m <= M; ++m) {
            double rx, ry, fr, kp;
            ref_->sd2xy(x[0], x[1], rx, ry, fr, kp);
            const double dd = d_tgt - x[1];
            const double dsp = std::sqrt(std::max(C.preview * C.preview - dd * dd, 1.0));
            const double alp = std::atan2(dd, dsp) - (x[2] - fr);
            double dlt = std::atan2(2.0 * Lw * std::sin(alp), C.preview);
            dlt = std::min(std::max(dlt, -C.delta_max), C.delta_max);
            const double acc = std::min(std::max(C.kp * (v_cmd - x[3]), C.a_min), C.a_max);
            const double bet = std::atan(lr / Lw * std::tan(dlt));
            const double v = std::max(x[3] + acc * dt, 0.0);
            const double al = x[2] - fr;
            const double denom = std::max(1.0 - kp * x[1], 1e-3);
            const double sd = v * std::cos(al + bet) / denom;
            const double ddt = v * std::sin(al + bet);
            const double pd = v / lr * std::sin(bet);
            x[0] += sd * dt;
            x[1] += ddt * dt;
            x[2] += pd * dt;
            x[3] = v;

            smp_s[m - 1] = x[0];
            smp_d[m - 1] = x[1];

            const int g = (depth - 1) * M + m; /* 0-based index into n_plan_ */
            if (replay_points) {
                double xw, yw, heading, kappa;
                ref_->sd2xy(x[0], x[1], xw, yw, heading, kappa);
                replay_points[g] = {xw, yw, x[2], x[3]};
            }
            if (violates_constraint(x[0], x[1], x[2], g)) {
                term_out = true;
                mlast = m; audit_step=g;
                break;
            }
        }
        std::memcpy(x_out, x, sizeof(double) * 4);

        double Rs = 0.0;
        if (C.use_risk) {
            double r_acc = 0.0;
            if (depth == 1) {
                double qx, qy, fr, kp;
                ref_->sd2xy(ego_sd_xy[0], ego_sd_xy[1], qx, qy, fr, kp);
                r_acc += query_risk(grid, xs, ys, qx, qy);
            }
            for (int m = 0; m < mlast; ++m) {
                double qx, qy, fr, kp;
                ref_->sd2xy(smp_s[m], smp_d[m], qx, qy, fr, kp);
                r_acc += query_risk(grid, xs, ys, qx, qy);
            }
            Rs = -C.w_risk * r_acc;
        }
        const double Rc = term_out ? C.collision : 0.0;
        const double dv = x[3] - cfg_.v_des;
        const double Re = -C.w_speed * dv * dv;
        double Rf = 0.0;
        if (C.use_comfort && parent_act >= 0 && parent_act != a) {
            const bool chLat = (kLat[parent_act] != kLat[a]);
            const bool chLon = (kLon[parent_act] != kLon[a]);
            if (chLat && chLon) Rf = C.comfort[0];
            else if (chLon) Rf = C.comfort[1];
            else if (chLat) Rf = C.comfort[2];
        }
        /* R1：参考车道吸引项。d 为参考线横向坐标（直道即世界 y），
         * d_ref 取车道保持参考横坐标；每 50 ms 采样一次，与 DP 的 w_lat*l^2 同权。 */
        double Rlane = 0.0;
        if (C.use_lane) {
            for (int m = 0; m < mlast; ++m) {
                
                const int nearest_lane=std::max(-1,std::min(1,static_cast<int>(std::llround(smp_d[m]/LW))));
                const double dd = smp_d[m] - (audit_nearest ? nearest_lane*LW : cfg_.ref_lane_y);
                Rlane -= C.w_lane * dd * dd;
            }
        }
        audit_terms={Rs,Rc,Re,Rf,Rlane};
        return Rs + Rc + Re + Rf + Rlane;
    };

    BoundedSearchResult result;
#ifdef RP_MCTS_OFFLINE_EVAL
    if (!offline_sample_probe_) {
        nodes_out = replay_legacy_tree(ego_sd_xy, ctx.last_action, legal_idx, n_legal, H, C,
                                       rng_, edge, result.actions, result.states);
    } else
#endif
    {
        int budget = C.iterations;
#ifdef RP_MCTS_OFFLINE_EVAL
        if (const char *setting = std::getenv("RP_MCTS_OFFLINE_BUDGET")) {
            char *end = nullptr;
            const long value = std::strtol(setting, &end, 10);
            if (end == setting || *end || value < 0 || value > std::numeric_limits<int>::max())
                return RP_ERR_ARG;
            budget = static_cast<int>(value);
        }
#endif
        result = bounded_search(ego_sd_xy, ctx.last_action, legal_idx, n_legal, H, budget, C.gamma, edge);
        nodes_out = result.nodes;
        if (result.numeric_error) return RP_ERR_DIVERGED;
        const double phase_a_lower = result.lower, phase_a_upper = result.upper;
        double proof_ms = 0.0;
        long long proof_budget = 0;
        if (mcts_proof_enabled() && !result.sequence_proven && !result.infeasible) {
            proof_budget = mcts_proof_budget(budget);
            if (proof_budget > 0) {
                const auto start = std::chrono::steady_clock::now();
                depth_first_proof(result, ego_sd_xy, ctx.last_action, legal_idx, n_legal,
                                  H, proof_budget, C.gamma, edge);
                proof_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start).count();
                if (result.numeric_error) return RP_ERR_DIVERGED;
            }
        }
        const bool feasible = !result.actions.empty();
        const int best_action = feasible ? result.actions.front() : -1;
        if (trace_samples) {
            const char *status = result.infeasible ? "infeasible" : result.sequence_proven ? "sequence_proven" :
                result.first_action_proven ? "first_action_proven" : "budget";
            const double gap = feasible ? result.upper - result.lower : std::numeric_limits<double>::infinity();
            std::fprintf(stderr, "[BOUNDS] t=%.3f status=%s best=%d lower=%.12g upper=%.12g gap=%.12g "
                         "iterations=%d budget=%d nodes=%d frozen=%d discovery_depth=%d "
                         "proof_edges=%lld proof_complete=%d proof_improved=%d\n",
                         dbg_t_, status, best_action, result.lower, result.upper, gap, result.iterations,
                         budget, nodes_out, result.frozen, result.discovery_depth,
                         result.proof_edges, static_cast<int>(result.proof_complete),
                         static_cast<int>(result.proof_improved));
            for (int k = 0; k < n_legal; ++k) {
                const int a = legal_idx[k];
                std::fprintf(stderr, "  a=%d visits=%d lower=%.12g upper=%.12g failures=%d worst_failed_J=%.12g\n",
                             a, result.root_visits[a], result.root_lower[a], result.root_upper[a],
                             result.root_failures[a], result.worst_failed_return[a]);
            }
            if (proof_budget > 0) {
                std::fprintf(stderr, "[PROOF] t=%.3f phase0_lower=%.17g phase0_upper=%.17g "
                             "lower=%.17g upper=%.17g complete=%d improved=%d edges=%lld budget=%lld ms=%.3f\n",
                             dbg_t_, phase_a_lower, phase_a_upper, result.lower, result.upper,
                             static_cast<int>(result.proof_complete), static_cast<int>(result.proof_improved),
                             result.proof_edges, proof_budget, proof_ms);
            }
        }
#ifdef RP_MCTS_OFFLINE_EVAL
        double sampled_x = 0.0, sampled_y = 0.0, heading = 0.0, kappa = 0.0;
        if (feasible) ref_->sd2xy(result.states.back()[0], result.states.back()[1],
                                  sampled_x, sampled_y, heading, kappa);
        evaluate_mcts_roots_offline(dbg_t_, ctx.root_lane, ctx.last_action, ctx.lane_locked,
                                    H, legal_idx, n_legal, ego_sd_xy, C.gamma, result.actions.data(),
                                    static_cast<int>(result.actions.size()), result.lower, result.upper,
                                    result.infeasible, sampled_y, edge);
#endif
        // Run after the online planner finishes. All probes reuse its actual state, grid, collision boxes and edge.
        if (const char *path = std::getenv("RP_AUDIT_ROWS")) {
            audit_nearest=true;
            using State = std::array<double, 4>;
            using Path = std::array<int, 6>;
            const State start{ego_sd_xy[0], ego_sd_xy[1], ego_sd_xy[2], ego_sd_xy[3]};
            if (H != 6 || !ref_->is_straight_x() || boxes.empty())
                throw std::runtime_error("Diagnostic requires six stages and straight-road footprint checks");
            const bool terminal_groups = std::getenv("RP_AUDIT_TERMINAL") && dbg_t_ >= 7.99 && dbg_t_ <= 9.01;
            std::ofstream table(path, std::ios::app);
            if (!table) throw std::runtime_error("Could not open diagnostics output");
            table.seekp(0,std::ios::end);
            if (table.tellp() == 0) table << "t_s,kind,first,target_lane_group,status,chosen,previous,root_lane,locked,root_s,root_y,root_yaw,root_v,phase_A_visits,phase_A_iterations,phase_B_edges,certificate,online_root_cost_lb,online_root_cost_ub,sequence,Jrisk,Jcollision,Jspeed,Jswitch,Jlane,Jtotal,Jrisk_first,Jtotal_first,y_05,y_10,y_15,y_20,y_25,y_30,min_agent_gap_m,nearest_agent,min_road_gap_m\n";
            table << std::setprecision(17);
            auto point_segment = [](rp_geometry::Vec2 p, rp_geometry::Vec2 a, rp_geometry::Vec2 b) {
                const double vx=b.x-a.x, vy=b.y-a.y;
                const double f=std::max(0.,std::min(1.,((p.x-a.x)*vx+(p.y-a.y)*vy)/(vx*vx+vy*vy)));
                return std::hypot(p.x-a.x-vx*f,p.y-a.y-vy*f);
            };
            auto gap = [&](const rp_geometry::VehicleBox &a, const rp_geometry::VehicleBox &b) {
                if (rp_geometry::overlap(a,b)) return 0.;
                rp_geometry::Vec2 u[4], v[4];
                a.corners(u); b.corners(v);
                double distance=std::numeric_limits<double>::infinity();
                for(int i=0;i<4;++i) for(int j=0;j<4;++j) {
                    distance=std::min(distance,point_segment(u[i],v[j],v[(j+1)%4]));
                    distance=std::min(distance,point_segment(v[i],u[j],u[(j+1)%4]));
                }
                return distance;
            };
            auto report = [&](const char *kind, int root, int lane_group, const char *status, const Path *actions) {
                const char *certificate = result.sequence_proven ? "sequence_proven" :
                    result.first_action_proven ? "first_action_proven" : result.infeasible ? "infeasible" : "budget";
                table << dbg_t_ << ',' << kind << ',' << root << ',' << lane_group << ',' << status << ','
                      << best_action << ',' << ctx.last_action << ',' << ctx.root_lane << ',' << int(ctx.lane_locked)
                      << ',' << start[0] << ',' << start[1] << ',' << start[2] << ',' << start[3]
                      << ',' << result.root_visits[root] << ',' << result.iterations << ',' << result.proof_edges
                      << ',' << certificate << ',' << -result.root_upper[root] << ',' << -result.root_lower[root];
                if (!actions) {
                    for (int i=0;i<18;++i) table << ',';
                    table << '\n';
                    return;
                }
                table << ',';
                for (int i=0;i<H;++i) table << (i ? " " : "") << (*actions)[i];
                State state=start;
                std::array<double,5> terms{};
                std::array<double,6> endpoints{};
                std::vector<rp_traj_point> raw(n_plan_);
                raw[0]={ego_sd_xy[4],ego_sd_xy[5],ego_sd_xy[2],ego_sd_xy[3]};
                replay_points=raw.data();
                int last=ctx.last_action;
                double discount=1., total=0., first_total=0., first_risk=0.;
                for (int i=0;i<H;++i) {
                    bool failed=false;
                    const double ret = edge(state.data(),(*actions)[i], last,i+1,state.data(),failed);
                    if(failed) throw std::runtime_error("Recorded witness violates constraint");
                    total-=discount*ret;
                    for(size_t j=0;j<terms.size();++j) terms[j]-=discount*audit_terms[j];
                    if (i==0) { first_total=-ret; first_risk=-audit_terms[0]; }
                    endpoints[i]=state[1]; last=(*actions)[i]; discount*=C.gamma;
                }
                replay_points=nullptr;
                double vehicle_gap=std::numeric_limits<double>::infinity();
                double road_gap=std::numeric_limits<double>::infinity();
                int nearest_agent=-1;
                for(int k=0;k<n_plan_;++k) {
                    const auto &q=raw[k];
                    rp_geometry::VehicleBox ego(q.x,q.y,q.yaw,cfg_.veh.length,cfg_.veh.width);
                    road_gap=std::min(road_gap,cfg_.road_half_w-std::fabs(q.y)-ego.extent_y);
                    for(int agent=0;agent<nv_use_;++agent) if(active[agent]) {
                        const double d=gap(ego,boxes[agent*n_plan_+k]);
                        if(d<vehicle_gap) { vehicle_gap=d; nearest_agent=agent+1; }
                    }
                }
                for(double term:terms) table << ',' << term;
                table << ',' << total << ',' << first_risk << ',' << first_total;
                for(double y:endpoints) table << ',' << y;
                table << ',' << vehicle_gap << ',' << nearest_agent << ',' << road_gap << '\n';
            };
            struct Best {
                double value=-std::numeric_limits<double>::infinity();
                Path path{};
            };
            std::array<Best,3> by_lane;
            for (int root=0;root<9;++root) {
                if(std::find(legal_idx,legal_idx+n_legal,root)==legal_idx+n_legal) {
                    for(auto kind:{"retained","exact","constant"}) report(kind,root,99,"illegal_root",nullptr);
                    continue;
                }
                Best best;
                if(!result.audit_witness[root].empty()) {
                    std::copy_n(result.audit_witness[root].begin(),H,best.path.begin());

                    State current=start;
                    double ret=0.,disc=1.;
                    int previous=ctx.last_action;
                    for (int k=0;k<H;++k) {
                        bool failed=false;
                        ret+=disc*edge(current.data(),best.path[k],previous,k+1,current.data(),failed);
                        if(failed) throw std::runtime_error("Changed geometry in counterfactual");
                        previous=best.path[k];
                        disc*=C.gamma;
                    }
                    best.value=ret;
                    report("retained",root,99,"feasible",&best.path);
                } else {
                    report("retained",root,99,"no_online_witness",nullptr);
                }
                Path constant;
                constant.fill(root);
                State state=start;
                bool failed=false;
                std::string failure;
                for (int i=0;i<H && !failed;++i) {
                    edge(state.data(),root,i ? root : ctx.last_action,i+1,state.data(),failed);
                    if (failed) {
                        failure = std::string("fails_stage_")+std::to_string(i+1);
                        double x,y,heading,curvature;
                        ref_->sd2xy(state[0],state[1],x,y,heading,curvature);
                        rp_geometry::VehicleBox box(x,y,state[2],cfg_.veh.length,cfg_.veh.width);
                        if (box.outside_straight_road(cfg_.road_half_w)) failure+="_road";
                        for(int a=0;a<nv_use_;++a) if(active[a] && rp_geometry::overlap(box,boxes[a*n_plan_+audit_step])) {
                            failure+="_agent_"+std::to_string(a+1);
                        }
                    }
                }
                report("constant",root,99,failed ? failure.c_str() : "feasible",failed ? nullptr : &constant);
                Path candidate{};
                auto dfs = [&](auto &&self,int depth,const State &cur,int last,double ret,double discount) -> void {
                    if(depth==H) {
                        if(ret>best.value) { best.value=ret; best.path=candidate; }
                        if(terminal_groups) {
                            const int lane=cur[1] < -LW/2 ? -1 : cur[1] > LW/2 ? 1 : 0;
                            auto &target=by_lane[lane+1];
                            if(ret>target.value) { target.value=ret; target.path=candidate; }
                        }
                        return;
                    }
                    // Nonpositive future reward bounds every completion of this prefix.
                    if(ret<=best.value && (!terminal_groups || std::all_of(by_lane.begin(),by_lane.end(),
                        [&](const Best &target){ return ret<=target.value; }))) return;
                    for(int j=0;j<n_legal;++j) {
                        const int a=legal_idx[j];
                        if(depth==0 && a!=root) continue;
                        State next;
                        bool terminal=false;
                        const double reward=edge(cur.data(),a,last,depth+1,next.data(),terminal);
                        if(!terminal) {
                            if(!std::isfinite(reward) || reward>0.) throw std::runtime_error("Unsound bound");
                            candidate[depth]=a;
                            self(self,depth+1,next,a,ret+discount*reward,discount*C.gamma);
                        }
                    }
                };
                dfs(dfs,0,start,ctx.last_action,0.,1.);
                const bool found=std::isfinite(best.value);
                report("exact",root,99,found ? "feasible" : "no_feasible_6_stage_path",found ? &best.path : nullptr);
            }
            if(terminal_groups) for(int lane=-1;lane<=1;++lane) {
                const auto &best=by_lane[lane+1];
                const bool found=std::isfinite(best.value);
                report("by_terminal_lane",found ? best.path[0] : 0,lane,found ? "feasible" : "no_feasible_6_stage_path",
                       found ? &best.path : nullptr);
            }
        }

        audit_nearest=false;

        if (!feasible) return result.infeasible ? RP_ERR_PLAN_INFEASIBLE : RP_ERR_PLAN_BUDGET;
    }

    std::vector<double> cp_x(H + 1), cp_y(H + 1), cp_yaw(H + 1), cp_v(H + 1);
    cp_x[0] = ego_sd_xy[4];
    cp_y[0] = ego_sd_xy[5];
    cp_yaw[0] = ego_sd_xy[2];
    cp_v[0] = ego_sd_xy[3];
    out.n_actions = H;
    std::copy(result.actions.begin(), result.actions.end(), out.actions);
    for (int d = 1; d <= H; ++d) {
        const auto &state = result.states[d - 1];
        double heading, kappa;
        ref_->sd2xy(state[0], state[1], cp_x[d], cp_y[d], heading, kappa);
        cp_yaw[d] = state[2];
        cp_v[d] = state[3];
    }
    unwrap_angles(cp_yaw.data(), H + 1);
    out.n = n_plan_;

    if (C.shaping == 0 && H == 6) {
        /* 7 控制点贝塞尔参考整形（n = 6） */
        static constexpr double kBinom6[7] = {1.0, 6.0, 15.0, 20.0, 15.0, 6.0, 1.0};
        for (int k = 0; k < n_plan_; ++k) {
            const double tq = cfg_.plan.dt * static_cast<double>(k);
            const double rho = tq / cfg_.plan.T;
            const double om = 1.0 - rho;
            double x = 0.0, y = 0.0, yaw = 0.0, v = 0.0;
            for (int ib = 0; ib <= 6; ++ib) {
                const double w = kBinom6[ib] * std::pow(om, 6 - ib) * std::pow(rho, ib);
                x += w * cp_x[ib];
                y += w * cp_y[ib];
                yaw += w * cp_yaw[ib];
                v += w * cp_v[ib];
            }
            out.plan[k] = {x, y, yaw, v};
        }
    } else {
        std::vector<double> tc(static_cast<size_t>(H + 1));
        for (int i = 0; i <= H; ++i) tc[i] = static_cast<double>(i) * cfg_.plan.stage_T;
        for (int k = 0; k < n_plan_; ++k) {
            const double tq = cfg_.plan.dt * static_cast<double>(k);
            out.plan[k] = {
                linear_interp_extrap(tc.data(), cp_x.data(), H + 1, tq),
                linear_interp_extrap(tc.data(), cp_y.data(), H + 1, tq),
                linear_interp_extrap(tc.data(), cp_yaw.data(), H + 1, tq),
                linear_interp_extrap(tc.data(), cp_v.data(), H + 1, tq)
            };
        }
    }
    // Smoothing can cut a corner into an obstacle. Keep the actual checked
    // substep trajectory in that case. Step zero is the supplied observation.
#ifdef RP_MCTS_OFFLINE_EVAL
    if (offline_sample_probe_)
#endif
    {
        for (int k = 1; k < out.n; ++k) {
            double s, d;
            ref_->xy2sd(out.plan[k].x, out.plan[k].y, s, d);
            if (!violates_constraint(s, d, out.plan[k].yaw, k)) continue;
            replay_points = out.plan;
            std::array<double, 4> state;
            std::copy_n(ego_sd_xy, 4, state.begin());
            int previous = ctx.last_action;
            for (int stage = 0; stage < H; ++stage) {
                bool failed = false;
                const int a = result.actions[stage];
                edge(state.data(), a, previous, stage + 1, state.data(), failed);
                if (failed) return RP_ERR_STATE;
                previous = a;
            }
            if (trace_samples) std::fprintf(stderr, "[SHAPING] t=%.3f raw_substeps=1\n", dbg_t_);
            break;
        }
    }

    if (trace_samples) {
        std::fprintf(stderr, "[MCTS] t=%.3f chosen=%d y_end=%.3f nodes=%d\n", dbg_t_,
                     out.n_actions > 0 ? out.actions[0] : -1, out.plan[out.n - 1].y, nodes_out);
    }
#ifdef RP_MCTS_OFFLINE_EVAL
    if (!offline_sample_probe_ && mcts_trace_enabled()) {
        std::fprintf(stderr, "[LEGACY] t=%.3f chosen=%d y_end=%.3f nodes=%d\n", dbg_t_,
                     out.n_actions > 0 ? out.actions[0] : -1, out.plan[out.n - 1].y, nodes_out);
    }
#endif
    return RP_OK;
}

void LongHorizonPlanner::run_dp(const double ego_sd_xy[6],
                                const double *grid, const double *xs, const double *ys,
                                rp_plan_output &out, int &nodes_out) const {
    const rp_dp_params &D = cfg_.dp;
    const int N = n_plan_;
    constexpr int NL = 3;

    std::vector<double> s_nodes(static_cast<size_t>(N));
    std::vector<double> risk(static_cast<size_t>(N * NL), 0.0);
    for (int k = 0; k < N; ++k) {
        const double tq = cfg_.plan.dt * static_cast<double>(k);
        s_nodes[k] = ego_sd_xy[0] + cfg_.v_des * tq;
        for (int j = 0; j < NL; ++j) {
            double qx, qy, fr, kp;
            ref_->sd2xy(s_nodes[k], D.l_set[j], qx, qy, fr, kp);
            risk[static_cast<size_t>(k * NL + j)] = query_risk(grid, xs, ys, qx, qy);
        }
    }

    std::vector<double> cost(static_cast<size_t>(N * NL), 1e300);
    std::vector<int> parent(static_cast<size_t>(N * NL), 0);
    int j0 = 0;
    double best_d = 1e300;
    for (int j = 0; j < NL; ++j) {
        const double d = std::fabs(D.l_set[j] - ego_sd_xy[1]);
        if (d < best_d) { best_d = d; j0 = j; }
    }
    cost[j0] = 0.0;

    for (int k = 1; k < N; ++k) {
        for (int j = 0; j < NL; ++j) {
            const double Jn = D.w_lat * D.l_set[j] * D.l_set[j] +
                              D.w_risk * risk[static_cast<size_t>(k * NL + j)];
            for (int jp = 0; jp < NL; ++jp) {
                if (std::fabs(D.l_set[j] - D.l_set[jp]) > D.max_step) continue;
                const double Jt = cost[static_cast<size_t>((k - 1) * NL + jp)] +
                                  Jn + (j != jp ? D.w_change : 0.0);
                if (Jt < cost[static_cast<size_t>(k * NL + j)]) {
                    cost[static_cast<size_t>(k * NL + j)] = Jt;
                    parent[static_cast<size_t>(k * NL + j)] = jp;
                }
            }
        }
    }

    std::vector<int> seq(static_cast<size_t>(N), 0);
    double cmin = 1e300;
    for (int j = 0; j < NL; ++j) {
        if (cost[static_cast<size_t>((N - 1) * NL + j)] < cmin) {
            cmin = cost[static_cast<size_t>((N - 1) * NL + j)];
            seq[N - 1] = j;
        }
    }
    for (int k = N - 1; k >= 1; --k) {
        seq[k - 1] = parent[static_cast<size_t>(k * NL + seq[k])];
    }

    const int kt = std::min(N - 1, static_cast<int>(std::llround(D.trigger_time / cfg_.plan.dt)));
    const double target = D.l_set[seq[kt]];
    const double dl = target - ego_sd_xy[1];

    std::vector<double> X(static_cast<size_t>(N)), Y(static_cast<size_t>(N));
    for (int k = 0; k < N; ++k) {
        const double tq = cfg_.plan.dt * static_cast<double>(k);
        double l_s = ego_sd_xy[1];
        if (std::fabs(dl) >= 0.3) {
            const double r = std::min(tq / D.Lc_time, 1.0);
            l_s = ego_sd_xy[1] + dl * (10.0 * r * r * r - 15.0 * r * r * r * r + 6.0 * r * r * r * r * r);
        }
        double fr, kp;
        ref_->sd2xy(s_nodes[k], l_s, X[k], Y[k], fr, kp);
    }
    X[0] = ego_sd_xy[4];
    Y[0] = ego_sd_xy[5];

    std::vector<double> yaw(static_cast<size_t>(N), 0.0);
    for (int k = 0; k < N; ++k) {
        double dx = 0.0, dy = 0.0;
        if (k == 0) { dx = X[1] - X[0]; dy = Y[1] - Y[0]; }
        else if (k == N - 1) { dx = X[N - 1] - X[N - 2]; dy = Y[N - 1] - Y[N - 2]; }
        else { dx = 0.5 * (X[k + 1] - X[k - 1]); dy = 0.5 * (Y[k + 1] - Y[k - 1]); }
        yaw[k] = std::atan2(dy, dx);
    }
    unwrap_angles(yaw.data(), N);

    /* movmean(yaw, 5) */
    out.n = N;
    out.n_actions = 0;
    for (int k = 0; k < N; ++k) {
        const int i0 = std::max(0, k - 2);
        const int i1 = std::min(N - 1, k + 2);
        double ym = 0.0;
        for (int i = i0; i <= i1; ++i) ym += yaw[i];
        ym /= static_cast<double>(i1 - i0 + 1);
        out.plan[k] = {X[k], Y[k], ym, cfg_.v_des};
    }
    nodes_out = N * NL;
}

} // namespace rp_core
