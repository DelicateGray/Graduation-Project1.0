#include "long_horizon_planner.hpp"
#include "early_risk_map.hpp"
#include "rear_vehicle_risk.hpp"
#include "frozen_uct.hpp"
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

#ifdef RP_MCTS_OFFLINE_EVAL
#include "mcts_root_offline.hpp"
#endif

namespace rp_core {

namespace {
constexpr double kPi = 3.14159265358979323846;

/* Report attempted expansions, successful returns and frozen edges separately. */
bool mcts_trace_enabled() {
    static const bool enabled = (std::getenv("RP_MCTS_TRACE") != nullptr);
    return enabled;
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

double sampled_tangent_speed(double previous_x, double previous_y, double x, double y,
                             double heading, double dt) {
    return ((x - previous_x) * std::cos(heading) + (y - previous_y) * std::sin(heading)) / dt;
}

} // namespace

struct RearTraffic {
    // MCTS needs every valid track because a vehicle ahead at the root may
    // fall behind a candidate. DP only stores vehicles behind the root.
    std::vector<std::array<RearVehicleSample, RP_MAX_HORIZON>> tracks;
    double initial_exposure = 0.0;
    // Candidate s starts at the planner's clamped projection. A vehicle may
    // already be longitudinally outside the map when this cycle starts.
    double root_s_offset = 0.0;

    static double projected_half_length(double relative_yaw, const rp_config &cfg) {
        return 0.5 * (cfg.veh.length * std::fabs(std::cos(relative_yaw))
                    + cfg.veh.width * std::fabs(std::sin(relative_yaw)));
    }

    double dp_exposure(int step, double ego_s, double ego_tangent_speed, double relative_yaw,
                       double target_d, const rp_config &cfg) const {
        if (tracks.empty()) return 0.0;
        const double half_length = projected_half_length(relative_yaw, cfg);
        double risk = 0.0;
        for (const auto &track : tracks)
            risk += rear_gap_risk(ego_s, ego_tangent_speed, half_length, target_d, track[step], cfg.lane_width);
        return risk;
    }

    LaneChangeRearRisk lane_change(int step, int root_lane, double ego_s, double ego_d,
                                   double tangent_speed, double yaw, const rp_config &cfg) const {
        LaneChangeRearRisk result;
        const double half_length = projected_half_length(yaw, cfg);
        for (const auto &track : tracks) {
            const auto risk = lane_change_rear_risk(root_lane, ego_s, ego_d, tangent_speed,
                                                    half_length, track[step], cfg.lane_width);
            result.exposure += risk.exposure;
            result.freeze |= risk.freeze;
        }
        return result;
    }

    void add(const rp_polyline &path, const rp_agent_state &agent, const ReferenceLine &ref, double dt,
             double current_x, double current_y) {
        for (int k = 0; k < path.n; ++k) {
            if (!std::isfinite(path.x[k]) || !std::isfinite(path.y[k])) return;
        }
        tracks.emplace_back();
        auto &track = tracks.back();
        const double length = agent.length > 0.0 ? agent.length : 5.0;
        const double width = agent.width > 0.0 ? agent.width : 1.9;
        const bool measured_speed = agent.valid && std::isfinite(agent.vx) && std::isfinite(agent.vy);
        const double initial_vx = measured_speed ? agent.vx : (path.x[1] - current_x) / dt;
        const double initial_vy = measured_speed ? agent.vy : (path.y[1] - current_y) / dt;
        double yaw = agent.valid && std::isfinite(agent.yaw) ? agent.yaw : std::atan2(initial_vy, initial_vx);
        double prev_x = current_x, prev_y = current_y;
        for (int k = 0; k < path.n; ++k) {
            auto &sample = track[k];
            const double x = k == 0 ? current_x : path.x[k];
            const double y = k == 0 ? current_y : path.y[k];
            double heading;
            ref.xy2sd_extended(x, y, sample.s, sample.d, heading);
            double vx = initial_vx, vy = initial_vy;
            if (k > 0) {
                vx = (x - prev_x) / dt;
                vy = (y - prev_y) / dt;
                if (std::hypot(vx, vy) * dt > 1e-4) yaw = std::atan2(vy, vx);
            }
            sample.speed = vx * std::cos(heading) + vy * std::sin(heading);
            sample.half_length = 0.5 * (length * std::fabs(std::cos(yaw-heading))
                                      + width * std::fabs(std::sin(yaw-heading)));
            prev_x = x;
            prev_y = y;
        }
    }
};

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
    intent_ = Intent{};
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
    const int lane = std::max(-1, std::min(1, static_cast<int>(std::llround(ed / cfg_.lane_width))));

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
        lane_is_changed_ = cfg_.mcts.lc_cooldown > 0;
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

    RearTraffic rear;
    const bool use_rear_distance = cfg_.planner_mode == RP_PLANNER_MCTS || cfg_.planner_mode == RP_PLANNER_DP;
    double root_s = es, root_d = ed, root_heading = 0.0;
    if (use_rear_distance) {
        ref_->xy2sd_extended(obs.ego.x, obs.ego.y, root_s, root_d, root_heading);
        rear.root_s_offset = root_s - es;
    }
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
        if (!use_rear_distance) continue;
        double current_x = cur_x, current_y = cur_y;
        if (!obs.agents[i].valid) {
            // A cached prediction can still be live between predictor refreshes.
            vx_buf[0] = p2_cur[2 * i];
            vy_buf[0] = p2_cur[2 * i + 1];
            current_x = linear_interp_extrap(tg.data(), vx_buf.data(), n_plan_ + 1, t_off);
            current_y = linear_interp_extrap(tg.data(), vy_buf.data(), n_plan_ + 1, t_off);
        }
        if (!std::isfinite(current_x) || !std::isfinite(current_y)) continue;
        double s, d, heading;
        ref_->xy2sd_extended(current_x, current_y, s, d, heading);
        // The 2 m alongside band only applies to adjacent lanes. Even a
        // close follower in ego's own lane is excluded from the spatial map.
        const bool same_lane = std::llround(d / cfg_.lane_width) == lane;
        const bool rear_at_root = s < root_s && (same_lane || s < root_s - 2.0);
        if (rear_at_root || cfg_.planner_mode == RP_PLANNER_MCTS)
            rear.add(trajs[i], obs.agents[i], *ref_, cfg_.plan.dt, current_x, current_y);
        if (rear_at_root) trajs[i].n = 0;  // Only the grid uses this view. Collision checks use osx/osy.
    }
    if (cfg_.planner_mode == RP_PLANNER_DP && !rear.tracks.empty()) {
        const double yaw = obs.ego.yaw - root_heading;
        const double speed = obs.ego.vx * std::cos(yaw) - obs.ego.vy * std::sin(yaw);
        rear.initial_exposure = rear.dp_exposure(0, root_s, speed, yaw, root_d, cfg_);
    }

    /* 规划域风险场 */
    const rp_status rst = build_planning_risk_grid(cfg_, obs, *ref_, trajs.data(), nv_use_,
                                                   grid_.data(), xs_.data(), ys_.data());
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
        // Consume the preceding plan exactly once. The new observation, not
        // a planned displacement, decides whether the manoeuvre has begun.
        const Intent prev = intent_;
        intent_ = Intent{};
        const int dir = prev.target - prev.origin;
        const double yaw_err = obs.ego.yaw - root_heading;
        const double lateral_v = obs.ego.vx * std::sin(yaw_err) + obs.ego.vy * std::cos(yaw_err);
        const double offset = ed - prev.origin * cfg_.lane_width;
        // C. Evaluate all three lanes on this observation and the SAME
        // time-aligned P2 snapshot as the collision model. Lane index = id + 1.
        struct Pressure { double observed = 0.0, predicted = 0.0; };
        std::array<Pressure,3> pressure{};
        const double ve = obs.ego.vx * std::cos(yaw_err) - obs.ego.vy * std::sin(yaw_err);
        for (int i = 0; i < nv_use_; ++i) {
            const auto &car = obs.agents[i];
            if (!active[i] || !car.valid) continue;
            double s0, d0, h0;
            ref_->xy2sd_extended(car.x, car.y, s0, d0, h0);
            const double half = 0.5 * (cfg_.veh.length + (car.length > 0.0 ? car.length : 5.0));
            const double g0 = s0 - root_s - half;
            // Side and rear traffic still participate in the original checks.
            if (!(g0 > 0.0)) continue;
            const double denom = std::max(g0, 1e-6);
            const double band = 0.5 * (cfg_.veh.width + (car.width > 0.0 ? car.width : 1.9)) + 0.30;
            const double vi = car.vx * std::cos(car.yaw - h0);
            const double consumed = std::min(1.0, cfg_.plan.T * std::max(0.0, ve - vi) / denom);
            for (int l = -1; l <= 1; ++l) {
                if (std::fabs(d0 - l * cfg_.lane_width) < band) {
                    auto &p = pressure[l + 1];
                    p.observed = std::max(p.observed, consumed);
                }
            }
            for (int k = 1; k < n_plan_; ++k) {
                const size_t idx = static_cast<size_t>(k * nv_use_ + i);
                double sp, dp, hp;
                ref_->xy2sd_extended(osx[idx], osy[idx], sp, dp, hp);
                const double projected = sp - root_s - ve * (k * cfg_.plan.dt) - half;
                const double used = std::min(1.0, std::max(0.0, 1.0 - projected / denom));
                for (int l = -1; l <= 1; ++l) {
                    if (std::fabs(dp - l * cfg_.lane_width) < band) {
                        auto &p = pressure[l + 1];
                        p.predicted = std::max(p.predicted, used);
                    }
                }
            }
        }
        const auto &cur = pressure[lane + 1];
        auto gain = [&](int target) -> double {
            if (target == lane || target < -1 || target > 1) return 0.0;
            const auto &tar = pressure[target + 1];
            return std::max(0.0, std::min(cur.observed, cur.predicted)
                                  - std::max(tar.observed, tar.predicted));
        };
        // D: the target must be worse under both estimates, even if the
        // current lane uses the higher estimate. All original edges remain legal.
        const auto disadvantage = [&](int direction) {
            const int target = lane + direction;
            if (target < -1 || target > 1) return 0.0;
            const auto &tar = pressure[target + 1];
            return std::max(0.0, std::min(tar.observed, tar.predicted)
                               - std::max(cur.observed, cur.predicted));
        };
        constexpr double direction_weight = 200.0;
        for (const int direction : {-1, 1})
            ctx.direction_cost[direction + 1] = direction_weight * disadvantage(direction);
        const bool fresh = prev.count > 0 && obs.t > prev.time
            && obs.t - prev.time <= cfg_.plan.period + 1e-5;
        const bool same_lane = fresh && prev.origin == lane && !ctx.lane_locked;
        if (same_lane && last_act == 1 && prev.sequence[0] == 1 &&
            prev.first_stage >= 1 && prev.first_stage <= 2 && dir != 0 &&
            dir * offset > 0.10 && dir * lateral_v > 0.15) {
            ctx.continuation_dir = dir;
            ctx.discount = 62.5 * std::min(prev.gain, gain(prev.target));
        }
        plan_status = run_mcts(ego_sd_xy, os, od, boxes, active, rear, grid_.data(), xs_.data(), ys_.data(), ctx, out, nodes_out);
        if (plan_status == RP_ERR_PLAN_INFEASIBLE || plan_status == RP_ERR_PLAN_BUDGET) {
            make_emergency_brake_reference(obs, cfg_, out);
        } else if (plan_status != RP_OK) {
            return plan_status;
        }
        semantic_control_seq_ = (out.n_actions > 0) ? out.actions[0] : -1;
        if (plan_status == RP_OK && out.n_actions > 0 && out.n_actions <= RP_MAX_ACTIONS) {
            intent_.time = obs.t;
            intent_.origin = intent_.target = lane;
            intent_.count = out.n_actions;
            std::copy_n(out.actions, out.n_actions, intent_.sequence.begin());
            for (int j = 0; j < out.n_actions; ++j) {
                int direction = kLat[out.actions[j]];
                if (!direction) continue;
                intent_.first_stage = j + 1;
                intent_.target = lane + direction;
                intent_.gain = gain(intent_.target);  // also on the first, undiscounted planning cycle
                break;
            }
        }
        if (mcts_trace_enabled()) {
            unsigned selected_mask = 0;
            for (int i = 0; i < out.n_actions; ++i) {
                const int side = kLat[out.actions[i]];
                if (side != 0) selected_mask |= (side > 0 ? 1u : 2u);
            }
            const double debit = ((selected_mask & 1u) ? ctx.direction_cost[2] : 0.0) +
                                 ((selected_mask & 2u) ? ctx.direction_cost[0] : 0.0);
            std::fprintf(stderr, "[PENALTY_D] t=%.3f lane=%d l_obs=%.12f l_pred=%.12f m_obs=%.12f m_pred=%.12f "
                         "r_obs=%.12f r_pred=%.12f D_left=%.12f D_right=%.12f mask=%u debit=%.12f\n",
                         obs.t, lane, pressure[2].observed, pressure[2].predicted,
                         pressure[1].observed, pressure[1].predicted, pressure[0].observed, pressure[0].predicted,
                         disadvantage(1), disadvantage(-1), selected_mask, debit);
            const int chosen = semantic_control_seq_;
            const bool used = ctx.discount > 0.0 && ((chosen == 4 && ctx.continuation_dir == 1)
                           || (chosen == 7 && ctx.continuation_dir == -1));
            const Pressure tar = (same_lane && dir) ? pressure[prev.target+1] : Pressure{};
            std::fprintf(stderr, "[INTENT_C] t=%.3f lane=%d lock=%d previous=%d origin=%d dir=%d stage=%d "
                       "offset=%.10f vd=%.10f eligible=%d selected=%d applied=%d "
                       "cur_obs=%.12f cur_pred=%.12f tar_obs=%.12f tar_pred=%.12f "
                       "gain_prev=%.12f gain_cur=%.12f discount=%.12f\n",
                       obs.t, lane, int(ctx.lane_locked), last_act, prev.origin, dir, prev.first_stage,
                       offset, lateral_v, ctx.continuation_dir, chosen, int(used),
                       cur.observed, cur.predicted, tar.observed, tar.predicted,
                       same_lane ? prev.gain : 0.0, same_lane ? gain(prev.target) : 0.0, ctx.discount);
        }
    } else if (cfg_.planner_mode == RP_PLANNER_IDM_MOBIL || cfg_.planner_mode == RP_PLANNER_FRENET) {
        const bool feasible = plan_traffic_baseline(cfg_, *ref_, obs, trajs, mobil_target_lane_,
                                                     mobil_changing_, out, nodes_out);
        if (!feasible) {
            make_emergency_brake_reference(obs, cfg_, out);
            plan_status = RP_ERR_PLAN_BUDGET;  // No feasible sampled trajectory.
        }
        semantic_control_seq_ = -1;
    } else if (cfg_.planner_mode == RP_PLANNER_DP) {
        run_dp(ego_sd_xy, rear, grid_.data(), xs_.data(), ys_.data(), out, nodes_out);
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
        if (!rear.tracks.empty()) {
            if (k == 0) {
                risk_sum += rear.initial_exposure;
            } else {
                const auto &point = out.plan[k];
                double s, d, heading;
                ref_->xy2sd_extended(point.x, point.y, s, d, heading);
                const double yaw = point.yaw - heading;
                const auto &previous = out.plan[k - 1];
                const double tangent_speed = sampled_tangent_speed(previous.x, previous.y, point.x, point.y,
                                                                    heading, cfg_.plan.dt);
                if (cfg_.planner_mode == RP_PLANNER_DP)
                    risk_sum += rear.dp_exposure(k, s, tangent_speed, yaw, d, cfg_);
                else
                    risk_sum += rear.lane_change(k, lane, s, d, tangent_speed, yaw, cfg_).exposure;
            }
        }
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
                                  const RearTraffic &rear,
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
    const bool trace_samples = mcts_trace_enabled();
    int rear_speed_frozen = 0;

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
    MctsState initial;
    std::copy_n(ego_sd_xy, 4, initial.pose.begin());
    auto edge = [&](const MctsState &input, int a, int parent_act, int depth,
                    MctsState &output, bool &term_out) -> double {
        MctsState candidate = input;
        auto &x = candidate.pose;
        const double d_tgt = (ctx.root_lane + kLat[a]) * LW;
        // Each action takes its starting state from its parent in the tree.
        // CK, CL and CR all have zero longitudinal increment.
        const double target_v = x[3] + static_cast<double>(kLon[a]) * C.dv_cmd;
        const double v_cmd = std::min(std::max(target_v, 0.0), C.v_max);
        double risk_exposure = 0.0;
        // Risk exposure counts the root once, then each 50 ms sample once.
        if (C.use_risk && depth == 1)
            risk_exposure = query_risk(grid, xs, ys, ego_sd_xy[4], ego_sd_xy[5]);
        term_out = false;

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

            const int g = (depth - 1) * M + m; /* 0-based index into n_plan_ */
            if (violates_constraint(x[0], x[1], x[2], g)) {
                term_out = true;
                output = candidate;
                return C.collision; // A failed simulation never contributes to Value.
            }
            const bool outside_root_lane = std::llround(x[1] / LW) != ctx.root_lane;
            if (C.use_risk || replay_points || outside_root_lane) {
                double xw, yw, heading, kappa;
                ref_->sd2xy(x[0], x[1], xw, yw, heading, kappa);
                const double yaw = x[2] - heading;
                if (outside_root_lane) {
                    // Match the velocity used to recheck the published reference.
                    const double previous_x = g == 1 ? ego_sd_xy[4] : rx;
                    const double previous_y = g == 1 ? ego_sd_xy[5] : ry;
                    const double tangent_speed = sampled_tangent_speed(previous_x, previous_y, xw, yw, heading, dt);
                    const auto risk = rear.lane_change(g, ctx.root_lane, x[0] + rear.root_s_offset,
                                                       x[1], tangent_speed, yaw, cfg_);
                    if (risk.freeze) {
                        term_out = true;
                        output = candidate;
                        ++rear_speed_frozen;
                        // As for collisions, this marker never enters the parent's Value.
                        return -C.w_risk * risk.exposure;
                    }
                    if (C.use_risk) risk_exposure += risk.exposure;
                }
                if (C.use_risk) {
                    risk_exposure += query_risk(grid, xs, ys, xw, yw);
                }
                if (replay_points) replay_points[g] = {xw, yw, x[2], x[3]};
            }
        }
        // Each direction is charged only at its first occurrence in THIS
        // candidate. Divide out the search discount so the root-level cost
        // stays 200*D at any depth, including after intervening CK stages.
        double direction_penalty = 0.0;
        const int direction = kLat[a];
        if (direction != 0 && ctx.direction_cost[direction + 1] > 0.0) {
            const unsigned bit = direction > 0 ? 1u : 2u;
            if (!(candidate.charged_directions & bit)) {
                candidate.charged_directions |= bit;
                direction_penalty = ctx.direction_cost[direction + 1] / std::pow(C.gamma, depth - 1);
            }
        }
        output = candidate;
        const double dv = x[3] - cfg_.v_des;
        const double Re = -C.w_speed * dv * dv;
        double reference_cost = 0.0;
        if (C.use_lane) {
            const double lateral_error = x[1] - cfg_.ref_lane_y;
            reference_cost = C.w_lane * lateral_error * lateral_error;
        }
        double Rf = 0.0;
        if (C.use_comfort && parent_act >= 0 && parent_act != a) {
            const bool chLat = (kLat[parent_act] != kLat[a]);
            const bool chLon = (kLon[parent_act] != kLon[a]);
            if (chLat && chLon) Rf = C.comfort[0];
            else if (chLon) Rf = C.comfort[1];
            else if (chLat) {
                // All substep feasibility checks above, and every other
                // edge reward including the ordinary gamma discount, remain intact.
                const bool continuing = depth == 1 && parent_act == 1 &&
                    ((a == 4 && ctx.continuation_dir == 1) ||
                     (a == 7 && ctx.continuation_dir == -1));
                Rf = C.comfort[2] + (continuing ? ctx.discount : 0.0);
            }
        }
        return (C.use_risk ? -C.w_risk * risk_exposure : 0.0) + Re + Rf - reference_cost - direction_penalty;
    };

    int budget = C.iterations;
#ifdef RP_MCTS_OFFLINE_EVAL
    if (const char *setting = std::getenv("RP_MCTS_OFFLINE_BUDGET")) {
        char *end = nullptr;
        errno = 0;
        const long value = std::strtol(setting, &end, 10);
        if (errno == ERANGE || end == setting || *end || value < 0 || value > std::numeric_limits<int>::max())
            return RP_ERR_ARG;
        budget = static_cast<int>(value);
    }
#endif
    const auto result = frozen_uct_search(initial, ctx.last_action, legal_idx, n_legal, H, budget,
                                          C.gamma, C.c_uct, C.uct_scale, rng_, edge, !C.legacy_mean_output, 1);
    nodes_out = result.nodes;
    if (result.numeric_error) return RP_ERR_DIVERGED;
    const bool feasible = !result.actions.empty();
    if (trace_samples) {
        if (result.sequence_proven) {
            std::fprintf(stderr, "[BOUNDS] t=%.3f status=sequence_proven lower=%.17g upper=%.17g "
                         "witness_J=%.17g ck_J=%.17g proof_edges=%lld\n", dbg_t_, result.value,
                         result.value, result.witness_value, result.baseline_value, result.proof_edges);
        }
        std::fprintf(stderr, "[UCT] t=%.3f status=%s decision=%d decision_J=%.17g "
                     "iterations=%d budget=%d successful=%d frozen=%d nodes=%d rear_speed_frozen=%d\n",
                     dbg_t_, feasible ? "feasible" : result.infeasible ? "infeasible" : "budget",
                     feasible ? result.actions.front() : -1, result.value, result.iterations,
                     budget, result.successful, result.frozen, nodes_out, rear_speed_frozen);
        for (int k = 0; k < n_legal; ++k) {
            const int a = legal_idx[k];
            std::fprintf(stderr, "  a=%d attempts=%d samples=%d mean=%.12g\n", a,
                         result.root_visits[a], result.root_samples[a], result.root_mean[a]);
        }
    }
#ifdef RP_MCTS_OFFLINE_EVAL
    double sampled_x = 0.0, sampled_y = 0.0, heading = 0.0, kappa = 0.0;
    if (feasible) ref_->sd2xy(result.states.back().pose[0], result.states.back().pose[1],
                              sampled_x, sampled_y, heading, kappa);
    evaluate_mcts_roots_offline(dbg_t_, ctx.root_lane, ctx.last_action, ctx.lane_locked,
                                H, legal_idx, n_legal, initial, C.gamma, result.actions, result.value,
                                result.infeasible, sampled_y, edge);
#endif
    if (!feasible) return result.infeasible ? RP_ERR_PLAN_INFEASIBLE : RP_ERR_PLAN_BUDGET;

    std::vector<double> cp_x(H + 1), cp_y(H + 1), cp_yaw(H + 1), cp_v(H + 1);
    cp_x[0] = ego_sd_xy[4];
    cp_y[0] = ego_sd_xy[5];
    cp_yaw[0] = ego_sd_xy[2];
    cp_v[0] = ego_sd_xy[3];
    out.n_actions = H;
    std::copy(result.actions.begin(), result.actions.end(), out.actions);
    for (int d = 1; d <= H; ++d) {
        const auto &state = result.states[d - 1].pose;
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
    // Smoothing may cut into an obstacle or enter a lane earlier than the
    // checked rollout. In either case publish its checked substeps instead.
    {
        for (int k = 1; k < out.n; ++k) {
            double s, d;
            ref_->xy2sd(out.plan[k].x, out.plan[k].y, s, d);
            bool unsafe = violates_constraint(s, d, out.plan[k].yaw, k);
            if (!unsafe && std::llround(d / LW) != ctx.root_lane) {
                double heading;
                ref_->xy2sd_extended(out.plan[k].x, out.plan[k].y, s, d, heading);
                const auto &previous = out.plan[k - 1];
                const double tangent_speed = sampled_tangent_speed(previous.x, previous.y, out.plan[k].x,
                                                                    out.plan[k].y, heading, cfg_.plan.dt);
                unsafe = rear.lane_change(k, ctx.root_lane, s, d, tangent_speed,
                                          out.plan[k].yaw - heading, cfg_).freeze;
            }
            if (!unsafe) continue;
            replay_points = out.plan;
            MctsState state = initial;
            int previous = ctx.last_action;
            for (int stage = 0; stage < H; ++stage) {
                bool failed = false;
                const int a = result.actions[stage];
                edge(state, a, previous, stage + 1, state, failed);
                if (failed) return RP_ERR_STATE;
                previous = a;
            }
            if (trace_samples) std::fprintf(stderr, "[SHAPING] t=%.3f raw_substeps=1\n", dbg_t_);
            break;
        }
    }

    if (trace_samples) {
        std::fprintf(stderr, "[MCTS] t=%.3f chosen=%d y_end=%.3f nodes=%d actions=", dbg_t_,
                     out.n_actions > 0 ? out.actions[0] : -1, out.plan[out.n - 1].y, nodes_out);
        for (int i = 0; i < out.n_actions; ++i) std::fprintf(stderr, i ? ",%d" : "%d", out.actions[i]);
        std::fputc('\n', stderr);
    }
    return RP_OK;
}

void LongHorizonPlanner::run_dp(const double ego_sd_xy[6], const RearTraffic &rear,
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
            const double tangent_speed = cfg_.v_des * (1.0 - kp * D.l_set[j]);
            risk[static_cast<size_t>(k * NL + j)] = query_risk(grid, xs, ys, qx, qy)
                + rear.dp_exposure(k, s_nodes[k] + rear.root_s_offset, tangent_speed, 0.0, D.l_set[j], cfg_);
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
