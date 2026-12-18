#include "metrics.hpp"
#include "vehicle_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <numeric>

namespace rp_sim {

namespace {
constexpr double kPi = 3.14159265358979323846;
inline double qnan() { return std::numeric_limits<double>::quiet_NaN(); }

using rp_geometry::Vec2;

double point_seg_dist(const Vec2 &p, const Vec2 &a, const Vec2 &b) {
    const double abx = b.x - a.x, aby = b.y - a.y;
    const double den = std::max(abx * abx + aby * aby, 1e-12);
    const double t = std::max(0.0, std::min(1.0, ((p.x - a.x) * abx + (p.y - a.y) * aby) / den));
    return std::hypot(p.x - (a.x + t * abx), p.y - (a.y + t * aby));
}

bool obb_dist(double ax, double ay, double ayaw, double alen, double awid,
              double bx, double by, double byaw, double blen, double bwid,
              double &dist_out) {
    const rp_geometry::VehicleBox a(ax, ay, ayaw, alen, awid);
    const rp_geometry::VehicleBox b(bx, by, byaw, blen, bwid);
    if (rp_geometry::overlap(a, b)) {
        dist_out = 0.0;
        return true;
    }
    Vec2 Pa[4], Pb[4];
    a.corners(Pa);
    b.corners(Pb);
    double d = 1e300;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            d = std::min(d, point_seg_dist(Pa[i], Pb[j], Pb[(j + 1) & 3]));
            d = std::min(d, point_seg_dist(Pb[i], Pa[j], Pa[(j + 1) & 3]));
        }
    }
    dist_out = d;
    return false;
}

std::vector<double> movmean3(const std::vector<double> &v) {
    const size_t n = v.size();
    std::vector<double> out(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const size_t i0 = (i > 0) ? (i - 1) : 0;
        const size_t i1 = std::min(n - 1, i + 1);
        double acc = 0.0;
        for (size_t k = i0; k <= i1; ++k) acc += v[k];
        out[i] = acc / static_cast<double>(i1 - i0 + 1);
    }
    return out;
}

std::vector<double> gradient_1d(const std::vector<double> &y, const std::vector<double> &t) {
    const size_t n = y.size();
    std::vector<double> g(n, 0.0);
    if (n < 2) return g;
    g[0] = (y[1] - y[0]) / std::max(t[1] - t[0], 1e-9);
    for (size_t i = 1; i + 1 < n; ++i) {
        g[i] = (y[i + 1] - y[i - 1]) / std::max(t[i + 1] - t[i - 1], 1e-9);
    }
    g[n - 1] = (y[n - 1] - y[n - 2]) / std::max(t[n - 1] - t[n - 2], 1e-9);
    return g;
}

void fmt_num(std::FILE *fp, double v, const char *fmt = "%.6g") {
    if (!std::isfinite(v)) std::fprintf(fp, "NaN");
    else std::fprintf(fp, fmt, v);
}

} // namespace

RunMetrics compute_run_metrics(const CaseConfig &cc,
                               const std::string &plant_name,
                               const std::vector<StepSample> &trace,
                               double t_end,
                               double wall_s,
                               double cutin_t,
                               const std::string &err_msg) {
    RunMetrics m;
    m.name = cc.name;
    m.chapter = cc.chapter;
    m.scenario = cc.scenario_label;
    m.method = cc.method;
    m.plant = plant_name;
    m.run_id = cc.run_id;
    m.tier = cc.tier;
    m.mu = cc.mu;
    m.v0_kmh = cc.scenario.ego_v0 * 3.6;
    m.t_end = t_end;
    m.wall_s = wall_s;
    m.cutin_t = cutin_t;
    m.min_gap_m = qnan();
    m.min_thw_s = qnan();
    m.t_goal_s = qnan();
    m.h_min = qnan();
    m.h_neg_s = qnan();
    m.cbf_res_min = qnan();
    m.rnorm_max = qnan();
    m.risk_exposure = qnan();
    m.plan_risk_exposure = qnan();
    m.mpc_ms_mean = qnan();
    m.mpc_ms_max = qnan();
    m.mpc_ms_p95 = qnan();
    m.ctrl_ms_mean = qnan();
    m.ctrl_ms_p95 = qnan();
    m.ctrl_ms_max = qnan();
    m.sqp_mean = qnan();
    m.plan_ms_mean = qnan();
    m.plan_ms_max = qnan();
    m.plan_risk_mean = qnan();
    m.pred_ms_mean = qnan();

    if (!err_msg.empty() || trace.empty()) {
        m.error = true;
        m.error_message = err_msg.empty() ? "空仿真日志" : err_msg;
        return m;
    }

    const size_t N = trace.size();
    const double Le = cc.rp_cfg.veh.length;
    const double We = cc.rp_cfg.veh.width;
    const double ttc_cap = 10.0;
    const double ttc_tet = 2.0;
    const double goal_dx = 250.0;

    std::vector<double> ts(N), X(N), Y(N), yaw(N), vx(N), vy(N), r(N), vwx(N);
    for (size_t k = 0; k < N; ++k) {
        const auto &e = trace[k].ego;
        if (!std::isfinite(e.x) || !std::isfinite(e.y) || !std::isfinite(e.yaw) ||
            !std::isfinite(e.vx) || !std::isfinite(e.vy) || !std::isfinite(e.r)) {
            m.error = true;
            m.error_message = "存在非有限自车状态";
            return m;
        }
        ts[k] = trace[k].t;
        X[k] = e.x;
        Y[k] = e.y;
        yaw[k] = e.yaw;
        vx[k] = e.vx;
        vy[k] = e.vy;
        r[k] = e.r;
        vwx[k] = e.vx * std::cos(e.yaw) - e.vy * std::sin(e.yaw);
    }

    /* 1. 间距、OBB 碰撞、TTC、TET、THW、越界 */
    bool col_obb = false;
    double dmin = 1e300;
    double ttc_min = ttc_cap;
    double thw_min = 1e300;
    std::vector<bool> tet_mask(N, false);

    for (size_t i = 0; i < RP_MAX_AGENTS; ++i) {
        if (i < cc.scenario.actors.size() && cc.scenario.actors[i].is_parked()) continue;
        bool any_active = false;
        for (size_t k = 0; k < N; ++k) {
            if (trace[k].obs.agents[i].valid) { any_active = true; break; }
        }
        if (!any_active) continue;

        const double Lo = (i < cc.scenario.actors.size()) ? cc.scenario.actors[i].len : 5.0;
        const double Wo = (i < cc.scenario.actors.size()) ? cc.scenario.actors[i].width : 1.9;

        std::vector<std::pair<double, size_t>> cands;
        cands.reserve(N);
        for (size_t k = 0; k < N; ++k) {
            const auto &ag = trace[k].obs.agents[i];
            if (!ag.valid) continue;
            const double dx = ag.x - X[k];
            const double dy = ag.y - Y[k];
            const double lower = std::hypot(dx, dy) - 0.5 * (std::hypot(Le, We) + std::hypot(Lo, Wo));
            cands.emplace_back(lower, k);

            const double vo = ag.vx * std::cos(ag.yaw);
            const bool lat = (std::fabs(dy) < 0.5 * (We + Wo) + 0.3) && (dx > 0.0);
            const double gap = dx - 0.5 * (Le + Lo);
            if (lat) {
                const double clos = vwx[k] - vo;
                if (clos > 0.01) {
                    const double ttc = std::max(gap, 0.0) / clos;
                    if (ttc < ttc_min) ttc_min = ttc;
                    if (ttc < ttc_tet) tet_mask[k] = true;
                }
                if (gap > 0.0) {
                    const double thw = gap / std::max(vwx[k], 0.1);
                    if (thw < thw_min) thw_min = thw;
                }
            }
        }
        if (!col_obb && !cands.empty()) {
            std::sort(cands.begin(), cands.end());
            for (const auto &pr : cands) {
                if (pr.first > dmin) break;
                const auto &ag = trace[pr.second].obs.agents[i];
                double dd = 0.0;
                if (obb_dist(X[pr.second], Y[pr.second], yaw[pr.second], Le, We,
                             ag.x, ag.y, ag.yaw, Lo, Wo, dd)) {
                    col_obb = true;
                    dmin = 0.0;
                    break;
                }
                if (dd < dmin) dmin = dd;
            }
        }
    }

    double tet_s = 0.0;
    for (size_t k = 0; k + 1 < N; ++k) {
        if (tet_mask[k]) tet_s += (ts[k + 1] - ts[k]);
    }
    const bool early = t_end < cc.rp_cfg.stop_time - 0.1;
    m.collision_obb = col_obb;
    m.stopped_early = early;
    m.collision = col_obb || early;
    if (dmin < 1e200) m.min_gap_m = dmin;
    m.min_ttc_s = ttc_min;
    m.tet_s = tet_s;
    if (thw_min < 1e200) m.min_thw_s = thw_min;

    bool offroad = false;
    double max_abs_y = 0.0;
    for (size_t k = 0; k < N; ++k) {
        if (std::fabs(Y[k]) > max_abs_y) max_abs_y = std::fabs(Y[k]);
        const rp_geometry::VehicleBox ego(X[k], Y[k], yaw[k], Le, We);
        if (ego.outside_straight_road(cc.rp_cfg.road_half_w)) offroad = true;
    }
    m.offroad = offroad;
    m.max_abs_y = max_abs_y;

    /* 2. 控制域 CBF / 风险 */
    double h_min = 1e300, h_neg_s = 0.0, cbf_min = 1e300, rnorm_max = -1e300, r_exp = 0.0;
    bool has_ctl_risk = false;
    for (size_t k = 0; k < N; ++k) {
        const auto &d = trace[k].diag;
        if (std::isfinite(d.ctl_p0[14]) && d.ctl_p0[14] > 0.0 && std::isfinite(d.rnorm_max)) {
            has_ctl_risk = true;
            if (d.h_min < h_min) h_min = d.h_min;
            if (d.cbf_res_min < cbf_min) cbf_min = d.cbf_res_min;
            if (d.rnorm_max > rnorm_max) rnorm_max = d.rnorm_max;
            if (k + 1 < N) {
                const double dt = ts[k + 1] - ts[k];
                if (d.h_min < 0.0) h_neg_s += dt;
                const auto &next = trace[k + 1].diag;
                if (std::isfinite(next.ctl_p0[14]) && next.ctl_p0[14] > 0.0 && std::isfinite(next.rnorm_max))
                    r_exp += 0.5 * dt * (d.rnorm_max + next.rnorm_max);
            }
        }
    }
    if (has_ctl_risk) {
        m.h_min = h_min;
        m.h_neg_s = h_neg_s;
        m.cbf_res_min = cbf_min;
        m.rnorm_max = rnorm_max;
        m.risk_exposure = r_exp;
    }

    /* 3. 规划域风险暴露 (0.1 s 采样点梯形积分) */
    if (N >= 2) {
        rp_risk_params raw_pr = cc.rp_cfg.prisk;
        raw_pr.normalize_max = 0;
        std::vector<double> pr_t, pr_v;
        for (size_t k = 0; k < N; ++k) {
            if (!trace[k].has_p2 || (!pr_t.empty() && ts[k] - pr_t.back() < 0.1 - 1e-9)) continue;
            double total_r = 0.0;
            for (int i = 0; i < RP_PREDICTION_AGENTS; ++i) {
                if (!trace[k].obs.agents[i].valid) continue;
                rp_polyline tr{};
                tr.n = std::min(cc.rp_cfg.plan.N, RP_MAX_PRED);
                tr.x[0] = trace[k].obs.agents[i].x;
                tr.y[0] = trace[k].obs.agents[i].y;
                for (int j = 1; j < tr.n; ++j) {
                    const int offset = (j - 1) * (2 * RP_PREDICTION_AGENTS) + 2 * i;
                    tr.x[j] = trace[k].prediction[offset];
                    tr.y[j] = trace[k].prediction[offset + 1];
                }
                total_r += rp_risk_eval_one(&raw_pr, &tr, X[k], Y[k]);
            }
            pr_t.push_back(ts[k]);
            pr_v.push_back(total_r);
        }
        if (pr_t.size() >= 2) {
            double acc = 0.0;
            for (size_t i = 0; i + 1 < pr_t.size(); ++i) {
                acc += 0.5 * (pr_t[i + 1] - pr_t[i]) * (pr_v[i] + pr_v[i + 1]);
            }
            m.plan_risk_exposure = acc;
        }
    }

    /* 4. 效率、行为与舒适性 */
    m.dx_m = X.back() - X.front();
    m.v_end_kmh = vx.back() * 3.6;
    m.v_mean_kmh = (std::accumulate(vx.begin(), vx.end(), 0.0) / static_cast<double>(N)) * 3.6;
    for (size_t k = 0; k < N; ++k) {
        if (X[k] - X.front() >= goal_dx) {
            m.t_goal_s = ts[k] - ts.front();
            break;
        }
    }

    int prev_ln = static_cast<int>(std::llround(Y[0] / cc.rp_cfg.lane_width));
    double last_chg_t = -1e9;
    int lc_cnt = 0;
    for (size_t k = 1; k < N; ++k) {
        const int ln = static_cast<int>(std::llround(Y[k] / cc.rp_cfg.lane_width));
        if (ln != prev_ln) {
            if (ts[k] - last_chg_t > 0.5) {
                ++lc_cnt;
                last_chg_t = ts[k];
            }
            prev_ln = ln;
        }
    }
    m.lane_changes = lc_cnt;

    double dmax_rad = 0.0;
    for (size_t k = 0; k < N; ++k) {
        dmax_rad = std::max(dmax_rad, std::fabs(trace[k].ctrl.u[0]));
    }
    m.delta_max_deg = dmax_rad * 180.0 / kPi;

    if (N >= 2) {
        auto dvx = gradient_1d(vx, ts);
        auto dvy = gradient_1d(vy, ts);
        std::vector<double> ax_raw(N), ay_raw(N);
        for (size_t k = 0; k < N; ++k) {
            ax_raw[k] = dvx[k] - vy[k] * r[k];
            ay_raw[k] = dvy[k] + vx[k] * r[k];
        }
        auto ax = movmean3(ax_raw);
        auto ay = movmean3(ay_raw);
        double ax_m = 0.0, ay_m = 0.0;
        for (size_t k = 0; k < N; ++k) {
            ax_m = std::max(ax_m, std::fabs(ax[k]));
            ay_m = std::max(ay_m, std::fabs(ay[k]));
        }
        m.ax_max = ax_m;
        m.ay_max = ay_m;

        double j2_sum = 0.0, dt_sum = 0.0;
        for (size_t k = 0; k + 1 < N; ++k) {
            const double dt = ts[k + 1] - ts[k];
            if (dt > 1e-9) {
                const double j = (ax[k + 1] - ax[k]) / dt;
                j2_sum += j * j * dt;
                dt_sum += dt;
            }
        }
        if (dt_sum > 0.0) m.jerk_rms = std::sqrt(j2_sum / dt_sum);
    }

    /* 5. 计算性能统计 */
    std::vector<double> cpus, ctrl_ms, pred_ms, plan_ms, plan_r;
    double sqp_sum = 0.0, slack_max = 0.0;
    int prev_a0 = -999, switches = 0;
    for (size_t k = 0; k < N; ++k) {
        const auto &d = trace[k].diag;
        if (d.solver_status != RP_SOLVER_NOT_RUN) {
            ++m.solver_attempts;
            if (d.solver_status != 0) ++m.solver_nonzero;
            if (std::isfinite(d.solve_time_ms) && d.solve_time_ms >= 0.0) cpus.push_back(d.solve_time_ms);
            sqp_sum += static_cast<double>(d.sqp_iter);
        }
        const auto &command = trace[k].control_state;
        if (std::isfinite(d.t_ctrl_ms) && d.t_ctrl_ms > 0.0) {
            ctrl_ms.push_back(d.t_ctrl_ms);
            if (d.t_ctrl_ms > 25.0) ++m.ctrl_over_25ms_frames;
            if (d.t_ctrl_ms > 1000.0 * cc.rp_cfg.mpc.Ts) ++m.ctrl_over_period_frames;
        }
        if (command.source == RP_CONTROL_FAULT_STOP) ++m.fault_stop_frames;
        if (command.source == RP_CONTROL_LEAD_BRAKE) ++m.lead_brake_frames;
        if (command.source == RP_CONTROL_PLAN_BRAKE) ++m.plan_brake_frames;
        if (command.holding) ++m.holding_frames;
        if (std::isfinite(d.slack) && d.slack > slack_max) slack_max = d.slack;
        if (std::isfinite(d.t_pred_ms) && d.t_pred_ms > 0.0) pred_ms.push_back(d.t_pred_ms);
        if (d.replanned) {
            plan_ms.push_back(d.t_risk_ms + d.t_plan_ms);
            plan_r.push_back(trace[k].plan.risk_cost);
            if (trace[k].plan.n_actions > 0) {
                const int a0 = trace[k].plan.actions[0];
                if (prev_a0 != -999 && a0 != prev_a0) ++switches;
                prev_a0 = a0;
            }
        }
    }
    if (!cpus.empty()) {
        std::sort(cpus.begin(), cpus.end());
        m.mpc_ms_mean = std::accumulate(cpus.begin(), cpus.end(), 0.0) / static_cast<double>(cpus.size());
        m.mpc_ms_max = cpus.back();
        const size_t p95 = std::min(cpus.size() - 1, static_cast<size_t>(std::ceil(0.95 * cpus.size())) - 1);
        m.mpc_ms_p95 = cpus[p95];
    }
    m.sqp_mean = m.solver_attempts ? sqp_sum / m.solver_attempts : qnan();
    if (!ctrl_ms.empty()) {
        std::sort(ctrl_ms.begin(), ctrl_ms.end());
        m.ctrl_ms_mean = std::accumulate(ctrl_ms.begin(), ctrl_ms.end(), 0.0) / ctrl_ms.size();
        m.ctrl_ms_p95 = ctrl_ms[static_cast<size_t>(std::ceil(0.95 * ctrl_ms.size())) - 1];
        m.ctrl_ms_max = ctrl_ms.back();
    }
    m.infeasible_ratio = m.solver_attempts ? static_cast<double>(m.solver_nonzero) / m.solver_attempts : qnan();
    m.slack_max = slack_max;
    if (!plan_ms.empty()) {
        m.plan_ms_mean = std::accumulate(plan_ms.begin(), plan_ms.end(), 0.0) / static_cast<double>(plan_ms.size());
        m.plan_ms_max = *std::max_element(plan_ms.begin(), plan_ms.end());
    }
    if (!plan_r.empty()) {
        m.plan_risk_mean = std::accumulate(plan_r.begin(), plan_r.end(), 0.0) / static_cast<double>(plan_r.size());
    }
    m.plan_switches = switches;
    if (!pred_ms.empty()) {
        m.pred_ms_mean = std::accumulate(pred_ms.begin(), pred_ms.end(), 0.0) / static_cast<double>(pred_ms.size());
    }

    m.metrics_valid = true;
    m.success = (!m.collision) && (!m.offroad) && m.fault_stop_frames == 0 &&
                m.solver_attempts > 0 && (m.infeasible_ratio < 0.05);
    return m;
}

bool write_metrics_csv_header(const std::string &csv_path) {
    std::FILE *fp = std::fopen(csv_path.c_str(), "w");
    if (!fp) return false;
    std::fprintf(fp,
        "name,chapter,scenario,method,plant,run_id,tier,mu,v0_kmh,error,metrics_valid,success,"
        "t_end,wall_s,collision,collision_obb,stopped_early,min_gap_m,min_ttc_s,tet_s,min_thw_s,"
        "offroad,max_abs_y,h_min,h_neg_s,cbf_res_min,rnorm_max,risk_exposure,plan_risk_exposure,"
        "dx_m,v_end_kmh,v_mean_kmh,t_goal_s,lane_changes,delta_max_deg,ax_max,ay_max,jerk_rms,"
        "mpc_ms_mean,mpc_ms_max,mpc_ms_p95,sqp_mean,infeasible_ratio,slack_max,"
        "plan_ms_mean,plan_ms_max,plan_risk_mean,plan_switches,pred_ms_mean,cutin_t,error_message,"
        "solver_attempts,solver_nonzero,fault_stop_frames,lead_brake_frames,plan_brake_frames,holding_frames,"
        "ctrl_ms_mean,ctrl_ms_p95,ctrl_ms_max,ctrl_over_25ms_frames,ctrl_over_period_frames\n");
    std::fclose(fp);
    return true;
}

bool append_metrics_csv_row(const std::string &csv_path, const RunMetrics &m) {
    // A resumed batch can still carry the original header.
    std::string header;
    {
        std::ifstream existing(csv_path);
        if (!std::getline(existing, header)) return false;
    }
    std::FILE *fp = std::fopen(csv_path.c_str(), "a");
    if (!fp) return false;
    std::fprintf(fp, "%s,%s,%s,%s,%s,%d,%d,%.3g,%.1f,%d,%d,%d,",
                 m.name.c_str(), m.chapter.c_str(), m.scenario.c_str(),
                 m.method.c_str(), m.plant.c_str(), m.run_id, m.tier, m.mu, m.v0_kmh,
                 m.error ? 1 : 0, m.metrics_valid ? 1 : 0, m.success ? 1 : 0);
    fmt_num(fp, m.t_end); std::fputc(',', fp);
    fmt_num(fp, m.wall_s); std::fputc(',', fp);
    std::fprintf(fp, "%d,%d,%d,", m.collision ? 1 : 0, m.collision_obb ? 1 : 0, m.stopped_early ? 1 : 0);
    fmt_num(fp, m.min_gap_m); std::fputc(',', fp);
    fmt_num(fp, m.min_ttc_s); std::fputc(',', fp);
    fmt_num(fp, m.tet_s); std::fputc(',', fp);
    fmt_num(fp, m.min_thw_s); std::fputc(',', fp);
    std::fprintf(fp, "%d,", m.offroad ? 1 : 0);
    fmt_num(fp, m.max_abs_y); std::fputc(',', fp);
    fmt_num(fp, m.h_min); std::fputc(',', fp);
    fmt_num(fp, m.h_neg_s); std::fputc(',', fp);
    fmt_num(fp, m.cbf_res_min); std::fputc(',', fp);
    fmt_num(fp, m.rnorm_max); std::fputc(',', fp);
    fmt_num(fp, m.risk_exposure); std::fputc(',', fp);
    fmt_num(fp, m.plan_risk_exposure); std::fputc(',', fp);
    fmt_num(fp, m.dx_m); std::fputc(',', fp);
    fmt_num(fp, m.v_end_kmh); std::fputc(',', fp);
    fmt_num(fp, m.v_mean_kmh); std::fputc(',', fp);
    fmt_num(fp, m.t_goal_s); std::fputc(',', fp);
    std::fprintf(fp, "%d,", m.lane_changes);
    fmt_num(fp, m.delta_max_deg); std::fputc(',', fp);
    fmt_num(fp, m.ax_max); std::fputc(',', fp);
    fmt_num(fp, m.ay_max); std::fputc(',', fp);
    fmt_num(fp, m.jerk_rms); std::fputc(',', fp);
    fmt_num(fp, m.mpc_ms_mean); std::fputc(',', fp);
    fmt_num(fp, m.mpc_ms_max); std::fputc(',', fp);
    fmt_num(fp, m.mpc_ms_p95); std::fputc(',', fp);
    fmt_num(fp, m.sqp_mean); std::fputc(',', fp);
    fmt_num(fp, m.infeasible_ratio); std::fputc(',', fp);
    fmt_num(fp, m.slack_max); std::fputc(',', fp);
    fmt_num(fp, m.plan_ms_mean); std::fputc(',', fp);
    fmt_num(fp, m.plan_ms_max); std::fputc(',', fp);
    fmt_num(fp, m.plan_risk_mean); std::fputc(',', fp);
    std::fprintf(fp, "%d,", m.plan_switches);
    fmt_num(fp, m.pred_ms_mean); std::fputc(',', fp);
    fmt_num(fp, m.cutin_t); std::fputc(',', fp);
    std::fprintf(fp, "\"%s\",%d,%d,%d,%d,%d,%d", m.error_message.c_str(), m.solver_attempts,
                 m.solver_nonzero, m.fault_stop_frames, m.lead_brake_frames, m.plan_brake_frames, m.holding_frames);
    if (header.find(",ctrl_ms_mean,") != std::string::npos) {
        std::fputc(',', fp); fmt_num(fp, m.ctrl_ms_mean);
        std::fputc(',', fp); fmt_num(fp, m.ctrl_ms_p95);
        std::fputc(',', fp); fmt_num(fp, m.ctrl_ms_max);
        std::fprintf(fp, ",%d", m.ctrl_over_25ms_frames);
    }
    if (header.find(",ctrl_over_period_frames") != std::string::npos)
        std::fprintf(fp, ",%d", m.ctrl_over_period_frames);
    std::fputc('\n', fp);
    std::fclose(fp);
    return true;
}

bool write_trajectory_csv(const std::string &csv_path, const std::vector<StepSample> &trace,
                          bool include_kernel_yaw, bool include_barrier_activity, bool include_cutin_activity) {
    std::FILE *fp = std::fopen(csv_path.c_str(), "w");
    if (!fp) return false;
    std::fprintf(fp,
        "t,ego_x,ego_y,ego_yaw,ego_vx,ego_vy,ego_r,delta_rad,T_fl,T_fr,T_rl,T_rr,"
        "solver_status,sqp_iter,solve_ms,h_min,cbf_res,rnorm,slack,replanned,plan_a0,"
        "a1_x,a1_y,a1_vx,a1_vy,a2_x,a2_y,a2_vx,a3_x,a3_y,a3_vx,"
        "a1_yaw,a1_valid,a2_yaw,a2_valid,a3_yaw,a3_valid,plan_status,step_status,"
        "a4_x,a4_y,a4_vx,a4_vy,a4_yaw,a4_valid,a5_x,a5_y,a5_vx,a5_vy,a5_yaw,a5_valid,"
        "control_source,parking_hold,control_fault,t_ctrl_ms");
    for (int slot = 1; slot <= RP_PREDICTION_AGENTS; ++slot)
        std::fprintf(fp, ",a%d_kernel_valid,a%d_ttc_s,a%d_conflict,a%d_amplitude", slot, slot, slot, slot);
    std::fputs(",p2_rows,a2_vy,a3_vy", fp);
    for (int slot = 1; slot <= RP_PREDICTION_AGENTS; ++slot)
        std::fprintf(fp, ",a%d_p2_max_abs_dy_m", slot);
    if (include_kernel_yaw) {
        for (int slot = 1; slot <= RP_PREDICTION_AGENTS; ++slot) std::fprintf(fp, ",a%d_kernel_yaw_rad", slot);
    }
    if (include_barrier_activity) {
        std::fputs(",barrier_valid,barrier_min_residual,barrier_max_lower_dual,barrier_max_lower_slack,"
                   "barrier_min_stage,barrier_min_slot,barrier_max_binding_dual", fp);
    }
    if (include_cutin_activity) {
        std::fputs(",cutin_near_nodes,cutin_amplified_nodes,cutin_supported_nodes,cutin_min_abs_lateral_m,"
                   "cutin_max_kernel_gradient_per_m,cutin_widened_nodes,cutin_widened_supported_nodes,cutin_peak_radius_m,cutin_tail_nodes", fp);
    }
    std::fputc('\n', fp);
    for (const auto &s : trace) {
        const int a0 = (s.plan.n_actions > 0) ? s.plan.actions[0] : -1;
        std::fprintf(fp,
            "%.4f,%.4f,%.4f,%.6f,%.4f,%.4f,%.6f,%.6f,%.3f,%.3f,%.3f,%.3f,"
            "%d,%d,%.4f,%.6f,%.6f,%.6f,%.6g,%d,%d,"
            "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.8f,%d,%.8f,%d,%.8f,%d,%d,%d",
            s.t, s.ego.x, s.ego.y, s.ego.yaw, s.ego.vx, s.ego.vy, s.ego.r,
            s.ctrl.u[0], s.ctrl.u[1], s.ctrl.u[2], s.ctrl.u[3], s.ctrl.u[4],
            s.diag.solver_status, s.diag.sqp_iter, s.diag.solve_time_ms,
            s.diag.h_min, s.diag.cbf_res_min, s.diag.rnorm_max, s.diag.slack,
            s.diag.replanned, a0,
            s.obs.agents[0].x, s.obs.agents[0].y, s.obs.agents[0].vx, s.obs.agents[0].vy,
            s.obs.agents[1].x, s.obs.agents[1].y, s.obs.agents[1].vx,
            s.obs.agents[2].x, s.obs.agents[2].y, s.obs.agents[2].vx,
            s.obs.agents[0].yaw, s.obs.agents[0].valid, s.obs.agents[1].yaw,
            s.obs.agents[1].valid, s.obs.agents[2].yaw, s.obs.agents[2].valid,
            s.plan_status, s.step_status);
        for (int i = 3; i < RP_PREDICTION_AGENTS; ++i) {
            const auto &a = s.obs.agents[i];
            std::fprintf(fp, ",%.4f,%.4f,%.4f,%.4f,%.8f,%d", a.x, a.y, a.vx, a.vy, a.yaw, a.valid);
        }
        std::fprintf(fp, ",%d,%d,%d,", s.control_state.source, s.control_state.holding, s.control_state.fault);
        fmt_num(fp, s.diag.t_ctrl_ms, "%.9g");
        for (const auto &actor : s.conflict) {
            std::fprintf(fp, ",%d,", static_cast<int>(actor.valid));
            if (actor.valid && std::isinf(actor.ttc)) std::fputs("inf", fp);
            else fmt_num(fp, actor.valid ? actor.ttc : qnan());
            std::fputc(',', fp); fmt_num(fp, actor.valid ? actor.conflict : qnan(), "%.9g");
            std::fputc(',', fp); fmt_num(fp, actor.valid ? actor.amplitude : qnan(), "%.9g");
        }
        const int rows = s.has_p2 ? std::min(std::max(s.p2_rows, 0), RP_MAX_PRED) : 0;
        std::fprintf(fp, ",%d,%.6f,%.6f", rows, s.obs.agents[1].vy, s.obs.agents[2].vy);
        for (int i = 0; i < RP_PREDICTION_AGENTS; ++i) {
            std::fputc(',', fp);
            double max_dy = qnan();
            if (rows && s.obs.agents[i].valid) {
                max_dy = 0.0;
                for (int k = 0; k < rows; ++k) {
                    const double y = s.prediction[2 * (k * RP_PREDICTION_AGENTS + i) + 1];
                    if (!std::isfinite(y)) { max_dy = qnan(); break; }
                    max_dy = std::max(max_dy, std::fabs(y - s.obs.agents[i].y));
                }
            }
            fmt_num(fp, max_dy, "%.9g");
        }
        if (include_kernel_yaw) {
            for (double yaw : s.kernel_yaw) {
                std::fputc(',', fp);
                fmt_num(fp, yaw, "%.12g");
            }
        }
        if (include_barrier_activity) {
            const auto &b = s.barrier;
            if (b.valid) {
                std::fprintf(fp, ",1,%.12g,%.12g,%.12g,%d,%d,%.12g", b.min_residual, b.max_lower_dual,
                             b.max_lower_slack, b.min_stage, b.min_slot, b.max_binding_dual);
            } else {
                std::fputs(",0,NaN,NaN,NaN,-1,-1,NaN", fp);
            }
        }
        if (include_cutin_activity) {
            const auto &b = s.barrier;
            if (b.valid) {
                std::fprintf(fp, ",%d,%d,%d,", b.cutin_near_nodes, b.cutin_amplified_nodes, b.cutin_supported_nodes);
                fmt_num(fp, b.cutin_min_abs_lateral, "%.12g");
                std::fprintf(fp, ",%.12g", b.cutin_max_kernel_gradient);
                std::fprintf(fp, ",%d,%d,", b.cutin_widened_nodes, b.cutin_widened_supported_nodes);
                fmt_num(fp, b.cutin_peak_radius_m, "%.12g");
                std::fprintf(fp, ",%d", b.cutin_tail_nodes);
            } else {
                std::fputs(",0,0,0,NaN,NaN,0,0,NaN,0", fp);
            }
        }
        std::fputc('\n', fp);
    }
    const bool complete = std::ferror(fp) == 0;
    return std::fclose(fp) == 0 && complete;
}

} // namespace rp_sim
