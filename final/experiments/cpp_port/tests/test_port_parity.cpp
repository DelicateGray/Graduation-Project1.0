#include "risk_planner_api.h"
#include "../src/early_risk_map.hpp"
#include "../src/reference_line.hpp"
#include "../src/safety_stage.hpp"
#include "vehicle_geometry.hpp"
#include "../sim/plants/bicycle_plant.hpp"
#include "analysis/metrics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char *name) {
    if (cond) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("[FAIL] %s\n", name);
    }
}

bool near(double a, double b, double tol = 1e-6) {
    return std::isfinite(a) && std::isfinite(b) && std::fabs(a - b) <= tol;
}

rp_observation make_obs(double t, double vx_ego = 60.0 / 3.6) {
    rp_observation obs;
    std::memset(&obs, 0, sizeof(obs));
    obs.t = t;
    obs.ego.x = vx_ego * t;
    obs.ego.y = 0.0;
    obs.ego.yaw = 0.0;
    obs.ego.vx = vx_ego;
    obs.ego.vy = 0.0;
    obs.ego.r = 0.0;
    return obs;
}

void test_refline() {
    rp_refline rl{};
    rl.n = 0;
    rp_core::ReferenceLine ref;
    ref.init(rl);
    double s = 0, d = 0, x = 0, y = 0, fai = 0, kap = 0;
    ref.xy2sd(12.3, -3.5, s, d);
    check(near(s, 12.3) && near(d, -3.5), "refline straight xy2sd");
    ref.sd2xy(12.3, -3.5, x, y, fai, kap);
    check(near(x, 12.3) && near(y, -3.5) && near(fai, 0.0) && near(kap, 0.0), "refline straight sd2xy");

    /* 圆弧参考线 R = 200 m */
    rl.n = 201;
    const double R = 200.0;
    for (int i = 0; i < rl.n; ++i) {
        const double ang = 0.0025 * static_cast<double>(i); /* s = 0..100m */
        rl.x[i] = R * std::sin(ang);
        rl.y[i] = R * (1.0 - std::cos(ang));
    }
    ref.init(rl);
    const double ang_q = 40.0 / R;
    const double qx = (R - 3.5) * std::sin(ang_q);
    const double qy = R - (R - 3.5) * std::cos(ang_q);
    ref.xy2sd(qx, qy, s, d);
    check(near(s, 40.0, 0.05) && near(d, 3.5, 0.05), "refline curved xy2sd");
    ref.sd2xy(s, d, x, y, fai, kap);
    check(near(x, qx, 0.05) && near(y, qy, 0.05) && std::fabs(kap - 1.0 / R) < 1e-3,
          "refline curved sd2xy + kappa");
}

void test_predictors() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_CV;
    cfg.planner_mode = RP_PLANNER_LANE;
    rp_planner *p = nullptr;
    rp_config wrong_grid = cfg;
    wrong_grid.mpc.Ts *= 2.;
    check(rp_create(&wrong_grid, &p) == RP_ERR_ARG && !p, "reject sampling period inconsistent with solver");
    wrong_grid = cfg;
    --wrong_grid.mpc.N;
    check(rp_create(&wrong_grid, &p) == RP_ERR_ARG && !p, "reject horizon length inconsistent with solver");
    check(rp_create(&cfg, &p) == RP_OK && p != nullptr, "create CV planner");

    /* 0..0.30 s 按控制器时钟推进：agent 0 (vx=15, vy=0.5)，agent 1 (valid=0) */
    rp_plan_output plan{};
    rp_ctrl_output ctrl{};
    rp_diag diag{};
    for (int k = 0; k <= std::lround(0.30 / cfg.mpc.Ts); ++k) {
        const double t = cfg.mpc.Ts * k;
        rp_observation obs = make_obs(t);
        obs.agents[0].valid = 1;
        obs.agents[0].x = 30.0 + 15.0 * t;
        obs.agents[0].y = -0.2 + 0.5 * t;
        obs.agents[0].length = 5.0;
        obs.agents[0].width = 1.9;
        obs.agents[1].valid = 0;
        obs.agents[2].valid = 0;
        rp_status st = rp_step(p, &obs, &plan, nullptr, &diag);
        check(st == RP_OK, "CV step ok");
    }
    double p1[51 * 6]{}, p2[61 * 6]{};
    check(rp_get_last_prediction(p, p1, p2) == RP_OK, "get_last_prediction ok");
    const double t_end = 0.30;
    const double exp_x0 = 30.0 + 15.0 * t_end;
    const double exp_y0 = -0.2 + 0.5 * t_end;
    check(near(p1[0], exp_x0, 1e-4) && near(p1[1], exp_y0, 1e-4), "CV p1[0] locks current pos");
    for (int j = 0; j <= cfg.mpc.N; ++j) {
        const double t = j * cfg.mpc.Ts;
        check(near(p1[6*j], exp_x0 + 15.0 * t, 1e-6) && near(p1[6*j+1], exp_y0 + 0.5 * t, 1e-6),
              "CV P1 uses the active solver grid through the terminal state");
    }
    check(near(p2[60 * 6 + 0], exp_x0 + 15.0 * 3.05, 0.5) &&
              near(p2[60 * 6 + 1], exp_y0 + 0.5 * 3.05, 0.25),
          "CV p2[60] matches +3.05s");
    rp_destroy(p);

    /* LSTM 连续预热 2.2s 验证权重计算与输出有限性 */
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_LSTM;
    cfg.planner_mode = RP_PLANNER_LANE;
    check(rp_create(&cfg, &p) == RP_OK, "create LSTM planner");
    for (int k = 0; k <= std::lround(2.2 / cfg.mpc.Ts); ++k) {
        const double t = cfg.mpc.Ts * k;
        rp_observation obs = make_obs(t);
        obs.agents[0].valid = 1;
        obs.agents[0].x = 25.0 + 14.0 * t;
        obs.agents[0].y = 0.0;
        obs.agents[0].length = 5.0;
        obs.agents[0].width = 1.9;
        rp_step(p, &obs, &plan, nullptr, &diag);
    }
    check(rp_get_last_prediction(p, p1, p2) == RP_OK, "LSTM pred fetch");
    bool all_fin = true;
    for (int i = 0; i < 61 * 6; ++i) {
        if (!std::isfinite(p2[i])) all_fin = false;
    }
    check(all_fin && p2[59 * 6 + 0] > 25.0 + 14.0 * 2.2, "LSTM forward finite progress");

    /* 外部预测与噪声注入确定性 */
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.noise.type = RP_NOISE_IID;
    cfg.noise.pos_std = 0.5;
    cfg.seed = 42;
    rp_planner *p_n1 = nullptr, *p_n2 = nullptr;
    check(rp_create(&cfg, &p_n1) == RP_OK && rp_create(&cfg, &p_n2) == RP_OK, "create noisy pair");
    rp_observation obs0 = make_obs(0.0);
    obs0.agents[0].valid = 1;
    obs0.agents[0].x = 40.0;
    obs0.agents[0].y = 0.0;
    obs0.pred[0].valid = 1;
    obs0.pred[0].n = 61;
    obs0.pred[0].dt = 0.05;
    for (int j = 0; j < 61; ++j) {
        obs0.pred[0].x[j] = 40.0 + 12.0 * (j + 1) * 0.05;
        obs0.pred[0].y[j] = 0.0;
    }
    rp_step(p_n1, &obs0, &plan, nullptr, &diag);
    rp_step(p_n2, &obs0, &plan, nullptr, &diag);
    double n1_p2[61 * 6]{}, n2_p2[61 * 6]{};
    rp_get_last_prediction(p_n1, nullptr, n1_p2);
    rp_get_last_prediction(p_n2, nullptr, n2_p2);
    bool exact_seed = true;
    for (int i = 0; i < 61 * 6; ++i) {
        if (n1_p2[i] != n2_p2[i]) { exact_seed = false; break; }
    }
    check(exact_seed && !near(n1_p2[1], 0.0, 1e-6), "noise deterministic & active");
    rp_destroy(p_n1);
    rp_destroy(p_n2);
    rp_destroy(p);
}

void test_planners() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_EXTERNAL;

    /* 前方 20m 同车道极慢车，左/右车道畅通 -> MCTS 和 DP 都应规划绕行 */
    auto build_blocked_obs = []() {
        rp_observation obs = make_obs(0.0);
        obs.agents[0].valid = 1;
        obs.agents[0].x = 20.0;
        obs.agents[0].y = 0.0;
        obs.agents[0].vx = 2.0;
        obs.agents[0].length = 5.0;
        obs.agents[0].width = 1.9;
        obs.pred[0].valid = 1;
        obs.pred[0].n = 61;
        obs.pred[0].dt = 0.05;
        for (int j = 0; j < 61; ++j) {
            obs.pred[0].x[j] = 20.0 + 2.0 * (j + 1) * 0.05;
            obs.pred[0].y[j] = 0.0;
        }
        return obs;
    };

    cfg.planner_mode = RP_PLANNER_MCTS;
    rp_planner *pm = nullptr;
    check(rp_create(&cfg, &pm) == RP_OK, "create MCTS");
    rp_plan_output plan_m{};
    rp_diag dm{};
    rp_observation obs = build_blocked_obs();
    check(rp_step(pm, &obs, &plan_m, nullptr, &dm) == RP_OK, "MCTS step");
    double ymax_m = 0.0;
    for (int k = 0; k < plan_m.n; ++k) ymax_m = std::max(ymax_m, std::fabs(plan_m.plan[k].y));
    std::printf("  [diag] MCTS blocked-lead: ymax=%.2f y_end=%.2f nodes=%d\n",
                ymax_m, plan_m.plan[plan_m.n - 1].y, dm.plan_nodes);
    check(plan_m.n == 61 && dm.plan_nodes > 10 && ymax_m > 1.5,
          "MCTS avoids slow lead car via lateral maneuver");

    /* 重规划冷却节拍验证：0.025s 时不重规划 */
    obs.t = 0.025;
    rp_plan_output plan_m2{};
    check(rp_step(pm, &obs, &plan_m2, nullptr, &dm) == RP_OK, "MCTS step 25ms");
    check(dm.replanned == 0 && near(plan_m2.plan[60].y, plan_m.plan[60].y),
          "MCTS holds plan between 500ms ticks");
    rp_destroy(pm);

    cfg.planner_mode = RP_PLANNER_DP;
    rp_planner *pd = nullptr;
    check(rp_create(&cfg, &pd) == RP_OK, "create DP");
    rp_plan_output plan_d{};
    rp_diag dd{};
    obs = build_blocked_obs();
    check(rp_step(pd, &obs, &plan_d, nullptr, &dd) == RP_OK, "DP step");
    check(plan_d.n == 61 && dd.plan_nodes == 61 * 3 && std::fabs(plan_d.plan[60].y) > 1.5,
          "DP avoids slow lead car via lane change");
    rp_destroy(pd);
}

void test_mcts_map_exposure_and_policy_aliases() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_CV;
    // All nine primitives fit in one stage. With one integration step the
    // published points coincide with the exact samples used by the reward.
    cfg.plan.T = cfg.plan.dt = cfg.plan.stage_T;
    cfg.plan.N = 2;
    cfg.plan.substeps = 1;
    cfg.mcts.iterations = 9;
    cfg.mcts.w_speed = 0.;
    cfg.mcts.use_comfort = 0;
    cfg.mcts.use_lane = 0; // Isolate the risk-map contribution.
    auto obs = make_obs(0.);
    obs.agents[0] = {1, 8.5, 1.3, 0., cfg.v_des, 0., 5., 1.9};
    auto solve = [&](int policy, rp_plan_output& plan) {
        rp_planner* p = nullptr;
        rp_status st = policy < 0 ? rp_create(&cfg, &p)
                                  : rp_create_with_mcts_policy(&cfg, static_cast<rp_mcts_policy>(policy), &p);
        if (st == RP_OK) st = rp_step(p, &obs, &plan, nullptr, nullptr);
        rp_destroy(p);
        return st == RP_OK && plan.n == 2 && plan.n_actions == 1;
    };
    rp_plan_output on{}, off{}, old_reference{}, old_distance{};
    bool ok = solve(-1, on);
    ok = solve(RP_MCTS_REFERENCE_LANE, old_reference) && ok;
    ok = solve(RP_MCTS_DISTANCE_LANE, old_distance) && ok;
    cfg.mcts.use_risk = 0;
    ok = solve(-1, off) && ok;
    check(ok, "create and run both historical policy aliases plus the default risk-map planner");
    if (!ok) return;
    for (const auto* alias : {&old_reference, &old_distance}) {
        check(alias->actions[0] == on.actions[0] && near(alias->risk_cost, on.risk_cost, 1e-12)
              && std::memcmp(alias->plan, on.plan, on.n * sizeof(on.plan[0])) == 0,
              "historical policy IDs use the same risk-exposure policy");
    }
    const auto& g = cfg.prisk.grid;
    std::vector<double> grid(g.nx * g.ny), xs(g.nx), ys(g.ny);
    rp_polyline actor{};
    actor.n = 2;
    actor.x[0] = obs.agents[0].x;
    actor.x[1] = actor.x[0] + cfg.plan.dt * obs.agents[0].vx;
    actor.y[0] = actor.y[1] = obs.agents[0].y;
    rp_core::ReferenceLine ref;
    ref.init(cfg.ref);
    check(rp_core::build_planning_risk_grid(cfg, obs, ref, &actor, 1, grid.data(), xs.data(),
                                            ys.data()) == RP_OK, "reconstruct the moving actor's risk grid");
    for (const auto* plan : {&on, &off}) {
        double exposure = 0.;
        for (int i = 0; i < plan->n; ++i)
            exposure += rp_risk_sample_bilinear(grid.data(), g.ny, g.nx, xs.data(), ys.data(),
                                                 plan->plan[i].x, plan->plan[i].y);
        check(near(exposure, plan->risk_cost, 1e-12),
              "reported trajectory exposure matches the independently sampled grid");
    }
    check(on.risk_cost < off.risk_cost && off.risk_cost > 0. && on.actions[0] != off.actions[0],
          "enabling map exposure chooses a lower-risk primitive for the same geometry and observations");
}

void test_mcts_reference_tracking() {
    rp_config cfg;
    rp_default_config(&cfg);
    check(cfg.mcts.w_speed == 10., "default MCTS speed tracking weight matches the frozen baseline");
    check(cfg.mcts.use_lane == 1 && cfg.mcts.w_lane == 1., "default reference tracking weight is one");
    cfg.prediction_mode = RP_PRED_CV;
    cfg.plan.T = cfg.plan.stage_T;
    cfg.plan.N = cfg.plan.substeps + 1;
    cfg.mcts.iterations = 9;
    cfg.mcts.use_risk = 0;
    cfg.mcts.dv_cmd = 0.; // All primitives keep the same longitudinal speed.
    cfg.ref.n = 2;
    cfg.ref.x[1] = 100.;
    cfg.ref.y[0] = cfg.ref.y[1] = 20.;
    auto obs = make_obs(0.);
    obs.ego.y = cfg.ref.y[0];

    auto lateral_actions_for_offset = [&](double offset) {
        cfg.ref_lane_y = offset;
        rp_planner* planner = nullptr;
        rp_plan_output plan{};
        rp_status status = rp_create(&cfg, &planner);
        if (status == RP_OK) status = rp_step(planner, &obs, &plan, nullptr, nullptr);
        rp_destroy(planner);
        std::vector<int> lateral;
        if (status == RP_OK)
            for (int k = 0; k < plan.n_actions; ++k) lateral.push_back(plan.actions[k] / 3);
        return lateral; // 0 = straight, 1 = left, 2 = right
    };
    // A turn ends 0.921 m off center. At targets +/-0.38 m, straight wins on
    // endpoint error even though turning has less error across all ten substeps.
    check(lateral_actions_for_offset(0.38) == std::vector<int>{0} &&
          lateral_actions_for_offset(-0.38) == std::vector<int>{0},
          "reference tracking charges the lateral offset at the 500 ms endpoint");
    check(lateral_actions_for_offset(.7) == std::vector<int>{1} &&
          lateral_actions_for_offset(-.7) == std::vector<int>{2},
          "node tracking uses the target offset in the Frenet frame");
    cfg.mcts.use_lane = 0;
    const auto baseline = lateral_actions_for_offset(.7);
    check(baseline.size() == 1 && lateral_actions_for_offset(-.7) == baseline,
          "disabling reference tracking removes the target offset from the decision");
    cfg.mcts.use_lane = 1;
    cfg.mcts.w_lane = 0.;
    check(lateral_actions_for_offset(.7) == baseline && lateral_actions_for_offset(-.7) == baseline,
          "zero reference weight reproduces the disabled decision");

    // At d_ref=0.95, two left stages end at 0.921 and 2.107 m; left then
    // straight ends at 1.191 m and pays a switch cost. Final-only scoring
    // favors staying straight, while charging ten times per endpoint favors
    // left then straight. Charging once at each endpoint favors left twice.
    cfg.mcts.w_lane = 1.;
    cfg.mcts.comfort[0] = cfg.mcts.comfort[2] = -2.;
    cfg.plan.T = 2 * cfg.plan.stage_T;
    cfg.plan.N = 2 * cfg.plan.substeps + 1;
    check(lateral_actions_for_offset(.95) == std::vector<int>{1, 1},
          "two-stage search charges one reference penalty at each node");
}

void test_mcts_lateral_and_mixed_hold_speed() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_MCTS;
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    // Make two speed changes followed by hold preferable to paying a residual speed error.
    cfg.mcts.w_speed = 40.0;
    cfg.mcts.shaping = 1; // Linear shaping exposes the selected edges' endpoint speeds.
    rp_planner *planner = nullptr;
    check(rp_create(&cfg, &planner) == RP_OK && planner, "create planner for mixed hold-speed actions");
    if (!planner) return;

    // These speeds stay inside the acceleration and speed limits. A constant
    // target over ten Euler steps gives this closed-form change in speed.
    const int stage = cfg.plan.substeps;
    const double step = cfg.plan.stage_T / stage;
    const double gain = cfg.mcts.dv_cmd * (1. - std::pow(1. - cfg.mcts.kp * step, stage));
    auto speeds_match_actions = [&](const rp_plan_output& plan, double entry) {
        if (plan.n_actions != 6 || plan.n != stage * plan.n_actions + 1 || !near(plan.plan[0].v, entry))
            return false;
        for (int i = 0; i < plan.n_actions; ++i) {
            if (plan.actions[i] < 0 || plan.actions[i] > 8) return false;
            const int direction = 1 - plan.actions[i] % 3; // accelerate, hold, brake
            const double start_v = plan.plan[i * stage].v;
            if (!near(plan.plan[(i + 1) * stage].v, start_v + direction * gain, 1e-9)) return false;
            if (direction == 0) {
                for (int k = i * stage + 1; k <= (i + 1) * stage; ++k)
                    if (!near(plan.plan[k].v, start_v, 1e-9)) return false;
            }
        }
        return true;
    };

    // An equal-speed lead car creates exposure in the outer lane while
    // leaving enough clearance to hold speed through an inward lane change.
    for (const double y : {-cfg.lane_width, cfg.lane_width}) {
        for (const double offset : {-0.3, 0.3}) {
            const int action = y < 0.0 ? 4 : 7; // CL or CR
            auto obs = make_obs(0.0, cfg.v_des + offset);
            obs.ego.y = y;
            obs.agents[0] = {1, 11., y, 0., obs.ego.vx, 0., 5., 1.9};
            rp_plan_output plan{};
            bool ok = rp_reset(planner) == RP_OK && rp_step(planner, &obs, &plan, nullptr, nullptr) == RP_OK;
            ok = ok && speeds_match_actions(plan, obs.ego.vx) && plan.actions[0] == action;
            ok = ok && std::abs(plan.plan[60].y - y) > 2.0 && std::abs(plan.plan[60].y) < 1.0;
            check(ok, y < 0.0 ? "CL changes lanes at its entry speed" : "CR changes lanes at its entry speed");
        }
    }

    // Two like-signed speed changes followed by CK produce a new non-cruise plateau.
    for (const double offset : {-2.0, 2.0}) {
        const int longitudinal = offset < 0.0 ? 0 : 2;
        auto obs = make_obs(0.0, cfg.v_des + offset);
        rp_plan_output plan{};
        bool ok = rp_reset(planner) == RP_OK && rp_step(planner, &obs, &plan, nullptr, nullptr) == RP_OK;
        ok = ok && speeds_match_actions(plan, obs.ego.vx) && plan.actions[0] % 3 == longitudinal &&
             plan.actions[1] % 3 == longitudinal && plan.actions[2] % 3 == 1 &&
             std::abs(plan.plan[2 * stage].v - cfg.v_des) > 0.1;
        check(ok, offset < 0.0 ? "hold action preserves the speed reached by two accelerating stages" :
                                "hold action preserves the speed reached by two braking stages");
    }
    rp_destroy(planner);
}

void test_mcts_complete_samples() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.planner_mode = RP_PLANNER_MCTS;

    auto finite_plan = [](const rp_plan_output &plan, int expected_n) {
        if (plan.n != expected_n || plan.n_actions < 1 || plan.n_actions > RP_MAX_ACTIONS) return false;
        for (int k = 0; k < plan.n_actions; ++k) {
            if (plan.actions[k] < 0 || plan.actions[k] > 8) return false;
        }
        for (int k = 0; k < plan.n; ++k) {
            const auto &point = plan.plan[k];
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.yaw) || !std::isfinite(point.v)) return false;
        }
        return true;
    };

    /* 每个种子都必须给出完整的可行轨迹，reset 后同种子可重现。
     * 空路上不同的横向动作可具有相同速度与切换代价。 */
    const unsigned seeds[] = {1, 4, 11, 17, 42, 50};
    for (const unsigned seed : seeds) {
        cfg.seed = seed;
        rp_planner *planner = nullptr;
        const rp_status created = rp_create(&cfg, &planner);
        check(created == RP_OK && planner != nullptr, "create MCTS complete-sample seed");
        if (!planner) continue;
        rp_observation obs = make_obs(0.0);
        rp_plan_output plan{};
        const rp_status status = rp_step(planner, &obs, &plan, nullptr, nullptr);
        bool feasible = status == RP_OK && finite_plan(plan, 61) && plan.n_actions == 6;
        for (int k = 0; k < plan.n; ++k) {
            const auto& p = plan.plan[k];
            feasible = feasible && !rp_geometry::VehicleBox(p.x, p.y, p.yaw, cfg.veh.length, cfg.veh.width)
                                    .outside_straight_road(cfg.road_half_w);
        }
        std::printf("  [diag] MCTS empty-road seed=%u first=%d y_end=%.6f\n",
                    seed, plan.actions[0], plan.plan[std::max(plan.n - 1, 0)].y);
        check(feasible, "MCTS returns a complete in-road feasible plan across search seeds");

        if (seed == 4) {
            rp_plan_output repeated{};
            const bool reset_ok = rp_reset(planner) == RP_OK;
            const rp_status repeated_status = rp_step(planner, &obs, &repeated, nullptr, nullptr);
            check(reset_ok && repeated_status == RP_OK && repeated.n == plan.n &&
                      repeated.n_actions == plan.n_actions &&
                      std::memcmp(plan.actions, repeated.actions, sizeof(plan.actions)) == 0 &&
                      std::memcmp(plan.plan, repeated.plan, sizeof(plan.plan)) == 0,
                  "MCTS reset reproduces complete sample actions and trajectory");
        }
        rp_destroy(planner);
    }

    /* CK 保持该段起点的速度，测试低于和高于期望车速两种情形。 */
    cfg.seed = 4;
    cfg.mcts.iterations = 9;
    rp_planner *cruise_planner = nullptr;
    const rp_status cruise_created = rp_create(&cfg, &cruise_planner);
    bool hold_speed = cruise_created == RP_OK && cruise_planner != nullptr;
    if (cruise_planner) {
        for (double offset : {-0.5, 0.5}) {
            hold_speed = hold_speed && rp_reset(cruise_planner) == RP_OK;
            rp_observation obs = make_obs(0.0, cfg.v_des + offset);
            rp_plan_output plan{};
            const rp_status status = rp_step(cruise_planner, &obs, &plan, nullptr, nullptr);
            hold_speed = hold_speed && status == RP_OK && finite_plan(plan, 61) && plan.n_actions == 6;
            for (int i = 0; i < plan.n_actions; ++i) hold_speed = hold_speed && plan.actions[i] == 1;
            for (int k = 0; k < plan.n; ++k) {
                hold_speed = hold_speed && near(plan.plan[k].v, obs.ego.vx, 1e-9) &&
                             near(plan.plan[k].y, 0.0, 1e-10);
            }
        }
        rp_destroy(cruise_planner);
    }
    check(hold_speed, "MCTS CK keeps the incoming speed above and below the reference");

    /* 九轮抽样后允许使用贪心续段，每个下发采样点仍须避开前车。 */
    cfg.seed = 4;
    cfg.mcts.iterations = 9;
    rp_observation blocked = make_obs(0.0);
    blocked.agents[0].valid = 1;
    blocked.agents[0].x = 20.0;
    blocked.agents[0].vx = 2.0;
    blocked.agents[0].length = 5.0;
    blocked.agents[0].width = 1.9;
    blocked.pred[0].valid = 1;
    blocked.pred[0].n = 61;
    blocked.pred[0].dt = 0.05;
    for (int k = 0; k < 61; ++k) blocked.pred[0].x[k] = 20.0 + 2.0 * (k + 1) * 0.05;
    rp_planner *planner = nullptr;
    check(rp_create(&cfg, &planner) == RP_OK && planner != nullptr, "create nine-sample MCTS");
    if (planner) {
        rp_plan_output plan{};
        const rp_status status = rp_step(planner, &blocked, &plan, nullptr, nullptr);
        bool complete = status == RP_OK && finite_plan(plan, 61) && plan.n_actions == 6;
        for (int k = 0; k < plan.n; ++k) {
            const auto& p = plan.plan[k];
            const rp_geometry::VehicleBox ego(p.x, p.y, p.yaw, cfg.veh.length, cfg.veh.width);
            const rp_geometry::VehicleBox lead(20. + 2. * cfg.plan.dt * k, 0., 0., 5., 1.9);
            complete = complete && !rp_geometry::overlap(ego, lead) && !ego.outside_straight_road(cfg.road_half_w);
        }
        check(complete, "MCTS emits six verified actions and a collision-free avoidance trajectory");
        rp_destroy(planner);
    }

    /* 非六段时使用线性整形，覆盖单段索引和完整续段长度。 */
    for (const int horizon : {1, 4}) {
        cfg.plan.T = horizon * cfg.plan.stage_T;
        cfg.plan.N = horizon * cfg.plan.substeps + 1;
        rp_planner *short_planner = nullptr;
        check(rp_create(&cfg, &short_planner) == RP_OK && short_planner != nullptr,
              "create MCTS linear-shaping horizon");
        if (!short_planner) continue;
        rp_observation obs = make_obs(0.0);
        rp_plan_output plan{};
        const rp_status status = rp_step(short_planner, &obs, &plan, nullptr, nullptr);
        check(status == RP_OK && finite_plan(plan, cfg.plan.N) && plan.n_actions == horizon &&
                  plan.actions[0] == 1 && near(plan.plan[cfg.plan.N - 1].y, 0.0) &&
                  near(plan.plan[cfg.plan.N - 1].x, cfg.v_des * cfg.plan.T),
              "MCTS complete sample supports H=1 and non-six linear shaping");
        rp_destroy(short_planner);
    }

    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    for (const int iterations : {0, 1, 3}) {
        cfg.mcts.iterations = iterations;
        rp_planner *small_planner = nullptr;
        check(rp_create(&cfg, &small_planner) == RP_OK && small_planner != nullptr,
              "create MCTS low-budget planner");
        if (!small_planner) continue;
        rp_observation obs = make_obs(0.0);
        rp_plan_output plan{};
        const rp_status status = rp_step(small_planner, &obs, &plan, nullptr, nullptr);
        check(status == RP_OK && finite_plan(plan, 61) && near(plan.plan[0].x, obs.ego.x) &&
                  near(plan.plan[0].y, obs.ego.y),
              "MCTS zero and partial root budgets produce finite output");
        rp_destroy(small_planner);
    }

}

void test_emergency_braking() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    const double v0 = 6.1; // stop at 1.525 s, between reference samples
    for (const int budget : {1, 9}) {
        cfg.mcts.iterations = budget;
        const rp_status expected = budget == 1 ? RP_ERR_PLAN_BUDGET : RP_ERR_PLAN_INFEASIBLE;
        rp_planner *planner = nullptr;
        check(rp_create(&cfg, &planner) == RP_OK, "create emergency planner");
        if (!planner) continue;
        check(rp_get_last_plan_status(planner) == RP_ERR_STATE, "no cached status before first plan");
        rp_observation obs = make_obs(0.0, v0);
        obs.agents[0] = {1, 0.0, 0.0, 0.0, v0, 0.0, 5.0, 1.9};
        obs.pred[0].valid = 1;
        obs.pred[0].n = cfg.plan.N;
        obs.pred[0].dt = cfg.plan.dt;
        for (int k = 0; k < cfg.plan.N; ++k) obs.pred[0].x[k] = v0 * (k + 1) * cfg.plan.dt;
        rp_plan_output plan{};
        rp_ctrl_output first_control{};
        rp_diag first_diag{};
        const rp_status st = rp_step(planner, &obs, &plan, &first_control, &first_diag);
        check(st == expected && rp_get_last_plan_status(planner) == expected &&
              plan.n == cfg.plan.N && plan.n_actions == 0,
              "emergency reference distinguishes exhausted budget and proven infeasibility");
        const double first_torque = first_control.u[1] + first_control.u[2] +
                                    first_control.u[3] + first_control.u[4];
        const bool dedicated_brake = rp_core::safety_stage() >= 2;
        auto expected_braking_controller = [&](const rp_diag &diag) {
            rp_control_state state{};
            if (rp_get_last_control_state(planner, &state) != RP_OK) return false;
            if (dedicated_brake)
                return state.source == RP_CONTROL_PLAN_BRAKE && diag.solver_status == RP_SOLVER_NOT_RUN;
            return state.source == RP_CONTROL_MPC && diag.solver_status == 0;
        };
        check(expected_braking_controller(first_diag) && first_control.n == 5 && first_torque < 0.0,
              "active controller commands braking on the initial blocked observation");
        const double stop_d = -0.5 * v0 * v0 / cfg.mcts.a_min;
        bool braking = true;
        for (int k = 0; k < plan.n; ++k) {
            const double speed = std::max(0.0, v0 + k * cfg.plan.dt * cfg.mcts.a_min);
            braking = braking && near(plan.plan[k].v, speed) &&
                      near(plan.plan[k].x, stop_d + 0.5 * speed * speed / cfg.mcts.a_min) &&
                      near(plan.plan[k].y, obs.ego.y) && near(plan.plan[k].yaw, obs.ego.yaw);
        }
        check(braking, "emergency reference brakes at a_min and holds the exact stop position");

        // Apply controls over one cached planning interval, until the next replan.
        // Receive new obstacle-free observations and recover only on the next replan.
        rp_sim::BicyclePlant plant;
        std::string err;
        plant.init(0.0, 0.0, v0, 0.85, cfg.plan.period, "", err);
        obs = make_obs(0.0, v0);
        bool valid_control = plant.step(cfg.mpc.Ts, first_control, obs.ego, err);
        double torque_sum = first_torque;
        const int control_steps = static_cast<int>(std::lround(cfg.plan.period / cfg.mpc.Ts));
        for (int k = 1; k < control_steps; ++k) {
            obs.t = k * cfg.mpc.Ts;
            rp_diag diag{};
            rp_ctrl_output ctrl{};
            const rp_status held = rp_step(planner, &obs, nullptr, &ctrl, &diag);
            valid_control = valid_control && held == expected && rp_get_last_plan_status(planner) == expected &&
                            diag.replanned == 0 && expected_braking_controller(diag) && ctrl.n == 5;
            for (int j = 1; j < 5; ++j) torque_sum += ctrl.u[j];
            valid_control = plant.step((k + 1) * cfg.mpc.Ts, ctrl, obs.ego, err) && valid_control;
        }
        std::printf("  [diag] emergency budget=%d status=%d v %.3f -> %.3f, mean total wheel torque=%.2f Nm\n",
                    budget, st, v0, obs.ego.vx, torque_sum / control_steps);
        check(valid_control && torque_sum < 0.0 && obs.ego.vx < v0 - 0.1,
              "cached emergency reference drives braking torque and slows Bicycle plant");
        obs.t = cfg.plan.period;
        check(rp_step(planner, &obs, &plan, nullptr, nullptr) == RP_OK && plan.n_actions > 0 &&
              rp_get_last_plan_status(planner) == RP_OK, "fresh clear snapshot recovers from emergency");
        rp_reset(planner);
        check(rp_get_last_plan_status(planner) == RP_ERR_STATE, "reset clears emergency status");
        rp_destroy(planner);
    }

    rp_planner *invalid = nullptr;
    auto previous_abi = cfg;
    previous_abi.abi_version = 100;
    previous_abi.prisk.time_tau = std::numeric_limits<float>::quiet_NaN();
    previous_abi.mcts.legacy_mean_output = 17;
    rp_planner *legacy = nullptr;
    check(rp_create(&previous_abi, &legacy) == RP_OK && legacy,
          "v1.00 config ignores the former padding used by time_tau");
    rp_destroy(legacy);
    auto invalid_tau = cfg;
    invalid_tau.prisk.time_tau = -0.1f;
    check(rp_create(&invalid_tau, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject negative time-kernel width");
    for (int mode : {RP_PLANNER_MCTS, RP_PLANNER_DP}) {
        auto invalid_field = cfg;
        invalid_field.planner_mode = mode;
        invalid_field.prisk.q = -0.01;
        check(rp_create(&invalid_field, &invalid) == RP_ERR_ARG && invalid == nullptr,
              "reject negative temporal amplitude in both planners");
        for (auto member : {&rp_risk_params::q, &rp_risk_params::b, &rp_risk_params::c,
                            &rp_risk_params::sigma_min, &rp_risk_params::a_base}) {
            invalid_field = cfg;
            invalid_field.planner_mode = mode;
            invalid_field.prisk.*member = std::numeric_limits<double>::infinity();
            check(rp_create(&invalid_field, &invalid) == RP_ERR_ARG && invalid == nullptr,
                  "reject nonfinite temporal field parameters in both planners");
        }
    }
    auto invalid_output = cfg;
    invalid_output.mcts.legacy_mean_output = 17;
    check(rp_create(&invalid_output, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject unknown search output mode in the current config");
    auto invalid_lane = cfg;
    invalid_lane.mcts.use_lane = 1;
    invalid_lane.mcts.w_lane = -1.;
    check(rp_create(&invalid_lane, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject a negative reference tracking penalty");
    invalid_lane.mcts.w_lane = 1.;
    invalid_lane.ref_lane_y = std::numeric_limits<double>::quiet_NaN();
    check(rp_create(&invalid_lane, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject a nonfinite reference offset when tracking it");
    cfg.mcts.w_speed = -1.0;
    check(rp_create(&cfg, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject a negative speed-penalty weight");
    cfg.mcts.w_speed = 30.0;
    cfg.plan.N -= 1;
    check(rp_create(&cfg, &invalid) == RP_ERR_ARG && invalid == nullptr,
          "reject incomplete collision prediction horizon");
}

void test_external_acados_mpc() {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_MCTS;
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_RISK_COST | RP_CTRL_CBF;
    cfg.ctl.w_scale = 1; // An old caller can still supply both historical settings.

    rp_planner *p = nullptr;
    check(rp_create(&cfg, &p) == RP_OK, "create full MCTS+CBF-MPC");

    /* 运行 20 个控制周期的自由巡航，用求解器的一步预测推进自车状态 */
    rp_observation obs = make_obs(0.0);
    /* 1 号槽位放置 40m 前同车速前方车，2/3 号关闭 */
    obs.agents[0].valid = 1;
    obs.agents[0].x = 45.0;
    obs.agents[0].y = 0.0;
    obs.agents[0].length = 5.0;
    obs.agents[0].width = 1.9;
    obs.pred[0].valid = 1;
    obs.pred[0].n = 61;
    obs.pred[0].dt = 0.05;

    std::vector<double> xs_run1;
    double max_solve_ms = 0.0;
    int bad_status = 0;

    auto run_loop = [&](std::vector<double> &xs_out) {
        obs = make_obs(0.0);
        obs.agents[0].valid = 1;
        obs.agents[0].x = 45.0;
        obs.agents[0].y = 0.0;
        obs.agents[0].length = 5.0;
        obs.agents[0].width = 1.9;
        obs.pred[0].valid = 1;
        obs.pred[0].n = 61;
        obs.pred[0].dt = 0.05;

        for (int k = 0; k < 20; ++k) {
            obs.t = cfg.mpc.Ts * k;
            obs.agents[0].x = 45.0 + cfg.v_des * obs.t;
            for (int j = 0; j < 61; ++j) {
                obs.pred[0].x[j] = obs.agents[0].x + cfg.v_des * (j + 1) * 0.05;
                obs.pred[0].y[j] = 0.0;
            }
            rp_plan_output plan{};
            rp_ctrl_output ctrl{};
            rp_diag diag{};
            rp_status st = rp_step(p, &obs, &plan, &ctrl, &diag);
            if (st != RP_OK || diag.solver_status != 0) ++bad_status;
            if (diag.solve_time_ms > max_solve_ms) max_solve_ms = diag.solve_time_ms;
            if (k == 0) {
                check(near(diag.ctl_p0[12], 0.0) && near(diag.ctl_p0[4], cfg.ctl.far),
                      "legacy raw-risk bit is ignored and inactive agent 1 is far");
            }
            xs_out.push_back(ctrl.x_next[0]);
            xs_out.push_back(ctrl.u[0]);
            /* 用 acados 预测下一步状态推进一步验证闭环接口 */
            obs.ego.x = ctrl.x_next[0];
            obs.ego.y = ctrl.x_next[1];
            obs.ego.yaw = ctrl.x_next[2];
            obs.ego.vx = ctrl.x_next[3];
            obs.ego.vy = ctrl.x_next[4];
            obs.ego.r = ctrl.x_next[5];
        }
    };

    run_loop(xs_run1);
    check(bad_status == 0, "acados 20 closed-loop steps all converged (status==0)");
    check(max_solve_ms < 50.0, "acados solve time reasonable (<50ms)");

    /* Reset 可重复性验证 */
    check(rp_reset(p) == RP_OK, "rp_reset ok");
    std::vector<double> xs_run2;
    run_loop(xs_run2);
    bool reset_eq = (xs_run1.size() == xs_run2.size());
    for (size_t i = 0; reset_eq && i < xs_run1.size(); ++i) {
        if (!near(xs_run1[i], xs_run2[i], 1e-10)) reset_eq = false;
    }
    check(reset_eq, "rp_reset yields bitwise-consistent rerun");
    rp_destroy(p);

    /* 消融模式切换验证（tracking / ellipse / cbf_only / risk_cost_only / full_ellipse） */
    const int masks[5] = {
        RP_CTRL_TRACKING,
        RP_CTRL_TRACKING | RP_CTRL_ELLIPSE,
        RP_CTRL_TRACKING | RP_CTRL_CBF,
        RP_CTRL_TRACKING | RP_CTRL_RISK_COST,
        RP_CTRL_TRACKING | RP_CTRL_RISK_COST | RP_CTRL_CBF | RP_CTRL_ELLIPSE
    };
    for (int m = 0; m < 5; ++m) {
        cfg.controller_mask = masks[m];
        rp_planner *pm = nullptr;
        check(rp_create(&cfg, &pm) == RP_OK, "create ablation controller");
        obs = make_obs(0.0);
        obs.agents[0].valid = 1;
        obs.agents[0].x = 40.0;
        obs.agents[0].y = 0.0;
        obs.pred[0].valid = 1;
        obs.pred[0].n = 61;
        obs.pred[0].dt = 0.05;
        for (int j = 0; j < 61; ++j) obs.pred[0].x[j] = 40.0 + 14.0 * (j + 1) * 0.05;
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        rp_status st = rp_step(pm, &obs, nullptr, &ctrl, &diag);
        check(st == RP_OK && diag.ctl_p0[12] == 0.0, "all legacy masks solve with zero raw-risk weight");
        rp_destroy(pm);
    }
}

void test_controller_actor_slots() {
    if (rp_controller_obstacle_slots() != 5) return;
    rp_sim::CaseConfig cc{};
    rp_default_config(&cc.rp_cfg);
    cc.rp_cfg.planner_mode = RP_PLANNER_LANE;
    cc.rp_cfg.prediction_mode = RP_PRED_EXTERNAL;
    cc.rp_cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_RISK_COST | RP_CTRL_CBF;
    cc.scenario.actors.resize(5);
    rp_planner *p = nullptr;
    check(rp_create(&cc.rp_cfg, &p) == RP_OK, "create five-obstacle solver");
    if (!p) return;
    double reference_risk = 0.0;
    for (int slot : {0, 3, 4}) {
        rp_reset(p);
        rp_observation obs = make_obs(0.0);
        auto &actor = obs.agents[slot];
        actor.valid = 1;
        actor.x = 6.0;
        actor.vx = obs.ego.vx;
        auto &pred = obs.pred[slot];
        pred.valid = 1;
        pred.n = 61;
        pred.dt = 0.05;
        for (int k = 0; k < pred.n; ++k)
            pred.x[k] = actor.x + (k + 1) * actor.vx * pred.dt;
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        check(rp_step(p, &obs, nullptr, &ctrl, &diag) == RP_OK, "control with slot 1, 4 or 5");
        if (slot == 0) reference_risk = diag.rnorm_max;
        check(reference_risk > 0.0 && near(diag.rnorm_max, reference_risk), "MPC risk is invariant to slot index");
        double p1[51 * 10]{}, p2[61 * 10]{};
        check(rp_get_last_prediction_slots(p, 5, p1, p2) == RP_OK &&
              near(p1[2 * slot], actor.x) && near(p2[600 + 2 * slot], pred.x[60]),
              "first and last horizon rows preserve obstacle identity");
        if (slot == 4) {
            cc.rp_cfg.stop_time = 0.025;
            std::vector<rp_sim::StepSample> samples(2);
            for (int k = 0; k < 2; ++k) {
                samples[k].obs = obs;
                samples[k].ego = obs.ego;
                samples[k].ego.x = k * actor.x;
                samples[k].t = k * cc.rp_cfg.stop_time;
            }
            const auto m = rp_sim::compute_run_metrics(cc, "unit", samples, 0.025, 0.0, -1.0, "");
            check(m.collision_obb && near(m.min_gap_m, 0.0), "fifth-only OBB overlap is scored as a collision");
        }
    }
    rp_destroy(p);
}

} // namespace

int main() {
    std::printf("Build info: %s (ABI %d)\n", rp_build_info(), rp_abi_version());
    test_refline();
    test_predictors();
    test_planners();
    test_mcts_map_exposure_and_policy_aliases();
    test_mcts_reference_tracking();
    test_mcts_complete_samples();
    test_mcts_lateral_and_mixed_hold_speed();
    test_emergency_braking();
    test_external_acados_mpc();
    test_controller_actor_slots();
    std::printf("Summary: %d PASS, %d FAIL\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
