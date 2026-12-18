#include "risk_planner_api.h"
#include "../src/early_risk_map.hpp"
#include "../src/rear_vehicle_risk.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

int failures = 0;

void check(bool passed, int mode, const char *message) {
    if (!passed) {
        std::fprintf(stderr, "[%s] %s\n", mode == RP_PLANNER_DP ? "DP" : "MCTS", message);
        ++failures;
    }
}

// One complete MCTS stage with all nine actions evaluated. For exposure
// comparisons, every admissible candidate follows the same straight line.
rp_config config(int mode) {
    rp_config cfg{};
    rp_default_config(&cfg);
    cfg.planner_mode = mode;
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.plan.T = cfg.plan.stage_T = 0.5;
    cfg.plan.dt = 0.05;
    cfg.plan.N = 11;
    cfg.plan.substeps = 10;
    cfg.mcts.iterations = 9;
    cfg.mcts.delta_max = cfg.mcts.dv_cmd = 0.;
    cfg.mcts.w_speed = 0.;
    cfg.mcts.use_comfort = 0;
    for (double &d : cfg.dp.l_set) d = 0.;
    cfg.prisk.normalize_max = 1;
    return cfg;
}

rp_observation observation(const rp_config &cfg) {
    rp_observation obs{};
    obs.ego.vx = cfg.v_des;
    return obs;
}

void add_actor(rp_observation &obs, const rp_config &cfg, int slot, double x, double y,
               double observed_speed, double forecast_speed) {
    obs.agents[slot] = {1, x, y, 0., observed_speed, 0., 4.5, 1.8};
    auto &p = obs.pred[slot];
    p.valid = 1;
    p.n = cfg.plan.N;
    p.dt = cfg.plan.dt;
    for (int k = 0; k < p.n; ++k) {
        p.x[k] = x + forecast_speed * ((k + 1) * p.dt);
        p.y[k] = y;
    }
}

rp_plan_output solve(const rp_config &cfg, const rp_observation &obs, rp_status expected = RP_OK) {
    rp_plan_output out{};
    rp_planner *planner = nullptr;
    rp_status status = rp_create(&cfg, &planner);
    if (status == RP_OK) status = rp_step(planner, &obs, &out, nullptr, nullptr);
    rp_destroy(planner);
    check(status == expected && out.n == cfg.plan.N, cfg.planner_mode, "unexpected planning status or horizon");
    return out;
}

double map_exposure(const rp_config &cfg, const rp_observation &obs, const rp_plan_output &out) {
    const auto &grid = cfg.prisk.grid;
    std::vector<double> risk(grid.nx * grid.ny), xs(grid.nx), ys(grid.ny);
    rp_polyline path{};
    path.n = cfg.plan.N;
    path.x[0] = obs.agents[0].x;
    path.y[0] = obs.agents[0].y;
    for (int k = 1; k < path.n; ++k) {
        path.x[k] = obs.pred[0].x[k - 1];
        path.y[k] = obs.pred[0].y[k - 1];
    }
    rp_core::ReferenceLine ref;
    ref.init(cfg.ref);
    check(rp_core::build_planning_risk_grid(cfg, obs, ref, &path, 1, risk.data(), xs.data(), ys.data()) == RP_OK,
          cfg.planner_mode, "failed to reconstruct single-actor grid");
    double sum = 0.;
    for (int k = 0; k < out.n; ++k) {
        sum += rp_risk_sample_bilinear(risk.data(), grid.ny, grid.nx, xs.data(), ys.data(),
                                       out.plan[k].x, out.plan[k].y);
    }
    return sum;
}

void test_boundary_and_normalization(int mode) {
    const auto cfg = config(mode);
    auto obs = observation(cfg);
    // Start at s=0. Both observations lie before the start of the reference line.
    add_actor(obs, cfg, 0, -2., cfg.lane_width, cfg.v_des, cfg.v_des);
    const auto boundary = solve(cfg, obs);
    const double expected_map = map_exposure(cfg, obs, boundary);
    check(std::fabs(boundary.risk_cost - expected_map) < 1e-9, mode,
          "at exactly 2 m behind the actor must retain its original grid exposure");
    add_actor(obs, cfg, 0, -2.001, cfg.lane_width, cfg.v_des, cfg.v_des);
    const auto behind = solve(cfg, obs);
    // Longitudinal footprints overlap. One lane of lateral separation gives exp(-2).
    const double expected_rear = mode == RP_PLANNER_DP ? cfg.plan.N * std::exp(-2.) : 0.;
    check(std::fabs(behind.risk_cost - expected_rear) < 1e-9, mode,
          "beyond 2 m the rear actor leaves the grid; MCTS in the root lane has no rear exposure");

    obs = observation(cfg);
    add_actor(obs, cfg, 0, 3., 0.8, 1., 1.);
    obs.agents[0].width = 0.1;
    auto narrow = cfg;
    narrow.veh.width = 0.2;
    narrow.mcts.col_d = 0.2;
    const auto front = solve(narrow, obs);
    add_actor(obs, narrow, 1, -8., -narrow.lane_width, narrow.v_des, narrow.v_des);
    const auto mixed = solve(narrow, obs);
    obs.agents[0].valid = obs.pred[0].valid = 0;
    const auto rear = solve(narrow, obs);
    check(front.risk_cost > 0.01 && std::fabs(mixed.risk_cost - rear.risk_cost - front.risk_cost) < 1e-9,
          mode, "adding a rear vehicle must leave the normalized front map contribution unchanged");

    obs.agents[0].valid = obs.pred[0].valid = 1;
    const double saved_x = obs.pred[1].x[4];
    obs.pred[1].x[4] = std::numeric_limits<double>::quiet_NaN();
    const auto invalid_rear = solve(narrow, obs);
    check(std::fabs(invalid_rear.risk_cost - front.risk_cost) < 1e-9, mode,
          "a nonfinite point must discard the entire rear contribution and preserve the front map");
    obs.pred[1].x[4] = saved_x;
    obs.pred[0].y[4] = std::numeric_limits<double>::infinity();
    const auto invalid_front = solve(narrow, obs);
    check(std::fabs(invalid_front.risk_cost - rear.risk_cost) < 1e-9, mode,
          "a nonfinite front trajectory must leave only the valid rear distance term");
}

void test_near_rear_in_root_lane(int mode) {
    auto cfg = config(mode);
    auto obs = observation(cfg);
    obs.ego.x = 30.;
    obs.ego.y = 0.55;
    cfg.veh.width = cfg.mcts.col_d = 0.2;
    for (double &d : cfg.dp.l_set) d = obs.ego.y;

    // Both centers occupy the root lane. Their longitudinal footprints
    // overlap, but the narrow vehicles are side by side without contact.
    add_actor(obs, cfg, 0, obs.ego.x - 1., -0.55, cfg.v_des, cfg.v_des);
    obs.agents[0].width = 0.2;
    const auto same_lane = solve(cfg, obs);
    const double lateral_offset = (obs.ego.y - obs.agents[0].y) / (0.5 * cfg.lane_width);
    const double expected = mode == RP_PLANNER_DP
        ? cfg.plan.N * std::exp(-0.5 * lateral_offset * lateral_offset) : 0.;
    check(map_exposure(cfg, obs, same_lane) > 0.01 && std::fabs(same_lane.risk_cost - expected) < 1e-9,
          mode, "a same-lane car one metre behind must leave the grid even inside the side-by-side band");

    // At the same s offset, an adjacent-lane actor keeps its ordinary grid.
    add_actor(obs, cfg, 0, obs.ego.x - 1., 0.5 * cfg.lane_width + 0.05, cfg.v_des, cfg.v_des);
    obs.agents[0].width = 0.2;
    const auto adjacent = solve(cfg, obs);
    const double adjacent_map = map_exposure(cfg, obs, adjacent);
    check(adjacent_map > 0.01 && std::fabs(adjacent.risk_cost - adjacent_map) < 1e-9, mode,
          "an adjacent-lane car one metre behind must remain in the grid");

    add_actor(obs, cfg, 0, obs.ego.x, -0.55, cfg.v_des, cfg.v_des);
    obs.agents[0].width = 0.2;
    const auto alongside = solve(cfg, obs);
    const double alongside_map = map_exposure(cfg, obs, alongside);
    check(alongside_map > 0.01 && std::fabs(alongside.risk_cost - alongside_map) < 1e-9, mode,
          "equal longitudinal centers in the root lane still contribute to the original grid");
}

void test_forecast_and_far_corridor(int mode) {
    auto cfg = config(mode);
    auto obs = observation(cfg);
    obs.ego.x = 30.;
    add_actor(obs, cfg, 0, obs.ego.x - 9., 0., cfg.v_des, cfg.v_des + 4.);
    const auto catching = solve(cfg, obs);
    const double start_gap = 9. - 0.5 * (cfg.veh.length + obs.agents[0].length);
    double expected = std::exp(-start_gap / (0.5 * 1.75));
    for (int k = 1; k < cfg.plan.N; ++k) {
        const double gap = start_gap - 4. * k * cfg.plan.dt;
        expected += std::exp(-gap / (4. * 1.75));
    }
    const double expected_straight = mode == RP_PLANNER_DP ? expected : 0.;
    check(std::fabs(catching.risk_cost - expected_straight) < 1e-8, mode,
          "straight-lane exposure must match the active planner's rear policy");

    // Rotate the entire scene by 90 degrees. A rear vehicle now has the same
    // world x as ego; only projected road position and velocity identify it.
    auto vertical = cfg;
    vertical.ref.n = 2;
    vertical.ref.y[1] = 100.;
    auto rotated = obs;
    const double vertical_yaw = std::acos(-1.) * 0.5;
    rotated.ego.y = obs.ego.x;
    rotated.ego.x = 0.;
    rotated.ego.yaw = vertical_yaw;
    auto &vehicle = rotated.agents[0];
    vehicle.y = obs.agents[0].x;
    vehicle.x = 0.;
    vehicle.yaw = vertical_yaw;
    vehicle.vy = vehicle.vx;
    vehicle.vx = 0.;
    for (int k = 0; k < rotated.pred[0].n; ++k) {
        rotated.pred[0].y[k] = obs.pred[0].x[k];
        rotated.pred[0].x[k] = 0.;
    }
    const auto on_vertical = solve(vertical, rotated);
    check(std::fabs(on_vertical.risk_cost - expected_straight) < 1e-8, mode,
          "rotating the reference line and all vehicles must preserve rear exposure");

    obs.agents[0].vx = std::numeric_limits<double>::quiet_NaN();
    const auto inferred = solve(cfg, obs);
    const double observed_root = std::exp(-start_gap / (0.5 * 1.75));
    const double forecast_root = std::exp(-start_gap / (4. * 1.75));
    const double expected_inferred = mode == RP_PLANNER_DP ? expected - observed_root + forecast_root : 0.;
    check(std::fabs(inferred.risk_cost - expected_inferred) < 1e-8,
          mode, "when measured velocity is unavailable the root must use the first forecast displacement");

    cfg.plan.T = 3.;
    cfg.plan.N = 61;
    add_actor(obs, cfg, 0, obs.ego.x - 18.2, -cfg.lane_width, cfg.v_des - 0.8, cfg.v_des - 0.8);
    const auto receding = solve(cfg, obs);
    check(receding.risk_cost < 1e-5, mode,
          "a slower car 18.2 m behind in the adjacent lane must leave negligible three-second exposure");
}

void test_lane_decisions(int mode) {
    auto cfg = config(mode);
    cfg.dp.l_set[0] = -cfg.lane_width;
    cfg.dp.l_set[2] = cfg.lane_width;
    cfg.dp.w_lat = cfg.dp.w_change = 0.;
    cfg.dp.max_step = cfg.lane_width;
    cfg.dp.trigger_time = cfg.dp.Lc_time = cfg.plan.T;
    const auto clear = solve(cfg, observation(cfg));
    for (int side : {-1, 1}) {
        auto obs = observation(cfg);
        add_actor(obs, cfg, 0, -8., side * cfg.lane_width, cfg.v_des + 4., cfg.v_des + 4.);
        const auto chosen = solve(cfg, obs);
        if (mode == RP_PLANNER_DP) {
            check(chosen.n && side * chosen.plan[chosen.n - 1].y < -0.9 * cfg.lane_width, mode,
                  "mirroring an approaching rear vehicle must reverse the preferred target lane");
        } else {
            check(chosen.n_actions == 1 && chosen.actions[0] == clear.actions[0] && chosen.risk_cost == 0.,
                  mode, "a semantic turn with steering fixed at zero must score like a clear root lane");
        }
    }
}

void test_rear_collision() {
    auto cfg = config(RP_PLANNER_MCTS);
    cfg.mcts.use_risk = 0;
    auto obs = observation(cfg);
    add_actor(obs, cfg, 0, -4.8, 0., cfg.v_des + 8., cfg.v_des + 8.);
    const auto brake = solve(cfg, obs, RP_ERR_PLAN_INFEASIBLE);
    check(brake.n_actions == 0, cfg.planner_mode, "a rear-end collision on all nine edges must produce no action");
}

void test_decision_before_road_start(int mode) {
    auto cfg = config(mode);
    cfg.v_des = 0.;
    cfg.dp.l_set[0] = -cfg.lane_width;
    cfg.dp.l_set[2] = cfg.lane_width;
    cfg.dp.w_lat = cfg.dp.w_change = 0.;
    cfg.dp.max_step = cfg.lane_width;
    cfg.dp.trigger_time = cfg.dp.Lc_time = cfg.plan.T;
    // The near/slow rear dominates the far/fast one. If ego s is clamped
    // to zero, the fictitious extra 20 m makes the fast rear dominate instead.
    for (double ego_x : {20., -20.}) {
        auto obs = observation(cfg);
        obs.ego.x = ego_x;
        add_actor(obs, cfg, 0, ego_x - 6., cfg.lane_width, 0.5, 0.5);
        add_actor(obs, cfg, 1, ego_x - 36., -cfg.lane_width, 4., 4.);
        const auto chosen = solve(cfg, obs);
        if (mode == RP_PLANNER_DP) {
            check(chosen.n && chosen.plan[chosen.n - 1].y < -0.9 * cfg.lane_width, mode,
                  "a stationary ego before the road start must retain the same lane decision");
        } else {
            check(chosen.n_actions == 1 && chosen.risk_cost == 0., mode,
                  "a stationary root-lane MCTS candidate must have zero rear exposure before the road start");
        }
    }
}

void test_cached_rear(int mode) {
    auto cfg = config(mode);
    cfg.plan.period = cfg.plan.dt / 2.;
    auto obs = observation(cfg);
    obs.ego.x = 30.;
    const double rear_speed = cfg.v_des + 4.;
    add_actor(obs, cfg, 0, 21., 0., rear_speed, rear_speed);
    obs.agents[0].length = 5.;
    obs.agents[0].width = 1.9;
    rp_planner *planner = nullptr;
    rp_plan_output out{};
    rp_diag diag{};
    rp_status status = rp_create(&cfg, &planner);
    if (status == RP_OK) status = rp_step(planner, &obs, &out, nullptr, nullptr);

    // Trigger a new plan halfway between predictor refreshes. The current
    // observation has no actor or prediction, so only the previous P2 is live.
    obs.t = cfg.plan.period;
    obs.ego.x += obs.ego.vx * obs.t;
    obs.agents[0] = {};
    obs.pred[0] = {};
    if (status == RP_OK) status = rp_step(planner, &obs, &out, nullptr, &diag);
    rp_destroy(planner);
    check(status == RP_OK && diag.replanned && out.n == cfg.plan.N, mode, "cached P2 frame must replan");

    double expected = 0.;
    for (int k = 0; k < cfg.plan.N; ++k) {
        const double elapsed = obs.t + k * cfg.plan.dt;
        const double gap = 9. - 4. * elapsed - (cfg.veh.length + 5.) * 0.5;
        expected += std::exp(-gap / (4. * 1.75));
    }
    const double expected_straight = mode == RP_PLANNER_DP ? expected : 0.;
    check(std::fabs(out.risk_cost - expected_straight) < 1e-8, mode,
          "a rear track between refreshes must use its interpolated current position and speed");
}

void test_lane_change_rear_threshold() {
    constexpr double width = 3.5;
    constexpr double ego_s = 20.;
    constexpr double ego_speed = 11.;
    const int mode = RP_PLANNER_MCTS;
    for (int side : {-1, 1}) {
        const double d = side * (width * 0.5 + 0.01);
        constexpr double half_length = 2.;
        rp_core::RearVehicleSample other{ego_s - 100., side * width, ego_speed + 0.25, 2.25};
        auto risk = [&](int root, double ego_d) {
            return rp_core::lane_change_rear_risk(root, ego_s, ego_d, ego_speed, half_length, other, width);
        };
        const auto far = risk(0, d);
        check(far.exposure > 0. && far.exposure < 1e-20 && !far.freeze, mode,
              "a distant slightly faster rear vehicle contributes only soft exposure");
        other.speed = ego_speed + 2.;
        const double threshold_gap = 1.75 * 2. * std::log(3.);
        other.s = ego_s - half_length - other.half_length - threshold_gap - 0.02;
        const auto below = risk(0, d);
        other.s += 0.04;
        const auto above = risk(0, d);
        check(!below.freeze && std::fabs(below.exposure - std::exp(-0.02 / 3.5)) < 1e-12 &&
              above.freeze && std::fabs(above.exposure - std::exp(0.02 / 3.5)) < 1e-12, mode,
              "crossing the unit threshold in the new lane must toggle hard freezing");
        check(risk(0, side * (width * 0.5 - 0.01)).exposure == 0. && risk(side, d).exposure == 0., mode,
              "remaining in the root lane cannot freeze a candidate");
        other.d = 0.;
        check(risk(0, d).exposure == 0. && !risk(0, d).freeze, mode,
              "a faster vehicle in another lane must contribute no exposure");
        other.d = side * width;
        other.s = ego_s;
        check(risk(0, d).exposure == 0., mode, "equal longitudinal centers do not identify a rear vehicle");
        other.s = ego_s + 0.01;
        check(risk(0, d).exposure == 0., mode, "a vehicle ahead does not freeze the candidate");
        other.s = ego_s - 0.01;
        other.speed = ego_speed + 0.5e-9;
        check(!risk(0, d).freeze, mode, "round-off in an equal longitudinal speed cannot freeze a candidate");
        other.speed = ego_speed - 1.;
        const auto slow = risk(0, d);
        check(slow.exposure > 0. && !slow.freeze, mode, "a slower rear permits soft exposure without freezing");
        other.d = 0.;
        other.speed = ego_speed + 1.;
        check(risk(side, 0.).freeze, mode, "a move from an outer root lane into the center is also protected");
    }
}

void test_fast_rear_freeze() {
    const int mode = RP_PLANNER_MCTS;
    auto cfg = config(mode);
    cfg.mcts.use_risk = 0;
    cfg.mcts.use_lane = 0; // Keep clear-road crossings tied with straight travel for the matched-seed controls.
    cfg.mcts.iterations = 1;
    cfg.mcts.delta_max = 0.5;
    cfg.plan.T = cfg.plan.stage_T = 1.5;
    cfg.plan.N = 31;
    cfg.plan.substeps = 30;
    const double width = cfg.lane_width;
    auto empty = observation(cfg);
    empty.ego.x = 120.;

    // With one attempted edge, a rejected action cannot be masked by choosing
    // a sibling. Select the seeds by their clear-road maneuvers via the public API.
    int seeds[2]{};
    for (int seed = 1; seed <= 40 && (!seeds[0] || !seeds[1]); ++seed) {
        cfg.seed = seed;
        const auto plan = solve(cfg, empty);
        if (plan.n_actions != 1 || std::fabs(plan.plan[plan.n - 1].y) < width * 0.5) continue;
        seeds[plan.plan[plan.n - 1].y > 0.] = seed;
    }
    check(seeds[0] && seeds[1], mode, "clear-road controls must cross into both adjacent lanes");
    if (!seeds[0] || !seeds[1]) return;
    for (int side : {-1, 1}) {
        cfg.seed = seeds[side > 0];
        auto obs = empty;
        add_actor(obs, cfg, 0, obs.ego.x - 16., side * width, cfg.v_des + 4., cfg.v_des + 4.);
        const auto blocked = solve(cfg, obs, RP_ERR_PLAN_BUDGET);
        check(blocked.n_actions == 0, mode, "a threshold-exceeding rear freezes an actual crossing with soft scoring off");

        auto short_edge = cfg;
        short_edge.plan.T = short_edge.plan.stage_T = 0.5;
        short_edge.plan.N = 11;
        short_edge.plan.substeps = 10;
        const auto partial = solve(short_edge, obs);
        const int group = side > 0 ? 1 : 2;
        check(partial.n_actions == 1 && partial.actions[0] / 3 == group &&
              std::fabs(partial.plan[partial.n - 1].y) < width * 0.5, mode,
              "a turn command that physically stays in the root lane must remain selectable");

        add_actor(obs, cfg, 0, obs.ego.x - 100., side * width, cfg.v_des + 0.25, cfg.v_des + 0.25);
        const auto far = solve(cfg, obs);
        check(far.n_actions == 1 && far.actions[0] / 3 == group && far.risk_cost > 0., mode,
              "a distant slightly faster rear permits the crossing and leaves positive soft exposure");

        const double slow_speed = cfg.v_des - 2.;
        add_actor(obs, cfg, 0, obs.ego.x - 6., side * width, slow_speed, slow_speed);
        const auto slow = solve(cfg, obs);
        check(slow.n_actions == 1 && slow.actions[0] / 3 == group, mode, "a slower rear permits the same crossing");
        double expected = 0.;
        for (int k = 1; k < slow.n; ++k) {
            const auto &p = slow.plan[k];
            if (p.y * side <= width * 0.5) continue;
            const double ego_half = 0.5 * (cfg.veh.length * std::fabs(std::cos(p.yaw)) +
                                           cfg.veh.width * std::fabs(std::sin(p.yaw)));
            const double rear_s = obs.agents[0].x + k * cfg.plan.dt * slow_speed;
            const double gap = p.x - rear_s - ego_half - 0.5 * obs.agents[0].length;
            expected += std::exp(-std::max(0., gap) / (1.75 * 0.5));
        }
        check(expected > 0.01 && std::fabs(slow.risk_cost - expected) < 1e-8, mode,
              "only published points that have entered the rear vehicle's lane may accumulate soft risk");
        add_actor(obs, cfg, 0, obs.ego.x - 6., -side * width, slow_speed, slow_speed);
        const auto other_lane = solve(cfg, obs);
        check(other_lane.n_actions == 1 && other_lane.actions[0] / 3 == group && other_lane.risk_cost == 0., mode,
              "a rear vehicle in the other adjacent lane must not contribute during a lane change");

        // This actor starts alongside/ahead, falls behind, briefly moves faster
        // while ego occupies its lane, then slows again by the end of the edge.
        // All longitudinal gaps at the speed pulse exceed a vehicle length.
        const double start = obs.ego.x + (side > 0 ? 1. : 0.);
        add_actor(obs, cfg, 0, start, side * width, 1., 1.);
        auto &p = obs.pred[0];
        double x = start;
        for (int k = 0; k < p.n; ++k) {
            const double speed = k >= 19 && k < 22 ? cfg.v_des + 12. : 1.;
            x += speed * cfg.plan.dt;
            p.x[k] = x;
        }
        const auto mid_edge = solve(cfg, obs, RP_ERR_PLAN_BUDGET);
        check(mid_edge.n_actions == 0, mode,
              "a faster rear at an intermediate sample must freeze even if classified ahead at the root");

        // The initial heading points back toward the root lane. Linear output
        // smoothing crosses early; the integrated edge enters safely later.
        // A brief speed pulse should retain the action and publish its raw path.
        obs = empty;
        obs.ego.y = side * 1.55;
        obs.ego.yaw = -side * 0.15;
        const auto smooth = solve(cfg, obs);
        check(smooth.n_actions == 1 && smooth.plan[8].y * side > width * 0.5, mode,
              "clear-road smoothed trajectory must enter the new lane by 0.40 s");
        const double rear_x = obs.ego.x - 10.;
        add_actor(obs, cfg, 0, rear_x, side * width, 1., 1.);
        x = rear_x;
        for (int k = 0; k < obs.pred[0].n; ++k) {
            x += cfg.plan.dt * (k >= 6 && k < 10 ? cfg.v_des + 12. : 1.);
            obs.pred[0].x[k] = x;
        }
        const auto replayed = solve(cfg, obs);
        check(replayed.n_actions == 1 && replayed.actions[0] == smooth.actions[0] &&
              replayed.plan[replayed.n - 1].y * side > width * 0.5, mode,
              "smoothing conflicts must retain the later safe crossing of the integrated edge");
        for (int k = 7; k <= 10; ++k)
            check(replayed.plan[k].y * side < width * 0.5, mode,
                  "published trajectory must remain in the root lane throughout the faster-rear pulse");
    }
}

} // namespace

int main() {
    for (int mode : {RP_PLANNER_MCTS, RP_PLANNER_DP}) {
        test_boundary_and_normalization(mode);
        test_near_rear_in_root_lane(mode);
        test_forecast_and_far_corridor(mode);
        test_lane_decisions(mode);
        test_decision_before_road_start(mode);
        test_cached_rear(mode);
    }
    test_rear_collision();
    test_lane_change_rear_threshold();
    test_fast_rear_freeze();
    if (failures == 0) std::puts("rear vehicle planner integration tests passed");
    return failures == 0 ? 0 : 1;
}
