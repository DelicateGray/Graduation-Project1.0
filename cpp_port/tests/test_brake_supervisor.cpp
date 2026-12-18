#include "brake_supervisor.hpp"
#include <cstdio>

int main() {
    using Mode = rp_core::LeadBrakeDemand::Mode;
    for (double side : {-1.,1.}) {
        rp_config road{};
        road.planner_mode=RP_PLANNER_MCTS;
        road.mpc.Ts=.025;
        road.lane_width=3.5;
        road.veh.length=4.69;
        road.veh.width=1.85;
        rp_observation s{};
        s.ego.vx=16.;
        s.agents[0]={1,10.,side*2.4,-side*.08,11.,-side*.9,5.,1.9};
        s.agents[1]={1,3.5,-side*3.5,0.,12.5,0.,5.,1.9};
        constexpr int n=51;
        double x[n]{}, zero[n]{}, actors[2*n*RP_PREDICTION_AGENTS]{};
        bool valid[RP_PREDICTION_AGENTS]{true,true};
        for (int k=0; k<n; ++k) {
            const double t=k*road.mpc.Ts;
            x[k]=16.*t;
            auto row=actors+2*k*RP_PREDICTION_AGENTS;
            row[0]=10.+11.*t; row[1]=side*(2.4-.9*t);
            row[2]=3.5+12.5*t; row[3]=-side*3.5;
        }
        const rp_core::LeadBrakePreview p{x,zero,zero,actors,valid,n};
        auto mode=[&]() { return rp_core::LeadBrakeSupervisor{}.step(s,road,p,true).mode; };
        if (mode()!=Mode::Emergency) return 65;
        valid[1]=false;
        if (mode()!=Mode::None) return 66;
        valid[1]=true;
        road.planner_mode=RP_PLANNER_LANE;
        if (mode()!=Mode::None) return 67;
        road.planner_mode=RP_PLANNER_MCTS;
        for (int k=0; k<n; ++k) actors[2*k*RP_PREDICTION_AGENTS+2]+=20.;
        if (mode()!=Mode::None) return 68;
    }
    rp_config cfg{};
    cfg.veh.width = 1.85;
    cfg.veh.length = 4.69;
    rp_observation obs{};
    obs.ego.vx = 16.5;
    rp_agent_state &a = obs.agents[0];
    a = {1, 25., 0., 0., 16.5, 0., 5., 1.9};
    rp_core::LeadBrakeSupervisor supervisor;
    if (supervisor.step(obs, cfg).mode != Mode::None) return 1;

    // Differentiated lead braking triggers the service reference while the
    // two vehicles still have almost the same instantaneous speed.
    bool service_seen = false;
    for (int k = 1; k <= 12; ++k) {
        obs.t = k * .025;
        a.vx = 16.5 - 8. * obs.t;
        a.x = 25. + 16.5 * obs.t - 4. * obs.t * obs.t;
        obs.ego.x = 16.5 * obs.t;
        const auto d = supervisor.step(obs, cfg);
        if (d.mode == Mode::Slow && d.speed_cap < obs.ego.vx) service_seen = true;
    }
    if (!service_seen) return 2;
    // Prefer the more severe of two threats. Occupancy in an adjacent lane
    // and a stationary actor behind the vehicle do not trigger braking.
    obs.agents[1] = {1, obs.ego.x + 9., 0., 0., 0., 0., 5., 1.9};
    obs.t += .025;
    if (supervisor.step(obs, cfg).mode != Mode::Emergency) return 3;
    supervisor.reset();
    obs.agents[1].y = 3.5;
    obs.agents[0].x = obs.ego.x - 10.;
    if (supervisor.step(obs, cfg).mode != Mode::None) return 4;

    // No latched emergency or frozen integral may leak into a fresh trip.
    a.valid = 0;
    obs.agents[1].valid = 0;
    rp_core::BrakeActuator actuator;
    bool holding = false;
    if (actuator.torque(15., .025, holding) != -650. || holding) return 5;
    if (actuator.torque(-.05, .025, holding) <= 0. || !holding) return 6;
    actuator.reset();
    if (actuator.torque(15., .025, holding) != -650. || holding) return 7;

    // Straight road: a yaw change can put the lead outside the old heading
    // gate even with only 25 cm of road-normal displacement.
    cfg.mpc.Ts = .025;
    cfg.mpc.N = 2;
    auto begin_follow = [&]() {
        supervisor.reset();
        obs = {};
        obs.ego.vx = 12.;
        a = {1, 18., 0., 0., 5., 0., 5.27, 1.95};
        return supervisor.step(obs, cfg).mode == Mode::Slow;
    };
    auto advance = [&]() {
        obs.t += cfg.mpc.Ts;
        obs.ego.x += obs.ego.vx * cfg.mpc.Ts;
        a.x += a.vx * cfg.mpc.Ts;
    };
    if (!begin_follow()) return 8;
    advance();
    obs.ego.y = .25;
    obs.ego.yaw = .12;
    if (supervisor.step(obs, cfg).mode != Mode::Slow) return 9;
    // The cap is recomputed, never latched after closing has stopped.
    advance();
    obs.ego.vx = 4.;
    if (supervisor.step(obs, cfg).mode != Mode::None || supervisor.has_protected_lead()) return 10;
    obs.ego.vx = 12.;
    advance();
    if (supervisor.step(obs, cfg).mode != Mode::None) return 11;

    // Just clear on the road now, but a return to the occupied strip in the
    // shifted path still needs longitudinal protection. A clear path releases it.
    if (!begin_follow()) return 12;
    advance();
    obs.ego.y = 1.92;
    double x[] = {.3, .6, .9}, y[] = {1.92, 1.91, 1.89}, yaw[] = {0., 0., 0.};
    double actors[3 * 2 * RP_PREDICTION_AGENTS]{};
    for (int k = 0; k < 3; ++k) actors[2 * k * RP_PREDICTION_AGENTS] = a.x + k * .125;
    bool fresh[RP_PREDICTION_AGENTS] = {true};
    rp_core::LeadBrakePreview path{x, y, yaw, actors, fresh, 3};
    if (supervisor.step(obs, cfg, path).mode != Mode::Slow) return 13;
    advance();
    y[2] = 1.93;
    if (supervisor.step(obs, cfg, path).mode != Mode::None) return 14;
    if (!begin_follow()) return 15;
    advance();
    obs.ego.y = 1.92;
    y[2] = 1.89;
    fresh[0] = false;
    if (supervisor.step(obs, cfg, path).mode != Mode::None) return 16;

    // Reusing a slot or skipping a control tick cannot extend the cap.
    if (!begin_follow()) return 17;
    advance();
    obs.ego.yaw = .15;
    a.width += .2;
    if (supervisor.step(obs, cfg).mode != Mode::None) return 18;
    if (!begin_follow()) return 19;
    advance();
    advance();
    obs.ego.yaw = .15;
    if (supervisor.step(obs, cfg).mode != Mode::None) return 20;
    if (!begin_follow()) return 21;
    advance();
    obs.ego.yaw = .15;
    a.valid = 0;
    if (supervisor.step(obs, cfg).mode != Mode::None || supervisor.has_protected_lead()) return 22;
    advance();
    a.valid = 1;
    if (supervisor.step(obs, cfg).mode != Mode::None) return 23;

    // A lateral neighbour is never newly admitted by a future path alone.
    supervisor.reset();
    obs.ego.yaw = 0.;
    obs.ego.y = 0.;
    a.y = 3.5;
    fresh[0] = true;
    if (supervisor.step(obs, cfg, path).mode != Mode::None) return 24;

    // Post-brake following is opt-in, per actor and retained through the
    // external actuator's minimum hold and one-tick release.
    cfg.v_des = 16.;
    auto follow = [&]() { return supervisor.step(obs, cfg, {}, true); };
    auto release = [&](bool enabled) {
        supervisor.reset();
        obs = {};
        obs.ego.vx = 3.35;
        a = {1, 7.01, 0., 0., 3., 0., 5.27, 1.95};
        if (supervisor.step(obs, cfg, {}, enabled).mode != Mode::Emergency) return false;
        obs.ego.vx = 3.;
        for (int k = 0; k < 40; ++k) {
            advance();
            const auto d = supervisor.step(obs, cfg, {}, enabled);
            if (k >= 9 && (d.mode != (enabled ? Mode::Slow : Mode::None) || d.following != enabled))
                return false;
        }
        return true;
    };
    if (!release(false) || !release(true)) return 25;
    advance();
    const auto near = follow();
    if (!(near.speed_cap > 0. && near.speed_cap < a.vx)) return 26;
    // The cap can rise above ego speed while a lead pulls away, but cannot
    // jump to cruise. A new emergency always takes priority.
    double cap = near.speed_cap;
    for (int k = 0; k < 30; ++k) {
        advance();
        a.vx += .05;
        const auto d = follow();
        if (!d.following || d.speed_cap - cap > .050001) return 27;
        cap = d.speed_cap;
    }
    if (cap <= obs.ego.vx) return 28;
    obs.agents[1] = {1, obs.ego.x + 6., 0., 0., 0., 0., 5., 1.9};
    advance();
    if (follow().mode != Mode::Emergency) return 29;

    // Lateral separation, a replaced slot, stale data and reset must release
    // the old follow target even when the new observation is close.
    for (int change = 0; change < 6; ++change) {
        if (!release(true)) return 30;
        advance();
        if (change == 0) obs.ego.y = 2.1;
        if (change == 1) a.width += .2;
        if (change == 2) advance();
        if (change == 3) a.valid = 0;
        if (change == 4) supervisor.reset();
        if (change == 5) a.vx += 3.;
        if (follow().mode != Mode::None || supervisor.has_protected_lead()) return 31 + change;
    }
    if (!release(true)) return 37;
    advance();
    cfg.ref.n = 2;
    if (follow().mode != Mode::None || supervisor.has_protected_lead()) return 38;
    cfg.ref.n = 0;
    // A service cap alone does not arm the new controller.
    if (!begin_follow()) return 39;
    advance();
    obs.ego.vx = a.vx;
    if (follow().mode != Mode::None) return 40;

    // Once outside the hard margin, 2 m/s^2 can still be insufficient.
    // The wider exit criterion must never affect initial acquisition.
    auto service_gap = [&](bool enabled) {
        supervisor.reset();
        obs = {};
        obs.ego.vx = 15.;
        a = {1, 11.98, 0., 0., 9., 0., 5.27, 1.95};
        if (supervisor.step(obs, cfg, {}, enabled).mode != Mode::Emergency) return false;
        // At t=.25 the gap is 5.9375 m: above hard + .8 (5.6953)
        // but below the service threshold (7.1531).
        obs.ego.vx = 13.25;
        for (int k = 0; k < 10; ++k) {
            advance();
            const auto d = supervisor.step(obs, cfg, {}, enabled);
            if (k == 9 && (d.mode == Mode::Emergency) != enabled) return false;
        }
        obs.ego.vx = 10.;
        advance();
        return supervisor.step(obs, cfg, {}, enabled).mode != Mode::Emergency;
    };
    if (!service_gap(false) || !service_gap(true)) return 41;
    double torque = -650.;
    for (int k = 0; k < 18; ++k) {
        const double next = rp_core::BrakeActuator::release_torque(torque, 10., .025);
        if (next < torque || next > 0. || next - torque > 37.50001) return 42;
        torque = next;
    }
    if (torque != 0. || rp_core::BrakeActuator::release_torque(-500., .05, .025) != 0. ||
        rp_core::BrakeActuator::release_torque(-500., 1., .025) < -180.) return 43;

    cfg.lane_width = 3.5;
    cfg.planner_mode = RP_PLANNER_MCTS;
    cfg.mcts.v_max = 22.;
    for (double side : {-1., 1.}) {
        if (!release(true)) return 44;
        advance();
        obs.ego.y = side * 2.1;
        const auto d = follow();
        if (d.mode != Mode::None || d.following || d.pass_lane != side * 3.5) return 45;
        advance();
        obs.ego.x = a.x;
        obs.ego.vx = 5.;
        const auto alongside = follow();
        if (alongside.pass_lane != side * 3.5 || std::isfinite(alongside.cruise_cap)) return 46;
        advance();
        obs.ego.x = a.x + 5.1;
        const auto clear = follow();
        if (std::isfinite(clear.pass_lane) || clear.cruise_lane != side * 3.5 ||
            clear.cruise_cap != cfg.v_des) return 47;
        advance();
        obs.ego.vx += .025;
        const auto accelerating = follow();
        if (std::abs(accelerating.cruise_cap - (cfg.v_des - .3)) > 1.e-8) return 54;
        advance();
        if (side > 0.) {
            // A new threat overrides cruise even before returning to the old lane.
            obs.agents[1] = {1, obs.ego.x + 6., obs.ego.y, 0., 0., 0., 5., 1.9};
            const auto imminent = follow();
            if (imminent.mode != Mode::Emergency || std::isfinite(imminent.cruise_cap)) return 55;
        } else {
            advance();
            if (std::isfinite(follow().cruise_lane)) return 56;
        }
    }
    for (int change = 0; change < 5; ++change) {
        if (!release(true)) return 48;
        advance();
        obs.ego.y = 2.1;
        if (change == 0) cfg.planner_mode = RP_PLANNER_LANE;
        if (change == 1) a.vy = .25;
        if (change == 2) a.width += .2;
        if (change == 3) advance();
        if (change == 4) supervisor.reset();
        if (std::isfinite(follow().pass_lane)) return 49 + change;
        cfg.planner_mode = RP_PLANNER_MCTS;
    }
    using Lead = rp_core::LeadBrakeSupervisor;
    if (Lead::pass_alignment(-.8) != 0. || Lead::pass_alignment(.1) != 1. ||
        std::abs(Lead::pass_alignment(-.4) - .5) > 1.e-8) return 58;
    rp_core::LeadBrakeDemand pass;
    rp_ego_state car{};
    car.vx = 4.;
    if (Lead::pass_pacing(pass, car, 1.25) != 0.) return 59;
    pass.pass_speed = 2.;
    for (double side : {-1., 1.}) {
        pass.pass_lane = side * 3.5;
        car.y = side * 3.4;
        pass.pass_gap = 2.6;
        if (Lead::pass_pacing(pass, car, 1.25) != 0.) return 60;
        pass.pass_gap = 1.;
        if (Lead::pass_pacing(pass, car, 1.25) != 1.) return 61;
        car.y = side * 3.45;
        if (std::abs(Lead::pass_pacing(pass, car, 1.25) - .5) > 1.e-8) return 62;
        car.y = side * 3.49;
        if (Lead::pass_pacing(pass, car, 1.25) != 0.) return 63;
        car.y = side * 3.4;
        pass.pass_gap = -.1;
        if (Lead::pass_pacing(pass, car, 1.25) != 0.) return 64;
    }
    if (!Lead::refresh_follow_guess(3.5, .5) || Lead::refresh_follow_guess(4., .2) ||
        Lead::refresh_follow_guess(2., 1.5) || Lead::refresh_follow_guess(0., -.1)) return 57;
    std::puts("Lead vehicle and emergency brake state tests passed.");
    return 0;
}
