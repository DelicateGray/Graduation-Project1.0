#pragma once

#include "risk_planner_api.h"
#include <algorithm>
#include <cmath>

namespace rp_core {

// Straight-line braking reference from the observed pose. Integrate only until
// v=0, including a fractional last sample; the reference then stays at rest.
inline rp_traj_point braking_point(const rp_traj_point &start, double decel, double elapsed) {
    const double stop_time = start.v / decel;
    const double t = std::min(elapsed, stop_time);
    const double distance = t * (start.v - 0.5 * decel * t);
    const double v = t >= stop_time ? 0.0 : start.v - decel * t;
    return {start.x + distance * std::cos(start.yaw), start.y + distance * std::sin(start.yaw),
            start.yaw, v};
}

inline void make_emergency_brake_reference(const rp_observation &obs, const rp_config &cfg,
                                           rp_plan_output &out) {
    out = {};
    out.n = cfg.plan.N;
    const rp_traj_point start{obs.ego.x, obs.ego.y, obs.ego.yaw, std::max(0.0, obs.ego.vx)};
    for (int k = 0; k < out.n; ++k) {
        out.plan[k] = braking_point(start, -cfg.mcts.a_min, k * cfg.plan.dt);
    }
}

} // namespace rp_core
