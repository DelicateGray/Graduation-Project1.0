#pragma once

#include "risk_planner_api.h"
#include <array>
#include <cmath>

namespace rp_core {

using KernelOrientations = std::array<double, RP_PREDICTION_AGENTS>;

bool front_rotated_kernel_supported();
bool lane_half_supported();

// Front-actor rotation and conflict amplitude can be enabled independently.
rp_status configure_front_rotated_kernel(rp_planner *planner);
// Enable compact lateral support. The radius must exceed 1 m and stay below
// both 3.5 m and the lane width. Older layouts return RP_ERR_NOT_IMPLEMENTED.
rp_status configure_lane_half(rp_planner *planner, double lane_half_m);
// Applied stage-zero angles. Empty slots and frames without a successful
// MPC command report NaN, including frames driven by the independent brake.
const KernelOrientations &last_kernel_orientations(const rp_planner &planner);

// The classification uses the current measured centres and ego heading,
// once for this horizon. A later crossing of the ego station does not change
// the selected coordinate frame within the current solve.
inline void fill_front_kernel_orientations(const rp_ego_state &ego, const rp_agent_state &actor,
                                           const double *x, const double *y, int nodes,
                                           double *angles, int stride, bool has_forecast = true) {
    const double ahead = (actor.x - ego.x) * std::cos(ego.yaw) + (actor.y - ego.y) * std::sin(ego.yaw);
    const bool rotate = actor.valid && ahead > 1e-9;
    double yaw = rotate ? actor.yaw : 0.0;
    for (int k = 0; k < nodes; ++k) {
        if (rotate && has_forecast && k > 0) {
            const double dx = x[k] - x[k-1], dy = y[k] - y[k-1];
            // Prediction supplies XY, no orientation. Use the arriving
            // segment tangent and hold the last heading when stationary.
            // A slot acquired between predictor refreshes has no tangent yet.
            if (std::hypot(dx, dy) > 1e-5) yaw = std::atan2(dy, dx);
        }
        angles[k * stride] = yaw;
    }
}

} // namespace rp_core
