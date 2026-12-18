#pragma once

#include <algorithm>
#include <cmath>

namespace rp_core {

// Frenet center, road-tangent speed and projected longitudinal half-length
// of a predicted vehicle at one planning sample.
struct RearVehicleSample {
    double s;
    double d;
    double speed;
    double half_length;
};

// Use the ego candidate and rear prediction at the same instant. The risk
// peaks when their longitudinal footprints meet in the candidate target lane.
inline double rear_gap_risk(double ego_s, double ego_speed, double ego_half_length,
                            double target_d, const RearVehicleSample& rear, double lane_width) {
    constexpr double time_scale_s = 1.75;
    constexpr double min_closing_speed_mps = 0.5;
    const double longitudinal_offset = ego_s - rear.s;
    const double gap = std::max(0.0, std::abs(longitudinal_offset) - ego_half_length - rear.half_length);
    const double approach = longitudinal_offset >= 0.0 ? rear.speed - ego_speed : ego_speed - rear.speed;
    const double closing_speed = std::max(approach, min_closing_speed_mps);
    const double time_gap = gap / closing_speed;
    const double lateral_offset = (target_d - rear.d) / (lane_width * 0.5);
    return std::exp(-time_gap / time_scale_s - 0.5 * lateral_offset * lateral_offset);
}

struct LaneChangeRearRisk {
    double exposure = 0.0;
    bool freeze = false;
};

// One vehicle, one synchronized sample. Equal longitudinal centers are
// handled by the separate geometric collision check.
inline LaneChangeRearRisk lane_change_rear_risk(int root_lane, double ego_s, double ego_d,
                                                double ego_tangent_speed, double ego_half_length,
                                                const RearVehicleSample& vehicle, double lane_width) {
    const auto lane = std::llround(ego_d / lane_width);
    if (lane == root_lane || vehicle.s >= ego_s ||
        std::llround(vehicle.d / lane_width) != lane) return {};
    constexpr double speed_scale_mps = 1.0;
    constexpr double freeze_threshold = 1.0;
    const double delta_v = vehicle.speed - ego_tangent_speed;
    const double gain = 1.0 + std::max(0.0, delta_v) / speed_scale_mps;
    const double exposure = gain * rear_gap_risk(ego_s, ego_tangent_speed, ego_half_length,
                                                 lane * lane_width, vehicle, lane_width);
    // Position differencing can round equal speeds apart by a few ulps.
    return {exposure, delta_v > 1e-9 && exposure >= freeze_threshold};
}

} // namespace rp_core
