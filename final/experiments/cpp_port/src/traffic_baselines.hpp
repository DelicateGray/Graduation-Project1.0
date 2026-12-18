#pragma once

#include "reference_line.hpp"
#include <vector>

namespace rp_core {
bool plan_traffic_baseline(const rp_config &cfg, const ReferenceLine &ref,
                           const rp_observation &obs, const std::vector<rp_polyline> &pred,
                           int &target_lane, bool &changing, rp_plan_output &out, int &nodes);
}
