#pragma once

#include "risk_planner_api.h"
#include <array>
#include <vector>

namespace rp_core {
using PreviewPath = std::vector<std::array<double, 2>>;
// 仿真界面专用的只读求解结果，保留现有对外 C 接口。
PreviewPath last_mpc_path(const rp_planner &planner);
}
