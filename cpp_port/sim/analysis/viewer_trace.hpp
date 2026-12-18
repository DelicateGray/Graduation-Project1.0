#pragma once

#include "metrics.hpp"
#include <ostream>

namespace rp_sim {
void write_viewer_frame(std::ostream &out, const StepSample &sample,
                        const rp_planner &planner, const rp_config &cfg);
}
