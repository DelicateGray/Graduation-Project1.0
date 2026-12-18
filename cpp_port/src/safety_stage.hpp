#pragma once

#include <cstdlib>

namespace rp_core {

// Each CarSim process runs one configuration. The production default includes
// all three revisions; the runner records the selected stage for paired trials.
inline int safety_stage() {
    static const int stage = [] {
        const char *value = std::getenv("RP_SAFETY_STAGE");
        if (value && value[0] >= '0' && value[0] <= '3' && value[1] == '\0')
            return value[0] - '0';
        return 3;
    }();
    return stage;
}

} // namespace rp_core
