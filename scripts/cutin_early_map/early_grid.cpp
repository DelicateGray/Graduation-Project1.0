// Linker hook retained for the archived all-method early-map A/B experiment.
#include "../../cpp_port/src/early_risk_map.hpp"

extern "C" rp_status __wrap_rp_risk_build_grid(const rp_risk_params *params, const rp_polyline *paths,
                                               int count, double ego_x, double *grid,
                                               double *xs, double *ys) {
    return rp_core::build_early_risk_grid(params, paths, count, ego_x, grid, xs, ys);
}
