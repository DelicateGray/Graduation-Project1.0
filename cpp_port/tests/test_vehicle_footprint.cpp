#include "vehicle_geometry.hpp"
#include "acados_solver_cbf_mpc_model.h"
#include "cbf_mpc_model_constraints/cbf_mpc_model_constraints.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

int main() {
    using rp_geometry::VehicleBox;
    // Archived third-chapter cut-out, seed 3, first contact at 13.05 s.
    const VehicleBox ego(0, 0, -.056347, 4.69, 1.85);
    const VehicleBox lead(4.8617, 1.6648, 0, 5.09, 1.88);
    if (!rp_geometry::overlap(ego, lead) || !rp_geometry::overlap(lead, ego) ||
        rp_geometry::overlap(ego, VehicleBox(4.8617, 2.2, 0, 5.09, 1.88))) {
        std::fprintf(stderr, "Cut-out footprint regression\n");
        return 1;
    }
    // The same center is on the road when parallel and outside when rotated.
    if (VehicleBox(0, 3.6963, 0, 4.69, 1.85).outside_straight_road(5.25) ||
        !VehicleBox(0, 3.6963, .299555, 4.69, 1.85).outside_straight_road(5.25)) return 2;

    double x[CBF_MPC_MODEL_NX]{}, u[CBF_MPC_MODEL_NU]{}, p[CBF_MPC_MODEL_NP]{};
    double path[CBF_MPC_MODEL_NH]{}, terminal[4]{};
    const double *path_arg[] = {x, u, nullptr, p}, *end_arg[] = {x, p};
    double *path_res[] = {path}, *end_res[] = {terminal};
    const int offset = 4 * (CBF_MPC_MODEL_NSH - 1) + 4;
    // Shifted, rotated road and non-default vehicle dimensions also cover the
    // runtime parameter ordering used in both generated CasADi functions.
    p[offset] = -.6; p[offset+1] = .8; p[offset+2] = 1.2;
    p[offset+3] = 2.65; p[offset+4] = 1.1;
    x[0] = 3.5; x[1] = 4.1; x[3] = 10.0;
    for (double yaw : {-.5, 0.0, .299555, 1.2}) {
        x[2] = yaw;
        cbf_mpc_model_constr_h_fun(path_arg, path_res, nullptr, nullptr, nullptr);
        cbf_mpc_model_constr_h_e_fun(end_arg, end_res, nullptr, nullptr, nullptr);
        rp_geometry::Vec2 corners[4];
        VehicleBox(x[0], x[1], yaw, 5.3, 2.2).corners(corners);
        double expected[4];
        for (int i = 0; i < 4; ++i)
            expected[i] = -.6*corners[i].x + .8*corners[i].y - 1.2;
        std::sort(expected, expected+4);
        std::sort(terminal, terminal+4);
        double *generated = path + CBF_MPC_MODEL_NH - 4;
        std::sort(generated, generated+4);
        for (int i = 0; i < 4; ++i) {
            if (std::fabs(expected[i]-terminal[i]) > 1e-10 ||
                std::fabs(expected[i]-generated[i]) > 1e-10) return 3;
        }
    }
    return 0;
}
