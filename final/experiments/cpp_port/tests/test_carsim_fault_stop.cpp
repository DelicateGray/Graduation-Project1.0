#include "plants/carsim_plant.hpp"
#include "risk_planner_api.h"
extern "C" {
#include "acados_solver_cbf_mpc_model.h"
}
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace {
constexpr int fault_frame = 20;
int solves = 0;
bool inject_nan = false;
}

extern "C" int __real_cbf_mpc_model_acados_solve(cbf_mpc_model_solver_capsule *);
extern "C" int __wrap_cbf_mpc_model_acados_solve(cbf_mpc_model_solver_capsule *cap) {
    if (solves++ != fault_frame) return __real_cbf_mpc_model_acados_solve(cap);
    if (!inject_nan) return 4;  // The previous, finite solution is still in acados.
    const int status = __real_cbf_mpc_model_acados_solve(cap);
    if (status != 0) return status;
    auto *config = cbf_mpc_model_acados_get_nlp_config(cap);
    auto *dims = cbf_mpc_model_acados_get_nlp_dims(cap);
    auto *out = cbf_mpc_model_acados_get_nlp_out(cap);
    double next[CBF_MPC_MODEL_NX]{};
    ocp_nlp_out_get(config, dims, out, 1, "x", next);
    next[6] = std::numeric_limits<double>::quiet_NaN();
    ocp_nlp_out_set(config, dims, out, 1, "x", next);
    return 0;
}

int main(int argc, char **argv) {
    if (argc != 4 || (std::string(argv[3]) != "nonzero" && std::string(argv[3]) != "nan")) {
        std::fprintf(stderr, "usage: test_carsim_fault_stop TEMPLATE EXISTING_OUTPUT_DIR nonzero|nan\n");
        return 2;
    }
    inject_nan = std::string(argv[3]) == "nan";
    const rp_status fault = inject_nan ? RP_ERR_DIVERGED : RP_ERR_SOLVER;
    rp_config cfg{};
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_LANE;
    cfg.controller_mask = RP_CTRL_TRACKING;
    rp_planner *planner = nullptr;
    if (rp_create(&cfg, &planner) != RP_OK) return 2;
    const double v0 = 60.0 / 3.6;
    rp_sim::CarSimPlant plant(argv[1], true);
    std::string error;
    const std::string output = argv[2];
    if (!plant.init(0, 0, v0, 0.85, 15.0, output, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        rp_destroy(planner);
        return 2;
    }
    std::FILE *csv = std::fopen((output + "/fault_stop.csv").c_str(), "w");
    if (!csv) { rp_destroy(planner); return 2; }
    std::fprintf(csv, "t,x,y,yaw,vx,vy,step_status,solver_status,source,holding,fault,delta,T_fl,T_fr,T_rl,T_rr\n");
    rp_observation obs{};
    obs.ego.vx = v0;
    double initial_command = 0, hold_start = -1, last_x = 0, drift = 0, max_stop_speed = 0, min_v = v0;
    bool valid = true, offroad = false;
    const int intervals = static_cast<int>(std::lround(15.0 / cfg.mpc.Ts));
    for (int k = 0; k <= intervals; ++k) {
        obs.t = k * cfg.mpc.Ts;
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        rp_control_state state{};
        const rp_status status = rp_step(planner, &obs, nullptr, &ctrl, &diag);
        rp_get_last_control_state(planner, &state);
        const auto &e = obs.ego;
        std::fprintf(csv, "%.4f,%.7f,%.7f,%.7f,%.7f,%.7f,%d,%d,%d,%d,%d,%.7f,%.6f,%.6f,%.6f,%.6f\n",
                     obs.t, e.x,e.y,e.yaw,e.vx,e.vy,status,diag.solver_status,state.source,state.holding,state.fault,
                     ctrl.u[0],ctrl.u[1],ctrl.u[2],ctrl.u[3],ctrl.u[4]);
        valid &= ctrl.n >= 5 && std::all_of(ctrl.u, ctrl.u + ctrl.n, [](double u) { return std::isfinite(u); });
        if (k < fault_frame) {
            valid &= state.source == RP_CONTROL_MPC && status == RP_OK;
            initial_command = ctrl.u[1];
        } else {
            valid &= state.source == RP_CONTROL_FAULT_STOP && state.fault == fault && status == fault;
            valid &= diag.solver_status == (k > fault_frame ? RP_SOLVER_NOT_RUN : (inject_nan ? 0 : 4));
            if (k == fault_frame) valid &= std::abs(initial_command - ctrl.u[1]) > 1.0;
        }
        const double ext = 0.5 * (cfg.veh.width * std::abs(std::cos(e.yaw)) + cfg.veh.length * std::abs(std::sin(e.yaw)));
        offroad |= std::abs(e.y) + ext > cfg.road_half_w;
        min_v = std::min(min_v, e.vx);
        if (state.holding && hold_start < 0) hold_start = obs.t;
        if (k == intervals - 80) last_x = e.x;
        if (k >= intervals - 80) {
            max_stop_speed = std::max(max_stop_speed, std::abs(e.vx));
            drift = std::max(drift, std::abs(e.x - last_x));
            valid &= state.holding;
        }
        if (k < intervals && !plant.step((k + 1) * cfg.mpc.Ts, ctrl, obs.ego, error)) {
            std::fprintf(stderr, "%s\n", error.c_str());
            valid = false;
            break;
        }
    }
    std::fclose(csv);
    plant.close(obs.t);
    const int attempts_at_rest = solves;
    valid &= rp_reset(planner) == RP_OK;
    rp_control_state reset{};
    rp_get_last_control_state(planner, &reset);
    valid &= reset.fault == RP_OK && !reset.holding && solves == fault_frame + 1;
    rp_destroy(planner);
    valid &= !offroad && hold_start >= 0 && min_v >= -0.05 && drift <= 0.10 && max_stop_speed <= 0.10;
    std::printf("fault=%s attempts=%d hold_start=%.3f last2s_max_speed=%.5f last2s_drift=%.5f "
                "min_v=%.5f offroad=%d pass=%d\n", argv[3], attempts_at_rest, hold_start,
                max_stop_speed, drift, min_v, offroad, valid);
    return valid ? 0 : 1;
}
