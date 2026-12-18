#pragma once

#include "risk_planner_api.h"
#include "scenarios/scenario_engine.hpp"
#include "../../src/conflict_amplitude.hpp"
#include "../../src/predictive_barrier.hpp"
#include <array>
#include <string>
#include <vector>

namespace rp_sim {

struct StepSample {
    double t = 0.0;
    rp_ego_state ego{};
    rp_observation obs{};
    rp_plan_output plan{};
    rp_ctrl_output ctrl{};
    rp_diag diag{};
    rp_status step_status = RP_OK;
    rp_status plan_status = RP_OK;
    rp_control_state control_state{};
    rp_core::ConflictDiagnostics conflict{};
    rp_core::BarrierActivity barrier{};
    std::array<double, RP_PREDICTION_AGENTS> kernel_yaw{};
    double prediction[RP_MAX_PRED * RP_PREDICTION_AGENTS * 2]{};
    bool has_p2 = false;
    int p2_rows = 0;
};

struct RunMetrics {
    std::string name;
    std::string chapter;
    std::string scenario;
    std::string method;
    std::string plant;
    int run_id = 1;
    int tier = 1;
    double mu = 0.85;
    double v0_kmh = 60.0;

    bool error = false;
    std::string error_message;
    bool metrics_valid = false;
    bool success = false;
    double t_end = 0.0;
    double wall_s = 0.0;

    bool collision = false;
    bool collision_obb = false;
    bool stopped_early = false;
    double min_gap_m = 0.0;
    double min_ttc_s = 10.0;
    double tet_s = 0.0;
    double min_thw_s = 0.0;
    bool offroad = false;
    double max_abs_y = 0.0;

    double h_min = 0.0;
    double h_neg_s = 0.0;
    double cbf_res_min = 0.0;
    double rnorm_max = 0.0;
    double risk_exposure = 0.0;
    double plan_risk_exposure = 0.0;

    double dx_m = 0.0;
    double v_end_kmh = 0.0;
    double v_mean_kmh = 0.0;
    double t_goal_s = 0.0;
    int lane_changes = 0;
    double delta_max_deg = 0.0;
    double ax_max = 0.0;
    double ay_max = 0.0;
    double jerk_rms = 0.0;

    double mpc_ms_mean = 0.0;
    double mpc_ms_max = 0.0;
    double mpc_ms_p95 = 0.0;
    double ctrl_ms_mean = 0.0;
    double ctrl_ms_p95 = 0.0;
    double ctrl_ms_max = 0.0;
    int ctrl_over_25ms_frames = 0;
    int ctrl_over_period_frames = 0;
    double sqp_mean = 0.0;
    double infeasible_ratio = 0.0;
    int solver_attempts = 0;
    int solver_nonzero = 0;
    int fault_stop_frames = 0;
    int lead_brake_frames = 0;
    int plan_brake_frames = 0;
    int holding_frames = 0;
    double slack_max = 0.0;
    double plan_ms_mean = 0.0;
    double plan_ms_max = 0.0;
    double plan_risk_mean = 0.0;
    int plan_switches = 0;
    double pred_ms_mean = 0.0;
    double cutin_t = -1.0;
};

RunMetrics compute_run_metrics(const CaseConfig &cc,
                               const std::string &plant_name,
                               const std::vector<StepSample> &trace,
                               double t_end,
                               double wall_s,
                               double cutin_t,
                               const std::string &err_msg);

bool write_metrics_csv_header(const std::string &csv_path);
bool append_metrics_csv_row(const std::string &csv_path, const RunMetrics &m);
bool write_trajectory_csv(const std::string &csv_path, const std::vector<StepSample> &trace,
                          bool include_kernel_yaw = false, bool include_barrier_activity = false,
                          bool include_cutin_activity = false);

} // namespace rp_sim
