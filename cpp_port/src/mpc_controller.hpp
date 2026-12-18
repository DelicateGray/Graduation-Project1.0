#pragma once

#include "risk_planner_api.h"
#include "mpc_preview.hpp"
#include "brake_supervisor.hpp"
#include "conflict_amplitude.hpp"
#include "predictive_barrier.hpp"
#include "kernel_orientation.hpp"
#include "reference_line.hpp"
#include <array>

struct cbf_mpc_model_solver_capsule;

namespace rp_core {

/* 短时域风险感知 CBF-MPC 控制器（封装 external acados C99 求解器 cbf_mpc_model）。 */
class MpcController {
public:
    MpcController() = default;
    ~MpcController();

    MpcController(const MpcController &) = delete;
    MpcController &operator=(const MpcController &) = delete;

    static rp_mpc_params time_grid();
    bool init(const rp_config &cfg, const ReferenceLine &ref);
    void reset();
    PreviewPath preview_path() const;
    rp_control_state control_state() const { return control_state_; }
    rp_status enable_conflict_amplitude(const ConflictAmplitudeOptions &options);
    rp_status enable_front_rotated_kernel();
    rp_status set_lane_half(double lane_half_m);
    rp_status enable_predictive_barrier();
    void enable_activity() { activity_enabled_ = true; }
    const BarrierActivity &barrier_activity() const { return activity_; }
    const KernelOrientations &kernel_orientations() const { return applied_kernel_yaws_; }
    const ConflictDiagnostics &conflict_diagnostics() const { return conflict_diagnostics_; }
    void clear_frame_diagnostics() {
        activity_ = {};
        if (conflict_enabled_) conflict_diagnostics_ = {};
        applied_kernel_yaws_.fill(std::numeric_limits<double>::quiet_NaN());
    }

    rp_status step(const rp_observation &obs,
                   const rp_plan_output &plan,
                   double plan_time,
                   rp_status plan_status,
                   const std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_xy,
                   const PredictionPositions &p2, double p2_time, const PredictionSlotMask &snapshot_valid,
                   rp_ctrl_output &ctrl,
                   rp_diag &diag);

private:
    bool uses_k2_qp() const;
    void apply_brake(const rp_observation &obs, rp_control_source source, rp_ctrl_output &ctrl,
                     double release_torque = 0.);
    void record_applied_control(const rp_ctrl_output &ctrl);
    rp_status compute_ctl_params(const rp_observation &obs,
                            const std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_xy,
                            const PredictionSlotMask &snapshot_valid, double *p_all) const;

    void evaluate_stage0_cbf(const rp_observation &obs,
                             const double *p0,
                             double &h_val,
                             double &cbf_res,
                             double &rnorm) const;

    rp_config cfg_{};
    const ReferenceLine *ref_ = nullptr;
    LeadBrakeSupervisor lead_brake_;
    BrakeActuator brake_;
    rp_control_state control_state_{};
    rp_status latched_fault_ = RP_OK;
    bool braking_ = false;
    double stop_lane_d_ = 0.0;
    cbf_mpc_model_solver_capsule *cap_ = nullptr;
    bool initialized_ = false;
    bool conflict_enabled_ = false;
    bool front_rotated_ = false;
    bool predictive_barrier_ = false;
    bool activity_enabled_ = false;
    BarrierActivity activity_{};
    double lane_half_ = 0.0; // NP=35 uses zero to retain Gaussian baselines; k2 supplies its radius.
    KernelOrientations applied_kernel_yaws_{};
    ConflictAmplitudeOptions conflict_options_{};
    ConflictDiagnostics conflict_diagnostics_{};
    CutinTailState cutin_tail_{};
    double last_solve_time_ = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 5> fb_{}; /* 1-step delay of [x6..x10]: scaled delta & 4x torque */
    double lh_[3 + RP_PREDICTION_AGENTS + 4]{};
    double uh_[3 + RP_PREDICTION_AGENTS + 4]{};
};

} // namespace rp_core
