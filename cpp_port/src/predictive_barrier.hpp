#pragma once

#include "conflict_amplitude.hpp"

namespace rp_core {

constexpr int kPreviewRetryQpIterations = 64;

struct BarrierActivity {
    bool valid = false;
    double min_residual = std::numeric_limits<double>::quiet_NaN();
    double max_lower_dual = std::numeric_limits<double>::quiet_NaN();
    double max_lower_slack = std::numeric_limits<double>::quiet_NaN();
    double max_binding_dual = std::numeric_limits<double>::quiet_NaN();
    int min_stage = -1;
    int min_slot = -1;  // zero for the summed risk barrier, otherwise one-based.
    int cutin_near_nodes = 0;
    int cutin_tail_nodes = 0;
    int cutin_amplified_nodes = 0;
    int cutin_supported_nodes = 0;
    double cutin_min_abs_lateral = std::numeric_limits<double>::quiet_NaN();
    double cutin_max_kernel_gradient = 0.0;
    int cutin_widened_nodes = 0;
    int cutin_widened_supported_nodes = 0;
    double cutin_peak_radius_m = std::numeric_limits<double>::quiet_NaN();
};

bool predictive_barrier_supported();
rp_status configure_predictive_barrier(rp_planner *planner);
void enable_barrier_activity(rp_planner *planner);
const BarrierActivity &last_barrier_activity(const rp_planner &planner);

// NP=76 appends a mode switch and one plane per obstacle to the NP=35 layout.
constexpr int kFirstWitness = 36;
constexpr int kWitnessSize = 8;
constexpr int kPreviewNP = kFirstWitness + kWitnessSize * RP_PREDICTION_AGENTS;
constexpr double kPreviewMarginM = 1.5;
constexpr double kPreviewBrakeMps2 = 4.0;

rp_status fill_preview_witnesses(const rp_config &cfg, const rp_observation &obs,
                                 const PredictionPositions &p2, double p2_time,
                                 const PredictionSlotMask &valid, const double *ref_x,
                                 const double *ref_y, const double *ref_yaw, const double *ref_v,
                                 int nodes, double *params);

} // namespace rp_core
