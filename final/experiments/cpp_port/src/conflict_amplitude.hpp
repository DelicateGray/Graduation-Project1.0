#pragma once

#include "risk_planner_api.h"
#include <array>
#include <limits>

namespace rp_core {

class ReferenceLine;

constexpr double kCutinFullGapM = 0.60;
constexpr double kCutinZeroGapM = 0.90;
constexpr double kCutinPeakAmplitude = 1.0;
// Extra weight for an established moving cut-in with a fixed lane reference.
constexpr double kLaneCutinPeakAmplitude = 1.5;
constexpr double kLaneCutinFullYawRad = .15;
constexpr double kCutinMinInwardTravelM = 0.10;
constexpr int kCutinRadiusOffset = 35;
constexpr int kCutinYawOffset = kCutinRadiusOffset - 1 - RP_PREDICTION_AGENTS;
constexpr int kCutinRadiusNP = kCutinRadiusOffset + RP_PREDICTION_AGENTS;

struct ConflictAmplitudeOptions {
    double gain = 1.5;
    double t_ref = 4.0;
    // Minimum lateral centre separation at contact for parallel vehicles.
    // Physical vehicle widths always take precedence when larger.
    double d_enter = 1.75;
    double cutin_radius_m = 0.0; // Zero keeps the configured base radius.
};

struct ConflictActorDiagnostic {
    bool valid = false;
    double ttc = std::numeric_limits<double>::infinity();
    double conflict = 0.0;
    double amplitude = 0.0;
    int cutin_near_nodes = 0;
    int cutin_tail_nodes = 0;
    int parallel_amplified_nodes = 0;
};

struct CutinPathView {
    const double *x = nullptr;
    const double *y = nullptr;
    const double *yaw = nullptr;
};

struct CutinTailState {
    double time = -std::numeric_limits<double>::infinity();
    std::array<rp_agent_state, RP_PREDICTION_AGENTS> recognized{};
    std::array<bool, RP_PREDICTION_AGENTS> clear_last_frame{};
};

using ConflictDiagnostics = std::array<ConflictActorDiagnostic, RP_PREDICTION_AGENTS>;
using PredictionPositions = std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2>;
using PredictionSlotMask = std::array<bool, RP_PREDICTION_AGENTS>;

// Use time-aligned MPC forecasts to augment each amplitude and, on NP40,
// write the corresponding stage/actor radius increment in the appended slots.
rp_status apply_cutin_stage_amplitudes(const rp_config &cfg, const rp_observation &obs,
                                      const ReferenceLine &road, const double *ref_x,
                                      const double *ref_y, const double *ref_yaw,
                                      int nodes, int stride, double *params,
                                      ConflictDiagnostics *diagnostics = nullptr,
                                      double radius_increase_m = 0.,
                                      CutinTailState *tail = nullptr,
                                      const CutinPathView &executable = {});

// Chapter-specific C++ hooks. The public C ABI and the default controller
// continue to use the patent arc-length amplitude.
rp_status configure_conflict_amplitude(rp_planner *planner, const ConflictAmplitudeOptions &options);
bool cutin_local_radius_supported();
const ConflictDiagnostics &last_conflict_amplitudes(const rp_planner &planner);

bool valid_conflict_options(const ConflictAmplitudeOptions &options);
rp_status forecast_conflict_amplitudes(const rp_config &cfg, const ConflictAmplitudeOptions &options,
                                       const rp_observation &obs, const PredictionPositions &p2,
                                       double p2_time, const PredictionSlotMask &snapshot_valid,
                                       ConflictDiagnostics &diagnostics);

} // namespace rp_core
