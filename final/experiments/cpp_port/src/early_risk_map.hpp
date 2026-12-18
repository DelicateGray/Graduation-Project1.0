#pragma once

#include "risk_planner_api.h"
#include "reference_line.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace rp_core {

// Discrete-trajectory EDRF from the original MATLAB build_edrf_risk_map.
template<class SampleAmplitude>
inline rp_status build_discrete_risk_grid(const rp_risk_params *params, const rp_polyline *paths,
                                          int count, double ego_x, double *grid, double *xs, double *ys,
                                          bool normalize, const SampleAmplitude &sample_amplitude) {
    if (!params || !grid || count < 0 || (count && !paths)) return RP_ERR_ARG;
    const auto &g = params->grid;
    if (g.nx < 2 || g.ny < 2) return RP_ERR_ARG;
    struct Samples {
        const rp_polyline *path;
        std::array<double, RP_MAX_PRED> amplitude{}, denominator{};
    };
    std::vector<Samples> active;
    for (int i = 0; i < std::min(count, RP_MAX_AGENTS); ++i) {
        const auto &path = paths[i];
        if (path.n < 1 || path.n > RP_MAX_PRED) continue;
        std::array<double, RP_MAX_PRED> arc{};
        bool finite = true, has_position = false;
        for (int k = 0; k < path.n; ++k) {
            if (!std::isfinite(path.x[k]) || !std::isfinite(path.y[k])) {
                finite = false;
                break;
            }
            has_position |= path.x[k] != 0.0 || path.y[k] != 0.0;
            if (k) arc[k] = arc[k-1] + std::hypot(path.x[k]-path.x[k-1], path.y[k]-path.y[k-1]);
        }
        if (!finite || !has_position) continue;
        Samples samples{&path};
        for (int k = 0; k < path.n; ++k) {
            const double remaining = arc[path.n-1] - arc[k];
            const double sigma = std::max(params->sigma_min, params->b * arc[k] + params->c);
            samples.amplitude[k] = sample_amplitude(i, path, arc, k, params->q * remaining * remaining);
            samples.denominator[k] = 2.0 * sigma * sigma;
        }
        active.push_back(samples);
    }

    double peak = 0.0;
    for (int j = 0; j < g.nx; ++j) {
        const double x = ego_x + g.x_min + (g.x_max-g.x_min) * (double(j)/(g.nx-1));
        if (xs) xs[j] = x;
        for (int i = 0; i < g.ny; ++i) {
            const double y = g.y_min + (g.y_max-g.y_min) * (double(i)/(g.ny-1));
            if (!j && ys) ys[i] = y;
            double risk = 0.0;
            for (const auto &s : active) {
                double closest = std::numeric_limits<double>::infinity();
                int nearest = 0;
                for (int k = 0; k < s.path->n; ++k) {
                    const double dx = x-s.path->x[k], dy = y-s.path->y[k];
                    const double d2 = dx*dx + dy*dy;
                    if (d2 < closest) {
                        closest = d2;
                        nearest = k;
                    }
                }
                risk += s.amplitude[nearest] * std::exp(-closest/s.denominator[nearest]);
            }
            grid[static_cast<size_t>(i)*g.nx+j] = risk;
            peak = std::max(peak, risk);
        }
    }
    if (normalize && peak > 1e-9) {
        for (size_t k = 0; k < static_cast<size_t>(g.nx)*g.ny; ++k) grid[k] /= peak;
    }
    return RP_OK;
}

inline rp_status build_early_risk_grid(const rp_risk_params *params, const rp_polyline *paths,
                                       int count, double ego_x, double *grid, double *xs, double *ys) {
    if (!params) return RP_ERR_ARG;
    auto legacy = *params;
    legacy.q = 0.0005;
    legacy.b = 0.05;
    legacy.c = legacy.sigma_min = 0.5;
    return build_discrete_risk_grid(&legacy, paths, count, ego_x, grid, xs, ys, true,
                                    [](int, const auto &, const auto &, int, double a) { return a; });
}

inline rp_status build_planning_risk_grid(const rp_config &cfg, const rp_observation &obs,
                                          const ReferenceLine &ref, const rp_polyline *paths, int count,
                                          double *grid, double *xs, double *ys) {
    const auto &p = cfg.prisk;
    const auto &ego = obs.ego;
    if (p.time_tau == 0.0f || (cfg.planner_mode != RP_PLANNER_MCTS && cfg.planner_mode != RP_PLANNER_DP)) {
        const auto spatial_builder = cfg.planner_mode == RP_PLANNER_MCTS ? build_early_risk_grid : rp_risk_build_grid;
        return spatial_builder(&p, paths, count, ego.x, grid, xs, ys);
    }

    double ego_s, ego_d, heading;
    ref.xy2sd_extended(ego.x, ego.y, ego_s, ego_d, heading);
    const double yaw = ego.yaw - heading;
    const double speed = ego.vx * std::cos(yaw) - ego.vy * std::sin(yaw);
    const bool include_occupancy = cfg.planner_mode == RP_PLANNER_DP;
    auto time_kernel = [&](double seconds) {
        const double offset = seconds / p.time_tau;
        return std::exp(-offset * offset);
    };
    auto amplitude = [&](int i, const rp_polyline &path, const auto &arc, int k, double a) {
        // At a standstill no longitudinal arrival estimate exists. Keep the
        // unattenuated spatial signal for a maneuver starting from rest.
        if (std::abs(speed) <= 1e-6) return a + (include_occupancy ? p.a_base : 0.0);
        double s, d, tangent;
        ref.xy2sd_extended(path.x[k], path.y[k], s, d, tangent);
        const double arrival = (s - ego_s) / speed;
        double value = a * time_kernel(k * cfg.plan.dt - arrival);
        if (include_occupancy) {
            // DP's original a_base represents occupied space even for parked
            // cars. Count it while the vehicle body spans this path position.
            const double length = obs.agents[i].length > 0.0 ? obs.agents[i].length : 5.0;
            const auto end = arc.begin() + path.n;
            const auto first = std::lower_bound(arc.begin(), end, arc[k] - 0.5 * length);
            const auto last = std::upper_bound(first, end, arc[k] + 0.5 * length) - 1;
            const double entry = (first - arc.begin()) * cfg.plan.dt;
            const double exit = (last - arc.begin()) * cfg.plan.dt;
            value += p.a_base * time_kernel(arrival - std::min(exit, std::max(entry, arrival)));
        }
        return value;
    };
    // Both planners now accumulate the same raw field by default. Preserve
    // normalize_max as an explicit ablation for the MCTSnormMax experiment.
    return build_discrete_risk_grid(&p, paths, count, ego.x, grid, xs, ys, p.normalize_max != 0,
                                    amplitude);
}

} // namespace rp_core
