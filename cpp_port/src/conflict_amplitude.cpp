#include "conflict_amplitude.hpp"
#include "reference_line.hpp"
#include "vehicle_geometry.hpp"
#include <algorithm>
#include <cmath>

namespace rp_core {
namespace {

using rp_geometry::Vec2;
using rp_geometry::VehicleBox;

double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }

double extent(const VehicleBox &box, Vec2 axis) {
    return box.half_length * std::abs(axis.x * box.c + axis.y * box.s)
         + box.half_width * std::abs(-axis.x * box.s + axis.y * box.c);
}

// Continuous separating-axis test for two translating oriented rectangles.
// Each axis supplies a time interval; intersection means both vehicles
// occupy the same space at the same time, including grazing contact.
double first_contact(const VehicleBox &ego, const VehicleBox &actor,
                     Vec2 relative_displacement) {
    const Vec2 delta{actor.x - ego.x, actor.y - ego.y};
    const Vec2 axes[] = {{ego.c, ego.s}, {-ego.s, ego.c},
                         {actor.c, actor.s}, {-actor.s, actor.c}};
    double enter = 0.0, leave = 1.0;
    for (const Vec2 axis : axes) {
        const double gap = dot(delta, axis);
        const double radius = extent(ego, axis) + extent(actor, axis);
        const double movement = dot(relative_displacement, axis);
        if (std::abs(movement) <= 1e-12) {
            if (std::abs(gap) > radius) return std::numeric_limits<double>::infinity();
            continue;
        }
        const double a = (-radius - gap) / movement;
        const double b = (radius - gap) / movement;
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
        if (enter > leave) return std::numeric_limits<double>::infinity();
    }
    return enter;
}

bool finite_point(Vec2 p) { return std::isfinite(p.x) && std::isfinite(p.y); }

double corner_distance_squared(Vec2 corner, const VehicleBox &box) {
    const double dx = corner.x - box.x, dy = corner.y - box.y;
    const double along = std::max(0., std::abs(dx*box.c + dy*box.s) - box.half_length);
    const double across = std::max(0., std::abs(dy*box.c - dx*box.s) - box.half_width);
    return along*along + across*across;
}

// Exact Euclidean OBB clearance wherever the near-miss weight can be nonzero.
double near_miss_weight(const VehicleBox &ego, const VehicleBox &actor) {
    if (std::abs(ego.x - actor.x) >= ego.extent_x + actor.extent_x + kCutinZeroGapM ||
        std::abs(ego.y - actor.y) >= ego.extent_y + actor.extent_y + kCutinZeroGapM) return 0.;
    if (rp_geometry::overlap(ego, actor)) return 1.;
    Vec2 ec[4], ac[4];
    ego.corners(ec);
    actor.corners(ac);
    double nearest_squared = kCutinZeroGapM * kCutinZeroGapM;
    for (int i = 0; i < 4; ++i) {
        nearest_squared = std::min(nearest_squared, corner_distance_squared(ec[i], actor));
        nearest_squared = std::min(nearest_squared, corner_distance_squared(ac[i], ego));
    }
    const double fraction = std::min(1., std::max(0., (kCutinZeroGapM - std::sqrt(nearest_squared)) /
                                                     (kCutinZeroGapM - kCutinFullGapM)));
    return fraction*fraction*(3. - 2.*fraction);
}

rp_status forecast_actor(const rp_config &cfg, const ConflictAmplitudeOptions &options,
                         const rp_observation &obs, int slot, Vec2 ego_velocity,
                         const PredictionPositions &p2, double age, bool has_snapshot,
                         ConflictActorDiagnostic &result) {
    const auto &a = obs.agents[slot];
    Vec2 previous{a.x, a.y};
    if (!finite_point(previous) || !std::isfinite(a.yaw) || !std::isfinite(a.length) ||
        !std::isfinite(a.width) || !finite_point({a.vx, a.vy})) return RP_ERR_DIVERGED;
    const double length = a.length > 0.0 ? a.length : 5.0;
    const double width = a.width > 0.0 ? a.width : 1.9;
    // Widen only the ego lateral footprint if an explicit admission margin
    // exceeds the physical one. All four SAT axes still have to overlap.
    const double ego_width = std::max(cfg.veh.width, 2.0 * options.d_enter - width);
    const VehicleBox ego(obs.ego.x, obs.ego.y, obs.ego.yaw, cfg.veh.length, ego_width);
    const VehicleBox actor(a.x, a.y, a.yaw, length, width);
    result = {};
    result.valid = true;
    result.amplitude = cfg.ctl.a_base;
    if (rp_geometry::overlap(ego, actor)) result.ttc = 0.0;

    double previous_time = 0.0;
    double yaw = a.yaw;
    for (int j = 0; j < cfg.plan.N; ++j) {
        // P2 rows are absolute forecast knots based at the last predictor
        // refresh. On a half-step the first segment is only 25 ms long.
        const double knot = (j + 1) * cfg.plan.dt - (has_snapshot ? age : 0.0);
        if (knot <= previous_time + 1e-10) continue;
        const std::size_t k = 2 * (j * RP_PREDICTION_AGENTS + slot);
        const Vec2 next = has_snapshot ? Vec2{p2[k], p2[k + 1]}
                                       : Vec2{a.x + a.vx * knot, a.y + a.vy * knot};
        if (!finite_point(next)) return RP_ERR_DIVERGED;
        const double end = std::min(knot, cfg.plan.T);
        const double duration = end - previous_time;
        const double fraction = duration / (knot - previous_time);
        const Vec2 travel{(next.x - previous.x) * fraction, (next.y - previous.y) * fraction};
        if (!finite_point(travel)) return RP_ERR_DIVERGED;
        if (!std::isfinite(result.ttc)) {
            if (std::hypot(travel.x, travel.y) > 1e-5) yaw = std::atan2(travel.y, travel.x);
            VehicleBox ego_start = ego;
            ego_start.x += ego_velocity.x * previous_time;
            ego_start.y += ego_velocity.y * previous_time;
            const VehicleBox actor_start(previous.x, previous.y, yaw, length, width);
            const Vec2 relative{travel.x - ego_velocity.x * duration,
                                travel.y - ego_velocity.y * duration};
            const double contact = first_contact(ego_start, actor_start, relative);
            if (std::isfinite(contact)) result.ttc = previous_time + contact * duration;
        }
        if (knot >= cfg.plan.T) break;
        previous = next;
        previous_time = end;
    }
    if (std::isfinite(result.ttc)) {
        result.conflict = std::max(0.0, 1.0 - result.ttc / options.t_ref);
        result.amplitude += options.gain * result.conflict;
    }
    return RP_OK;
}
} // namespace

rp_status apply_cutin_stage_amplitudes(const rp_config &cfg, const rp_observation &obs,
                                      const ReferenceLine &road, const double *ref_x,
                                      const double *ref_y, const double *ref_yaw,
                                      int nodes, int stride, double *params, ConflictDiagnostics *diagnostics,
                                      double radius_increase_m, CutinTailState *tail,
                                      const CutinPathView &executable) {
    if (!ref_x || !ref_y || !ref_yaw || !params || nodes < 2 || nodes > RP_MAX_HORIZON ||
        stride < 4*RP_PREDICTION_AGENTS || !std::isfinite(radius_increase_m) || radius_increase_m < 0.)
        return RP_ERR_ARG;
    if (radius_increase_m > 0. && stride != kCutinRadiusNP) return RP_ERR_NOT_IMPLEMENTED;
    const bool has_path = executable.x && executable.y && executable.yaw;
    if (!has_path && (executable.x || executable.y || executable.yaw)) return RP_ERR_ARG;
    if (tail && !std::isfinite(obs.t)) return RP_ERR_DIVERGED;
    if (!finite_point({obs.ego.x, obs.ego.y}) || !std::isfinite(obs.ego.yaw)) return RP_ERR_DIVERGED;
    for (int k = 1; k < nodes; ++k) {
        if (!finite_point({ref_x[k], ref_y[k]}) || !std::isfinite(ref_yaw[k])) return RP_ERR_DIVERGED;
        if (has_path && (!finite_point({executable.x[k], executable.y[k]}) ||
                         !std::isfinite(executable.yaw[k]))) return RP_ERR_DIVERGED;
    }
    if (stride == kCutinRadiusNP) {
        for (int k = 0; k < nodes; ++k)
            std::fill_n(params + k*stride + kCutinRadiusOffset, RP_PREDICTION_AGENTS, 0.);
    }
    double station, ego_d;
    road.xy2sd(obs.ego.x, obs.ego.y, station, ego_d);
    CutinTailState next;
    next.time = obs.t;
    const double dt = tail ? obs.t - tail->time : 0.;
    const bool consecutive = tail && dt > 0. && dt <= 1.5*cfg.mpc.Ts + 1e-9;
    for (int i = 0; i < RP_PREDICTION_AGENTS; ++i) {
        if (diagnostics) {
            (*diagnostics)[i].cutin_near_nodes = 0;
            (*diagnostics)[i].cutin_tail_nodes = 0;
            (*diagnostics)[i].parallel_amplified_nodes = 0;
        }
        const auto &a = obs.agents[i];
        if (!a.valid) continue;
        double actor_d;
        road.xy2sd(a.x, a.y, station, actor_d);
        const double side = actor_d - ego_d;
        bool recognized = false;
        if (consecutive) {
            // Slots have no persistent actor ID. Require matching dimensions
            // and a position consistent with a single step of observed motion.
            const auto &prev = tail->recognized[i];
            recognized = prev.valid && std::abs(a.length - prev.length) < .10 &&
                         std::abs(a.width - prev.width) < .10 &&
                         std::hypot(a.x - prev.x - prev.vx*dt, a.y - prev.y - prev.vy*dt) <= .50;
        }

        // Measure the actor's own motion across the road. Ego steering alone
        // cannot turn a parallel neighbour into a cut-in. Do not filter by
        // longitudinal order: a cutting-in vehicle can be alongside or aft.
        bool approaches = false;
        for (int k = 1; std::abs(side) > .5*cfg.veh.width && k < nodes && !approaches; ++k) {
            const double *p = params + k*stride + 4*i;
            double future_d;
            road.xy2sd(p[0], p[1], station, future_d);
            const double inward = side > 0. ? actor_d - future_d : future_d - actor_d;
            approaches = inward >= kCutinMinInwardTravelM;
        }
        const double length = a.length > 0. ? a.length : 5.;
        const double width = a.width > 0. ? a.width : 1.9;
        // An ego-initiated encroachment does not make a parallel car a
        // cut-in. Only increase its amplitude, never its radius or tail.
        const bool parallel = !approaches && !recognized;
        bool alongside = false;
        if (parallel) {
            if (stride != kCutinRadiusNP || cfg.ref.n >= 2 || cfg.planner_mode != RP_PLANNER_MCTS ||
                a.vx <= 0. || std::abs(a.vy) > .05 || std::abs(a.yaw) > .01 ||
                std::abs(side) < .5*cfg.lane_width) continue;
            const VehicleBox now(obs.ego.x, obs.ego.y, obs.ego.yaw, cfg.veh.length, cfg.veh.width);
            const VehicleBox other(a.x, a.y, a.yaw, length, width);
            alongside = std::abs(a.x - obs.ego.x) < now.extent_x + other.extent_x &&
                        near_miss_weight(now, other) > 0.;
        }
        double yaw = a.yaw;
        bool executable_near = false;
        for (int k = 0; k < nodes; ++k) {
            double *p = params + k*stride + 4*i;
            if (k > 0) {
                const double dx = p[0] - p[-stride], dy = p[1] - p[1-stride];
                if (std::hypot(dx, dy) > 1e-5) yaw = std::atan2(dy, dx);
            }
            const VehicleBox ego(k == 0 ? obs.ego.x : ref_x[k], k == 0 ? obs.ego.y : ref_y[k],
                                 k == 0 ? obs.ego.yaw : ref_yaw[k], cfg.veh.length, cfg.veh.width);
            const VehicleBox actor(p[0], p[1], yaw, length, width);
            if (parallel) {
                auto side_weight = [&](const VehicleBox &path) {
                    const double inward = (side > 0. ? 1. : -1.)*(path.y - obs.ego.y);
                    if (!alongside && inward < kCutinMinInwardTravelM) return 0.;
                    return near_miss_weight(path, actor);
                };
                double w = side_weight(ego);
                if (k > 0 && has_path) {
                    const VehicleBox path(executable.x[k], executable.y[k], executable.yaw[k],
                                          cfg.veh.length, cfg.veh.width);
                    w = std::max(w, side_weight(path));
                }
                const double amplitude = kCutinPeakAmplitude * w;
                if (diagnostics && k < nodes-1 && amplitude > p[2] + 1.e-12)
                    ++(*diagnostics)[i].parallel_amplified_nodes;
                p[2] = std::max(p[2], amplitude);
                continue;
            }
            const double reference_weight = approaches ? near_miss_weight(ego, actor) : 0.;
            double executable_weight = 0.;
            if (recognized && has_path) {
                const VehicleBox executable_ego(k == 0 ? obs.ego.x : executable.x[k],
                                                k == 0 ? obs.ego.y : executable.y[k],
                                                k == 0 ? obs.ego.yaw : executable.yaw[k],
                                                cfg.veh.length, cfg.veh.width);
                executable_weight = near_miss_weight(executable_ego, actor);
                executable_near |= executable_weight > 0.;
            }
            const double weight = std::max(reference_weight, executable_weight);
            double peak = kCutinPeakAmplitude;
            // A lane reference has no planned escape path. Avoid dropping
            // the moving cut-in's orientation as its centre crosses abeam.
            if (recognized && weight > 0. && radius_increase_m > 0. &&
                cfg.planner_mode == RP_PLANNER_LANE && cfg.ref.n < 2) {
                double &angle = params[k*stride + kCutinYawOffset + i];
                const double diff = yaw - angle;
                angle += weight * std::atan2(std::sin(diff), std::cos(diff));
                // On the straight road yaw is relative to the lane. As the
                // actor straightens, return to the original near-miss peak.
                const double turn = std::min(1., std::abs(yaw) / kLaneCutinFullYawRad);
                peak += (kLaneCutinPeakAmplitude - kCutinPeakAmplitude) * turn;
            }
            p[2] = std::max(p[2], peak * weight);
            if (radius_increase_m > 0.)
                params[k*stride + kCutinRadiusOffset + i] = radius_increase_m * weight;
            if (diagnostics && k < nodes-1 && weight > 0.) ++(*diagnostics)[i].cutin_near_nodes;
            if (diagnostics && k < nodes-1 && executable_weight > reference_weight)
                ++(*diagnostics)[i].cutin_tail_nodes;
        }
        if (tail && !parallel) {
            // A single clear forecast can precede a renewed close approach.
            // Retain identity for that frame, while its radius follows gap immediately.
            const bool clear = !approaches && !executable_near;
            if (!clear || (recognized && !tail->clear_last_frame[i])) {
                next.recognized[i] = a;
                next.clear_last_frame[i] = clear;
            }
        }
    }
    if (tail) *tail = next;
    return RP_OK;
}

bool valid_conflict_options(const ConflictAmplitudeOptions &options) {
    return std::isfinite(options.gain) && options.gain >= 0.0 &&
           std::isfinite(options.t_ref) && options.t_ref > 0.0 &&
           std::isfinite(options.d_enter) && options.d_enter > 0.0 &&
           std::isfinite(options.cutin_radius_m) && options.cutin_radius_m >= 0.0;
}

rp_status forecast_conflict_amplitudes(const rp_config &cfg, const ConflictAmplitudeOptions &options,
                                       const rp_observation &obs, const PredictionPositions &p2,
                                       double p2_time, const PredictionSlotMask &snapshot_valid,
                                       ConflictDiagnostics &diagnostics) {
    diagnostics = {};
    if (!valid_conflict_options(options) || cfg.plan.N < 2 || cfg.plan.N > RP_MAX_PRED ||
        !std::isfinite(cfg.plan.dt) || cfg.plan.dt <= 0.0 || !std::isfinite(cfg.plan.T) ||
        cfg.plan.T <= 0.0 || !std::isfinite(cfg.veh.width) || cfg.veh.width <= 0.0 ||
        !std::isfinite(cfg.veh.length) || cfg.veh.length <= 0.0 ||
        !std::isfinite(cfg.ctl.a_base) || cfg.ctl.a_base < 0.0 ||
        !std::isfinite(cfg.ctl.a_base + options.gain)) return RP_ERR_ARG;
    if (!std::isfinite(obs.t) || !std::isfinite(p2_time) || p2_time > obs.t + 1e-9 ||
        !finite_point({obs.ego.x, obs.ego.y}) || !std::isfinite(obs.ego.yaw)) return RP_ERR_DIVERGED;
    const double c = std::cos(obs.ego.yaw), s = std::sin(obs.ego.yaw);
    const Vec2 velocity{c * obs.ego.vx - s * obs.ego.vy, s * obs.ego.vx + c * obs.ego.vy};
    if (!finite_point(velocity)) return RP_ERR_DIVERGED;
    const double age = std::max(0.0, obs.t - p2_time);
    ConflictDiagnostics frame{};
    for (int slot = 0; slot < RP_PREDICTION_AGENTS; ++slot) {
        if (!obs.agents[slot].valid) continue;
        const rp_status status = forecast_actor(cfg, options, obs, slot, velocity, p2, age,
                                                snapshot_valid[slot], frame[slot]);
        if (status != RP_OK) return status;
    }
    diagnostics = frame;
    return RP_OK;
}
} // namespace rp_core
