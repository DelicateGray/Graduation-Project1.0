#pragma once

#include "risk_planner_api.h"
#include "conflict_amplitude.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace rp_core {

struct LeadBrakeDemand {
    enum class Mode { None, Slow, Emergency };
    Mode mode = Mode::None;
    double speed_cap = std::numeric_limits<double>::infinity();
    bool following = false;
    int corridor_slot = 0; // One-based, for diagnostics only.
    double pass_lane = std::numeric_limits<double>::quiet_NaN();
    double pass_gap = std::numeric_limits<double>::infinity();
    double pass_speed = 0.;
    double cruise_lane = std::numeric_limits<double>::quiet_NaN();
    double cruise_cap = std::numeric_limits<double>::infinity();
};

// Non-owning view of the last applied MPC solution, shifted to the current
// measurement, and the actor predictions on the same control-time grid.
struct LeadBrakePreview {
    const double *x = nullptr, *y = nullptr, *yaw = nullptr;
    const double *actors_xy = nullptr;
    const bool *snapshot_valid = nullptr;
    int nodes = 0;
};

class LeadBrakeSupervisor {
public:
    // Straight-road follow reference after an occupied lead required braking.
    static constexpr double follow_headway_s = .8;
    static constexpr double follow_gap_gain = .25;
    static constexpr double follow_preview_s = 2.5;
    static constexpr double follow_speed_gain = 1.5;
    static constexpr double follow_rise_mps2 = 2.;
    static constexpr double follow_low_speed_mps = 4.;
    static constexpr double follow_steering_decay_s = .45;
    static constexpr double follow_lookahead_m = 5.;
    static constexpr double pass_lookahead_s = 1.;
    static constexpr double pass_align_scale = .5;
    static constexpr double pass_align_start_m = .6;
    static constexpr double pass_align_ramp_m = .4;
    static constexpr double pass_pace_ramp_m = .6;
    static constexpr double pass_pace_tolerance_m = .02;
    static constexpr double pass_pace_full_m = .08;
    static constexpr double cruise_preview_s = 1.5;
    static constexpr double cruise_filter_s = .10;
    static constexpr double cruise_hold_band_mps = 1.;
    static constexpr double refresh_speed_ratio = .75;
    static constexpr double service_ipm_mu0 = .1;

    static double pass_alignment(double lateral_error) {
        return std::min(1., std::max(0., (pass_align_start_m - std::abs(lateral_error)) / pass_align_ramp_m));
    }

    // Constant road-speed preview of the first overlap of longitudinal
    // projections. Fade in at horizon entry and out at the start of overlap.
    // Only the positive increment of the MPC reference is attenuated.
    static double pass_pacing(const LeadBrakeDemand &d, const rp_ego_state &ego, double horizon) {
        const double overlap = (ego.vx - d.pass_speed) * horizon - d.pass_gap;
        const double error = std::abs(d.pass_lane - ego.y);
        if (!(d.pass_gap > 0. && overlap > 0. && error > pass_pace_tolerance_m)) return 0.;
        return std::min(1., std::min(overlap, d.pass_gap) / pass_pace_ramp_m) *
               std::min(1., (error - pass_pace_tolerance_m) / (pass_pace_full_m - pass_pace_tolerance_m));
    }

    static bool refresh_follow_guess(double measured, double predicted) {
        return measured > 0. && measured < follow_low_speed_mps &&
            predicted < refresh_speed_ratio * measured;
    }

    void reset() {
        *this = LeadBrakeSupervisor{};
    }

    bool has_protected_lead() const {
        return std::any_of(history_.begin(), history_.end(),
                           [](const auto &a) { return a.protected_lead || a.following; });
    }

    LeadBrakeDemand step(const rp_observation &obs, const rp_config &cfg,
                         const LeadBrakePreview &preview = {}, bool follow_after_brake = false) {
        constexpr double clearance = 2.; // bumper-to-bumper at the closest approach
        const double ego = std::max(0., obs.ego.vx);
        const double dt = obs.t - previous_t_;
        const bool continuous_tick = dt > 0. && dt <= 1.5 * cfg.mpc.Ts + 1.e-9;
        if (!continuous_tick || !follow_after_brake || cfg.ref.n >= 2 ||
            cfg.planner_mode != RP_PLANNER_MCTS || !(cfg.lane_width > 0.) ||
            std::abs(obs.ego.y - cruise_lane_) >= .5 * cfg.lane_width)
            cruise_lane_ = std::numeric_limits<double>::quiet_NaN();
        const double c = std::cos(obs.ego.yaw), s = std::sin(obs.ego.yaw);
        bool continued_threat = false;
        LeadBrakeDemand demand;
        for (int i = 0; i < RP_MAX_AGENTS; ++i) {
            const auto &a = obs.agents[i];
            auto &last = history_[i];
            if (!a.valid) { last = Lead{}; continue; }
            const double dx = a.x - obs.ego.x, dy = a.y - obs.ego.y;
            const double forward = c * dx + s * dy;
            const double lateral = -s * dx + c * dy;
            const double ca = std::fabs(std::cos(a.yaw - obs.ego.yaw));
            const double sa = std::fabs(std::sin(a.yaw - obs.ego.yaw));
            const double lead_speed = std::max(0., c * a.vx + s * a.vy);
            // Differentiate the lead vehicle's world velocity, then project it
            // on the current ego heading so ego yaw cannot create phantom braking.
            double decel = 0.;
            if (last.valid && dt > 0. && dt < .25 &&
                std::hypot(a.x - last.x, a.y - last.y) <= 2. + 60. * dt) {
                const double measured = -((a.vx - last.vx) * c + (a.vy - last.vy) * s) / dt;
                decel = std::max(0., std::min(10., last.decel + dt / (dt + .05) * (measured - last.decel)));
            }
            const double length = a.length > 0. ? a.length : 5.;
            const double width = a.width > 0. ? a.width : 1.9;
            // Slots have no persistent IDs. Never inherit a cap through a
            // missing observation, a time jump or a different occupant.
            const bool same = last.valid && dt > 0. && dt <= 1.5 * cfg.mpc.Ts + 1.e-9 &&
                std::abs(length - last.length) < .10 && std::abs(width - last.width) < .10 &&
                std::hypot(a.x - last.x - last.vx * dt, a.y - last.y - last.vy * dt) <= .50;
            const bool tracked = same && last.protected_lead;
            const bool continuous = same && follow_after_brake &&
                std::hypot(a.vx - last.vx, a.vy - last.vy) <= 1.;
            const bool following = continuous && last.following;
            const bool passing = continuous && last.passing;
            const double previous_cap = last.follow_cap;
            const double previous_accel = last.accel;
            const double previous_speed = last.ego_speed;
            last = {true, a.x, a.y, a.vx, a.vy, decel, length, width, false};
            last.ego_speed = ego;
            const double span = .5 * (cfg.veh.length * std::abs(c) + cfg.veh.width * std::abs(s)
                + length * std::abs(std::cos(a.yaw)) + width * std::abs(std::sin(a.yaw)));
            // Allow a lane-centering reference during a low-speed pass of a
            // previously followed lead. End at rear clearance or if the lead
            // pulls away. Pass geometry is separate from any lead speed cap.
            if ((following || passing) && cfg.ref.n < 2 && cfg.planner_mode == RP_PLANNER_MCTS &&
                cfg.lane_width > 0. && a.vx >= 0. && std::abs(a.vy) <= .05 && std::abs(a.yaw) <= .01 &&
                (passing || ego < follow_low_speed_mps) &&
                dx - span < clearance + follow_headway_s * ego) {
                const double lane = std::round(obs.ego.y / cfg.lane_width);
                if (std::abs(lane - std::round(a.y / cfg.lane_width)) == 1.) {
                    if (dx > -span) {
                        last.passing = true;
                        demand.pass_lane = lane * cfg.lane_width;
                        demand.pass_gap = dx - span;
                        demand.pass_speed = a.vx;
                    } else if (passing) {
                        cruise_lane_ = lane * cfg.lane_width;
                        cruise_accel_ = 0.;
                    }
                }
            }
            if (forward <= 0.) continue;
            const bool squeeze = follow_after_brake && cfg.planner_mode == RP_PLANNER_MCTS &&
                closing_corridor(obs, cfg, preview, i, length, width, clearance, tracked);
            if (squeeze) demand.corridor_slot = i + 1;
            // Keep this reference through the release tick, even when the
            // lead is pulling away. Do not change the emergency thresholds.
            if (following && (squeeze || occupies_path(obs, cfg, preview, i, length, width, true))) {
                const double road_gap = dx - span;
                const double speed = std::max(0., a.vx);
                const double error = road_gap - clearance - follow_headway_s * speed;
                // The MPC controls torque rates. Anticipate the velocity change
                // from the current acceleration before requesting more torque.
                const double measured = (ego - previous_speed) / dt;
                last.accel = previous_accel + dt / (dt + .10) * (measured - previous_accel);
                const double target = std::max(0., speed + follow_gap_gain * error
                    + follow_speed_gain * (speed - ego) - follow_preview_s * last.accel);
                const double cap = std::max(previous_cap - service_decel * dt,
                                            std::min(target, previous_cap + follow_rise_mps2 * dt));
                if (cap < cfg.v_des || target < cfg.v_des) {
                    last.following = true;
                    last.follow_cap = cap;
                    demand.following = true;
                    demand.mode = LeadBrakeDemand::Mode::Slow;
                    demand.speed_cap = std::min(demand.speed_cap, cap);
                }
            }
            const bool in_gate = squeeze ||
                std::fabs(lateral) < .5 * (cfg.veh.width + width * ca + length * sa);
            // Keep the original acquisition gate. Only an already braking or
            // speed-limited lead may survive a steering-induced gate exit.
            if (!in_gate && !tracked) continue;
            const double gap = forward - .5 * (cfg.veh.length + length * ca + width * sa);
            const bool still_closing = ego > lead_speed + .05 || decel > .3 || (lead_speed < .25 && ego > .05);
            if (!still_closing && !emergency_) continue;
            const double hard = closure(ego, lead_speed, decel, assured_decel) + clearance;
            const double service = closure(ego, lead_speed, decel, service_decel) + clearance;
            // After an emergency, do not hand a closing lead back to the
            // normal controller while its braking authority is insufficient.
            // While the passing side remains blocked, keep the near-miss
            // margin through brake handover to avoid a second intervention.
            const double release_gap = service + (squeeze ? kCutinFullGapM : 0.);
            const bool retain = emergency_ && following && tracked && last.following &&
                ego > lead_speed + .05 && gap < release_gap;
            const bool urgent = retain || (gap <= hard && still_closing) || (emergency_ && gap < hard + .8 &&
                (still_closing || (ego < .2 && lead_speed < .25)));
            if (!urgent && (!still_closing || gap >= service)) continue;
            // An adjacent vehicle seen only through the rotated heading
            // gate must not acquire a persistent following reference.
            last.protected_lead = squeeze || occupies_path(obs, cfg, preview, i, length, width, tracked);
            if (!in_gate && !last.protected_lead) continue;
            if (urgent) {
                continued_threat = true;
                if (follow_after_brake && last.protected_lead) {
                    last.following = true;
                    last.follow_cap = ego;
                    last.accel = 0.;
                }
                continue;
            }
            // Maximum initial ego speed for which the forecast retains clearance
            // under normal service braking. This also handles a moving lead.
            double lower = 0., upper = ego;
            for (int j = 0; j < 16; ++j) {
                const double mid = .5 * (lower + upper);
                if (closure(mid, lead_speed, decel, service_decel) + clearance <= gap) lower = mid;
                else upper = mid;
            }
            demand.mode = LeadBrakeDemand::Mode::Slow;
            demand.speed_cap = std::min(demand.speed_cap, lower);
        }
        previous_t_ = obs.t;
        if (continued_threat && !emergency_) min_until_ = obs.t + .20;
        emergency_ = continued_threat || (emergency_ && obs.t < min_until_);
        if (emergency_) {
            demand.mode = LeadBrakeDemand::Mode::Emergency;
            demand.speed_cap = 0.;
        }
        // A positive acceleration will persist while MPC unwinds the wheel
        // torques. Anticipate that speed gain only after a completed pass.
        if (demand.mode != LeadBrakeDemand::Mode::None || std::isfinite(demand.pass_lane))
            cruise_lane_ = std::numeric_limits<double>::quiet_NaN();
        if (continuous_tick && std::isfinite(cruise_lane_)) {
            const double measured = (ego - last_ego_speed_) / dt;
            cruise_accel_ += dt / (dt + cruise_filter_s) * (measured - cruise_accel_);
            demand.cruise_lane = cruise_lane_;
            const double target = std::min(cfg.v_des, cfg.mcts.v_max);
            demand.cruise_cap = std::max(0., target - cruise_preview_s * std::max(0., cruise_accel_));
        }
        last_ego_speed_ = ego;
        return demand;
    }

private:
    // Validated under the batch's straight road, mu=.85 and original CarSim
    // imports. Service assumes the normal MPC torque limit; the safety channel
    // adds calibrated authority. Reaction allowance includes a complete tick
    // and the causal lead deceleration estimate.
    static constexpr double assured_decel = 4.;
    static constexpr double service_decel = 2.;
    static constexpr double delay = .15;
    struct Lead {
        bool valid;
        double x, y, vx, vy, decel, length, width;
        bool protected_lead;
        bool following = false;
        double follow_cap = 0.;
        double ego_speed = 0., accel = 0.;
        bool passing = false;
    };
    std::array<Lead, RP_MAX_AGENTS> history_{};
    double previous_t_ = -1.;
    double cruise_lane_ = std::numeric_limits<double>::quiet_NaN();
    double cruise_accel_ = 0., last_ego_speed_ = 0.;
    bool emergency_ = false;
    double min_until_ = 0.;

    static double half_span(double length, double width, double angle) {
        return .5 * (width * std::abs(std::cos(angle)) + length * std::abs(std::sin(angle)));
    }

    // An inward moving lead may still be outside the heading gate while a
    // vehicle on the escape side prevents a pass. Use time-aligned road
    // projections to admit this lead to the existing longitudinal supervisor.
    static bool closing_corridor(const rp_observation &obs, const rp_config &cfg,
                                 const LeadBrakePreview &p, int i, double length, double width,
                                 double clearance, bool tracked) {
        const bool executable = p.x && p.y && p.yaw;
        if (cfg.ref.n >= 2 || (!executable && !tracked) || !p.actors_xy || !p.snapshot_valid ||
            i >= RP_PREDICTION_AGENTS || !p.snapshot_valid[i] || p.nodes > RP_MAX_HORIZON) return false;
        const auto &a = obs.agents[i];
        const double side = a.y > obs.ego.y ? 1. : -1.;
        if (a.x <= obs.ego.x || a.vx >= obs.ego.vx || side*a.vy >= -.05) return false;
        for (int k = 1; k < p.nodes; ++k) {
            const double *row = p.actors_xy + 2*k*RP_PREDICTION_AGENTS;
            const double ax = row[2*i], ay = row[2*i+1];
            if (side*(a.y-ay) < kCutinMinInwardTravelM) continue;
            // No MPC output is available during the independent brake.
            // Recheck an already tracked lead with a coasting projection
            // and fresh actor forecasts, never a stale pre-brake trajectory.
            const double x = executable ? p.x[k] : obs.ego.x + obs.ego.vx*k*cfg.mpc.Ts;
            const double yaw = executable ? p.yaw[k] : obs.ego.yaw;
            const double ex = half_span(cfg.veh.width, cfg.veh.length, yaw);
            const double ey = half_span(cfg.veh.length, cfg.veh.width, yaw);
            const double gap = ax - x - ex - half_span(width, length, a.yaw);
            const double inner = side*ay - half_span(length, width, a.yaw);
            if (gap > clearance || ax < x || inner > side*obs.ego.y + ey) continue;
            for (int j = 0; j < RP_PREDICTION_AGENTS; ++j) {
                const auto &b = obs.agents[j];
                if (i == j || !b.valid || !p.snapshot_valid[j] || b.vx <= 0. ||
                    std::abs(b.vy) > .05 || std::abs(b.yaw) > .01 ||
                    side*(obs.ego.y - b.y) < .5*cfg.lane_width) continue;
                const double bl = b.length > 0. ? b.length : 5.;
                const double bw = b.width > 0. ? b.width : 1.9;
                if (std::abs(row[2*j] - x) > ex + half_span(bw, bl, b.yaw)) continue;
                const double outer = side*row[2*j+1] + half_span(bl, bw, b.yaw);
                if (inner - outer < 2.*(ey + kCutinZeroGapM)) return true;
            }
        }
        return false;
    }

    static bool occupies_path(const rp_observation &obs, const rp_config &cfg,
                              const LeadBrakePreview &p, int i, double length, double width,
                              bool tracked) {
        const auto &a = obs.agents[i];
        // With the MPC's built-in straight road, s = X and d = Y. A custom
        // reference line retains the original heading-gate behaviour.
        if (cfg.ref.n >= 2 || a.x <= obs.ego.x) return false;
        auto overlap = [&](double x, double y, double yaw, double ax, double ay, double ayaw) {
            return ax > x && std::abs(ay - y) < half_span(cfg.veh.length, cfg.veh.width, yaw)
                                                + half_span(length, width, ayaw);
        };
        // A braking lead can be beyond the MPC horizon. Current lateral
        // overlap is sufficient even without a predicted contact.
        if (overlap(obs.ego.x, obs.ego.y, obs.ego.yaw, a.x, a.y, a.yaw)) return true;
        if (!tracked || !p.x || !p.y || !p.yaw || !p.actors_xy || !p.snapshot_valid ||
            i >= RP_PREDICTION_AGENTS || !p.snapshot_valid[i] || p.nodes > RP_MAX_HORIZON) return false;
        double ax = a.x, ay = a.y, yaw = a.yaw;
        for (int k = 1; k < p.nodes; ++k) {
            const double *next = p.actors_xy + 2 * (k * RP_PREDICTION_AGENTS + i);
            if (!std::isfinite(next[0]) || !std::isfinite(next[1])) return false;
            if (std::hypot(next[0] - ax, next[1] - ay) > 1.e-5)
                yaw = std::atan2(next[1] - ay, next[0] - ax);
            ax = next[0];
            ay = next[1];
            if (overlap(p.x[k], p.y[k], p.yaw[k], ax, ay, yaw)) return true;
        }
        return false;
    }

    static double distance(double v, double decel, double t) {
        if (decel < 1.e-6) return v * t;
        t = std::min(t, v / decel);
        return t * (v - .5 * decel * t);
    }

    // Maximum relative displacement up to ego standstill. Find extrema at
    // velocity equality, each stop, and the transition out of the reaction phase.
    static double closure(double ego, double lead, double lead_decel, double braking) {
        const double end = delay + ego / braking;
        auto delta = [&](double t) {
            const double dt = std::max(0., t - delay);
            return ego * std::min(t, delay) + distance(ego, braking, dt) - distance(lead, lead_decel, t);
        };
        double worst = std::max(0., std::max(delta(delay), delta(end)));
        const double lead_stop = lead_decel > 1.e-6 ? lead / lead_decel : end;
        if (lead_stop >= 0. && lead_stop <= end) worst = std::max(worst, delta(lead_stop));
        if (braking > lead_decel) {
            const double equal_time = (ego - lead + braking * delay) / (braking - lead_decel);
            if (equal_time > delay && equal_time < std::min(end, lead_stop)) worst = std::max(worst, delta(equal_time));
        }
        return worst;
    }
};

// Symmetric feedback is essential: these four imports are signed drive-line
// torques. A constant negative value accelerates the vehicle backwards at rest.
class BrakeActuator {
public:
    // At 60 km/h, 650 N m per wheel stopped the chapter-four CarSim vehicle in
    // 29.14 m and held position within 0.01 m. Larger tested settings produced
    // significant rollback from driveline/wheel inertia despite torque reversal.
    static constexpr double calibrated_torque_limit = 650.;
    static constexpr double release_rate = 1500.; // N m/s per wheel, external actuator
    // Unload the external brake completely before resuming torque-rate MPC.
    // Reduce residual torque near standstill to avoid reversing the vehicle.
    static double release_torque(double previous, double vx, double dt) {
        if (vx <= .1 || previous >= 0.) return 0.;
        return std::min(0., std::max(-180. * vx, previous + release_rate * dt));
    }
    explicit BrakeActuator(double torque_limit = calibrated_torque_limit) : limit_(torque_limit) {}
    void reset() { holding_ = false; hold_error_integral_ = 0.; }

    double torque(double vx_mps, double dt, bool &holding) {
        if (std::fabs(vx_mps) <= .10) holding_ = true;
        holding = holding_;
        if (!holding_) {
            return std::min(limit_, std::max(-limit_, -180. * vx_mps));
        }
        hold_error_integral_ = std::min(1., std::max(-1., hold_error_integral_ + vx_mps * dt));
        return std::min(305., std::max(-305., -1100. * vx_mps - 450. * hold_error_integral_));
    }

private:
    bool holding_ = false;
    double hold_error_integral_ = 0.;
    double limit_;
};

} // namespace rp_core
