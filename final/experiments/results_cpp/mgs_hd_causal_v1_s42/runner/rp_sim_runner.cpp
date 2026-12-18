#include "plants/bicycle_plant.hpp"
#include "plants/carsim_plant.hpp"
#include "fs_win.hpp"
#include "analysis/metrics.hpp"
#include "analysis/viewer_trace.hpp"
#include "risk_planner_api.h"
#include "conflict_amplitude.hpp"
#include "kernel_orientation.hpp"
#include "predictive_barrier.hpp"
#include "safety_stage.hpp"
#include "brake_supervisor.hpp"
#include "scenarios/scenario_engine.hpp"
#include "mgs_pipe.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace {

struct CliOpts {
    std::string suite = "v2ch3";
    std::string plant = "carsim";/* carsim | bicycle */
    std::string case_name;
    std::string scen_filter;
    std::string method_filter;
    std::string quantiles;
    bool engineering_typical = false;
    std::string manifest;
    bool describe_case = false;
    std::vector<std::string> actor_params;
    int tier_filter = 0;         /* 0 = all */
    double v0_override_kmh = -1.0;
    double mu_override = -1.0;
    double duration_s = -1.0;
    float time_tau_override = -1.0f;
    double mcts_gamma = -1.0, w_risk = -1.0, w_speed = -1.0, w_lane = -1.0;
    bool has_mcts_overrides() const {
        return mcts_gamma >= 0 || w_risk >= 0 || w_speed >= 0 || w_lane >= 0;
    }
    bool legacy_uct_output = false;
    rp_core::ConflictAmplitudeOptions conflict;
    bool conflict_tuned = false;
    double ctl_sigma = -1.0, ctl_base = -1.0;
    double lane_half = -1.0, r_thr = -1.0, gamma_cbf = -1.0;
    double ci_local_radius = -1.0;
    bool has_k2_overrides() const { return lane_half > 0 || r_thr > 0 || gamma_cbf > 0 || ci_local_radius >= 0; }
    double ci_d0 = NAN, ci_dv = NAN, ci_tlc = NAN, ci_delay = NAN;
    bool has_ci_overrides() const {
        return std::isfinite(ci_d0) || std::isfinite(ci_dv) ||
               std::isfinite(ci_tlc) || std::isfinite(ci_delay);
    }
    std::string out_dir = "G:/risk/final/experiments/results_cpp";
    bool explicit_output = false;
    std::string carsim_template = "G:/risk/final/experiments/MCTS_risk-based-CBF_exp";
    bool save_traj = false;
    bool keep_erd = false;
    bool resume = false;
    bool show_help = false;
    bool viewer = false;
    bool list_cases = false;

    bool is_chapter5() const { return suite == "ch5kernel" || suite == "v2ch5" || suite == "ch5"; }
    bool is_kernel_suite() const { return suite == "ch4kernel" || suite == "ch5kernel"; }
};

void print_help() {
    std::printf(
        "Usage: rp_sim_runner [options]\n"
        "  --suite <v2ch3|v2ch4|ch4kernel|v2ch5|ch5kernel|v2base|smoke|ch3|ch4|ch5> Experiment suite (default: v2ch3)\n"
        "  --typical                   Engineering-defined v2 scenarios (default) or 20 s ch5 supplement\n"
        "  --quantiles <CSV>           Explicitly reproduce a historical v2 dataset-based experiment\n"
        "  --manifest <CSV>            Export selected case configurations and exit\n"
        "  --describe-case             Print effective settings for one named case as JSON\n"
        "  --actor-param SLOT.FIELD=VALUE   Override one actor field (repeatable; Ch4 BS or Ch5)\n"
        "  --plant <carsim|bicycle>    Vehicle plant backend (default: carsim)\n"
        "  --case <exact_name>         Run only one named case\n"
        "  --scenario <substr>         Filter by scenario label substring\n"
        "                             ch5kernel prefers an exact scenario label when available.\n"
        "  --method <substr>           Filter by method substring\n"
        "                             v2ch3: request MCTSnoRisk explicitly for the paired ablation\n"
        "                             ch4kernel: full, full_rotated and full_k2 as supported by this build;\n"
        "                             predictive builds also list full_preview; request full_conflict or ellipse explicitly.\n"
        "                             ch5kernel (NP=35): ch3only, joint, joint_k2, ch4only (LANE + kernel v2).\n"
        "                             Request joint_preview or ch4only_preview explicitly on NP=76.\n"
        "                             ch5/v2ch5 also support joint_rotated and joint_k2 on compatible builds.\n"
        "                             joint_cbf aliases joint; cbf_only aliases Chapter 4 full.\n"
        "  --tier <0|1|2|3>            Filter by tier (0 = all)\n"
        "  --v0 <km/h>                 Override ego initial/desired speed\n"
        "  --mu <val>                  Override road friction mu\n"
        "  --duration-s <seconds>      Override simulation length (whole control intervals)\n"
        "  --time-tau <seconds>        Risk-map time kernel (0 reproduces the original grid)\n"
        "  --mcts-gamma <value>        MCTS stage discount (0 < gamma <= 1)\n"
        "  --w-risk <value>            MCTS map and target-lane rear exposure weight (>= 0)\n"
        "  --w-speed <value>           MCTS squared speed-error weight (>= 0)\n"
        "  --w-lane <value>            MCTS lane-deviation weight (>= 0)\n"
        "  --legacy-uct-output         Publish the original mean-based UCT recommendation\n"
        "  --ctl-sigma-min <m> --ctl-a-base <amplitude>   Chapter 4 or a Chapter 5 kernel v2 method\n"
        "  --cbf-amp-gain <gain> --cbf-ttc-ref <s> --cbf-d-enter <m>   Conflict amplitude parameters\n"
        "  --cbf-lane-half <m>         Kernel v2 lateral support radius (1 < m < 3.5; default 2.2)\n"
        "  --ci-local-radius <m>       Maximum near-miss cut-in radius (0 uses base; expansion requires NP40)\n"
        "  --cbf-r-thr <value> --cbf-gamma <1/s>  Kernel v2 risk threshold and barrier decay rate\n"
        "  --ci-d0 <m> --ci-dv <km/h> --ci-tlc <s> --ci-delay <s>    Chapter 4 CI grid overrides\n"
        "  --out <dir>                 Output directory\n"
        "  --sim-template <dir>        CarSim template dir (read-only)\n"
        "  --save-traj                 Save per-case trajectory CSVs\n"
        "  --viewer                    Stream snapshots to <out>/<case>.jsonl\n"
        "  --list-cases                Print available case names and exit\n"
        "  --keep-erd                  Keep CarSim ERD/log scratch files\n"
        "  --resume                    Skip cases already valid in output CSV\n");
}

bool parse_number(const char *text, const std::string &flag, double &value) {
    if (!text) return false;
    errno = 0;
    char *end = nullptr;
    const double x = std::strtod(text, &end);
    const bool positive = flag == "--duration-s" || flag == "--ctl-sigma-min" || flag == "--cbf-ttc-ref" || flag == "--cbf-d-enter" ||
                          flag == "--ci-d0" || flag == "--mu" || flag == "--mcts-gamma" ||
                          flag == "--cbf-gamma" || flag == "--cbf-r-thr";
    if (end == text || *end || errno == ERANGE || !std::isfinite(x) ||
        (flag == "--mcts-gamma" && x > 1.0) ||
        (flag == "--cbf-lane-half" && (x <= 1.0 || x >= 3.5)) ||
        (flag == "--cbf-r-thr" && x >= 1.0) ||
        (flag != "--ci-dv" && (positive ? x <= 0 : x < 0))) {
        std::fprintf(stderr, "Invalid value for %s: %s\n", flag.c_str(), text);
        return false;
    }
    value = x;
    return true;
}

bool parse_args(int argc, char **argv, CliOpts &o) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char *flag) -> const char * {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                return nullptr;
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            print_help();
            o.show_help = true;
            return true;
        } else if (a == "--suite") {
            if (auto *v = need("--suite")) o.suite = v; else return false;
        } else if (a == "--plant") {
            if (auto *v = need("--plant")) o.plant = v; else return false;
        } else if (a == "--typical") {
            o.engineering_typical = true;
        } else if (a == "--duration-s") {
            if (!parse_number(need("--duration-s"), a, o.duration_s)) return false;
        } else if (a == "--quantiles") {
            if (auto *v = need("--quantiles")) o.quantiles = v; else return false;
        } else if (a == "--manifest") {
            if (auto *v = need("--manifest")) o.manifest = v; else return false;
        } else if (a == "--describe-case") {
            o.describe_case = true;
        } else if (a == "--actor-param") {
            if (auto *v = need("--actor-param")) o.actor_params.emplace_back(v); else return false;
        } else if (a == "--case") {
            if (auto *v = need("--case")) o.case_name = v; else return false;
            o.save_traj = true;
        } else if (a == "--scenario") {
            if (auto *v = need("--scenario")) o.scen_filter = v; else return false;
        } else if (a == "--method") {
            if (auto *v = need("--method")) o.method_filter = v; else return false;
        } else if (a == "--tier") {
            if (auto *v = need("--tier")) o.tier_filter = std::atoi(v); else return false;
        } else if (a == "--v0") {
            if (!parse_number(need("--v0"), a, o.v0_override_kmh)) return false;
        } else if (a == "--mu") {
            if (!parse_number(need("--mu"), a, o.mu_override)) return false;
        } else if (a == "--mcts-gamma") {
            if (!parse_number(need(a.c_str()), a, o.mcts_gamma)) return false;
        } else if (a == "--w-risk") {
            if (!parse_number(need(a.c_str()), a, o.w_risk)) return false;
        } else if (a == "--w-speed") {
            if (!parse_number(need(a.c_str()), a, o.w_speed)) return false;
        } else if (a == "--w-lane") {
            if (!parse_number(need(a.c_str()), a, o.w_lane)) return false;
        } else if (a == "--time-tau") {
            const char *v = need("--time-tau");
            if (!v) return false;
            char *end = nullptr;
            errno = 0;
            const float tau = std::strtof(v, &end);
            if (end == v || *end || errno == ERANGE || !std::isfinite(tau) || tau < 0.f) {
                std::fprintf(stderr, "--time-tau requires a finite, nonnegative duration in seconds\n");
                return false;
            }
            o.time_tau_override = tau;
        } else if (a == "--legacy-uct-output") {
            o.legacy_uct_output = true;
        } else if (a == "--ctl-sigma-min" || a == "--ctl-a-base" || a == "--ci-d0" ||
                   a == "--ci-dv" || a == "--ci-tlc" || a == "--ci-delay" ||
                   a == "--cbf-amp-gain" || a == "--cbf-ttc-ref" || a == "--cbf-d-enter" ||
                   a == "--cbf-lane-half" || a == "--ci-local-radius" || a == "--cbf-r-thr" || a == "--cbf-gamma") {
            double x;
            if (!parse_number(need(a.c_str()), a, x)) return false;
            if (a == "--ctl-sigma-min") o.ctl_sigma = x;
            else if (a == "--ctl-a-base") o.ctl_base = x;
            else if (a == "--cbf-lane-half") o.lane_half = x;
            else if (a == "--ci-local-radius") o.ci_local_radius = x;
            else if (a == "--cbf-r-thr") o.r_thr = x;
            else if (a == "--cbf-gamma") o.gamma_cbf = x;
            else if (a == "--ci-d0") o.ci_d0 = x;
            else if (a == "--ci-dv") o.ci_dv = x;
            else if (a == "--ci-tlc") o.ci_tlc = x;
            else if (a == "--ci-delay") o.ci_delay = x;
            else {
                o.conflict_tuned = true;
                if (a == "--cbf-amp-gain") o.conflict.gain = x;
                else if (a == "--cbf-ttc-ref") o.conflict.t_ref = x;
                else o.conflict.d_enter = x;
            }
        } else if (a == "--out") {
            if (auto *v = need("--out")) o.out_dir = v; else return false;
            o.explicit_output = true;
        } else if (a == "--sim-template") {
            if (auto *v = need("--sim-template")) o.carsim_template = v; else return false;
        } else if (a == "--viewer") {
            o.viewer = true;
        } else if (a == "--list-cases") {
            o.list_cases = true;
        } else if (a == "--save-traj") {
            o.save_traj = true;
        } else if (a == "--keep-erd") {
            o.keep_erd = true;
        } else if (a == "--resume") {
            o.resume = true;
        } else {
            std::fprintf(stderr, "Unknown option: %s\n", a.c_str());
            return false;
        }
    }
    if (o.plant != "bicycle" && o.plant != "carsim") {
        std::fprintf(stderr, "Unknown plant: %s\n", o.plant.c_str());
        return false;
    }
    const bool ch4 = o.suite == "ch4kernel" || o.suite == "v2ch4" || o.suite == "ch4";
    if (o.describe_case && (o.case_name.empty() || !o.manifest.empty() || o.list_cases)) {
        std::fprintf(stderr, "--describe-case requires --case and a single JSON output.\n");
        return false;
    }
    if (!o.actor_params.empty() && (o.has_ci_overrides() ||
        !(ch4 || o.is_chapter5()))) {
        std::fprintf(stderr, "--actor-param is for Chapter 4 BS or Chapter 5 cases; choose one override syntax.\n");
        return false;
    }
    if ((!ch4 && o.has_ci_overrides()) ||
        (!ch4 && !o.is_chapter5() && (o.ctl_sigma >= 0 || o.ctl_base >= 0)) ||
        ((o.conflict_tuned || o.has_k2_overrides()) && o.suite != "ch4kernel" && !o.is_chapter5()) ||
        (o.is_kernel_suite() && !o.quantiles.empty())) {
        std::fprintf(stderr, "Kernel, CI or quantile options do not match the selected suite.\n");
        return false;
    }
    if (o.suite == "smoke") o.save_traj = true;
    if (!o.explicit_output && o.is_kernel_suite()) o.out_dir += "/" + o.suite + "/" + o.plant;
    return true;
}

std::set<std::string> load_completed_cases(const std::string &csv_path) {
    std::set<std::string> done;
    std::ifstream ifs(csv_path);
    if (!ifs) return done;
    std::string line;
    std::getline(ifs, line); /* skip header */
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols;
        size_t pos = 0;
        while (cols.size() < 12) {
            size_t nxt = line.find(',', pos);
            if (nxt == std::string::npos) break;
            cols.push_back(line.substr(pos, nxt - pos));
            pos = nxt + 1;
        }
        if (cols.size() >= 11 && cols[10] == "1") {
            done.insert(cols[0]);
        }
    }
    return done;
}

bool uses_cutin_stage_amplitude(const rp_sim::CaseConfig &c) {
    return (c.rp_cfg.controller_mask & RP_CTRL_CBF) && c.uses_k2() && !c.uses_predictive_barrier();
}

// Persist the effective inputs beside each result. A case name alone does not
// distinguish a duration sweep, the risk widths, or the amplitude calibration.
std::string run_settings(const rp_sim::CaseConfig &c, const CliOpts &o, bool include_mcts_settings = true,
                         bool include_mpc_timing = true) {
    std::ostringstream out;
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    const bool conflict = c.uses_conflict_amplitude();
    out << "{\n  \"suite\": " << std::quoted(o.suite) << ", \"case\": " << std::quoted(c.name)
        << ", \"plant\": " << std::quoted(o.plant) << ",\n  \"seed\": " << c.rp_cfg.seed
        << ", \"safety_stage\": " << rp_core::safety_stage() << ", \"mu\": " << c.mu
        << ", \"duration_s\": " << c.rp_cfg.stop_time << ", \"ego_v0_mps\": " << c.scenario.ego_v0
        << ", \"desired_speed_mps\": " << c.rp_cfg.v_des;
    if (include_mpc_timing) {
        const auto &mpc = c.rp_cfg.mpc;
        out << ", \"mpc_sample_time_s\": " << mpc.Ts << ", \"mpc_intervals\": " << mpc.N
            << ", \"mpc_horizon_s\": " << mpc.Ts * mpc.N;
    }
    out << ", \"scheduled_oracle\": " << (c.scenario.scheduled_oracle ? "true" : "false")
        << ",\n  \"amplitude_mode\": \"" << (conflict ? "conflict" : "patent")
        << "\", \"sigma_min_m\": " << c.rp_cfg.ctl.sigma_min << ", \"a_base\": " << c.rp_cfg.ctl.a_base;
    if (mgs::pipe_enabled()) out << ", \"input_profile\": \"mgs_pipe_v1\", \"oracle_fill\": false";
    else if (o.suite == "v2ch5") out << ", \"input_profile\": \"ch3_external\"";
    if (conflict)
        out << ", \"gain\": " << c.conflict.gain << ", \"ttc_ref_s\": " << c.conflict.t_ref
            << ", \"d_enter_m\": " << c.conflict.d_enter;
    if (c.uses_k2())
        out << ", \"lateral_kernel\": \"compact_cubic\", \"lane_half_m\": " << c.lane_half_m
            << ", \"r_thr\": " << c.rp_cfg.ctl.r_thr << ", \"gamma_cbf\": " << c.rp_cfg.ctl.gamma_cbf;
    if (uses_cutin_stage_amplitude(c))
        out << ", \"cutin_stage_amplitude\": true, \"cutin_full_gap_m\": " << rp_core::kCutinFullGapM
            << ", \"cutin_zero_gap_m\": " << rp_core::kCutinZeroGapM
            << ", \"cutin_peak_amplitude\": " << rp_core::kCutinPeakAmplitude
            << ", \"cutin_min_inward_travel_m\": " << rp_core::kCutinMinInwardTravelM;
    if (c.conflict.cutin_radius_m > 0.)
        out << ", \"cutin_local_radius_m\": " << c.conflict.cutin_radius_m;
    if (uses_cutin_stage_amplitude(c) && c.conflict.cutin_radius_m > c.lane_half_m)
        out << ", \"cutin_tail_protection\": \"previous_mpc_path\"";
    if (uses_cutin_stage_amplitude(c) && c.conflict.cutin_radius_m > c.lane_half_m &&
        c.rp_cfg.planner_mode == RP_PLANNER_LANE && c.rp_cfg.ref.n < 2)
        out << ", \"lane_cutin_orientation\": \"recognized_weighted_tangent\""
            << ", \"lane_cutin_peak_amplitude\": " << rp_core::kLaneCutinPeakAmplitude
            << ", \"lane_cutin_full_yaw_rad\": " << rp_core::kLaneCutinFullYawRad;
    if (uses_cutin_stage_amplitude(c) && rp_core::cutin_local_radius_supported() &&
        !(c.rp_cfg.controller_mask & RP_CTRL_ELLIPSE))
        out << ", \"qp_inactive_sides_masked\": true, \"qp_require_native_success\": true"
            << ", \"qp_release_initialization\": \"measured_actuator_rollout\""
            << ", \"qp_retry_initialization\": \"measured_actuator_rollout\""
            << ", \"post_brake_follow\": \"straight_road_gap\""
            << ", \"cbf_lead_transport\": \"interval_weighted_dx_dt\""
            << ", \"lead_brake_release\": \"service_margin_ramp\""
            << ", \"release_rate_nm_s\": " << rp_core::BrakeActuator::release_rate
            << ", \"release_handover\": \"zero_torque\""
            << ", \"post_brake_pass\": \"planned_lane_steering_reference\""
            << ", \"pass_lookahead_s\": " << rp_core::LeadBrakeSupervisor::pass_lookahead_s
            << ", \"pass_align_scale\": " << rp_core::LeadBrakeSupervisor::pass_align_scale
            << ", \"pass_align_start_m\": " << rp_core::LeadBrakeSupervisor::pass_align_start_m
            << ", \"pass_align_ramp_m\": " << rp_core::LeadBrakeSupervisor::pass_align_ramp_m
            << ", \"pass_pace_ramp_m\": " << rp_core::LeadBrakeSupervisor::pass_pace_ramp_m
            << ", \"pass_pace_tolerance_m\": " << rp_core::LeadBrakeSupervisor::pass_pace_tolerance_m
            << ", \"pass_pace_full_m\": " << rp_core::LeadBrakeSupervisor::pass_pace_full_m
            << ", \"pass_cruise_preview_s\": " << rp_core::LeadBrakeSupervisor::cruise_preview_s
            << ", \"pass_cruise_filter_s\": " << rp_core::LeadBrakeSupervisor::cruise_filter_s
            << ", \"pass_cruise_hold_band_mps\": " << rp_core::LeadBrakeSupervisor::cruise_hold_band_mps
            << ", \"qp_follow_refresh_speed_ratio\": " << rp_core::LeadBrakeSupervisor::refresh_speed_ratio
            << ", \"qp_service_mu0\": " << rp_core::LeadBrakeSupervisor::service_ipm_mu0
            << ", \"follow_headway_s\": " << rp_core::LeadBrakeSupervisor::follow_headway_s
            << ", \"follow_gap_gain_per_s\": " << rp_core::LeadBrakeSupervisor::follow_gap_gain
            << ", \"follow_speed_gain\": " << rp_core::LeadBrakeSupervisor::follow_speed_gain
            << ", \"follow_preview_s\": " << rp_core::LeadBrakeSupervisor::follow_preview_s
            << ", \"follow_low_speed_mps\": " << rp_core::LeadBrakeSupervisor::follow_low_speed_mps
            << ", \"follow_steering_decay_s\": " << rp_core::LeadBrakeSupervisor::follow_steering_decay_s
            << ", \"follow_lookahead_m\": " << rp_core::LeadBrakeSupervisor::follow_lookahead_m
            << ", \"follow_rise_mps2\": " << rp_core::LeadBrakeSupervisor::follow_rise_mps2;
    if (uses_cutin_stage_amplitude(c) && rp_core::cutin_local_radius_supported() &&
        c.rp_cfg.planner_mode == RP_PLANNER_MCTS && c.rp_cfg.ref.n < 2 &&
        !(c.rp_cfg.controller_mask & RP_CTRL_ELLIPSE))
        out << ", \"parallel_near_miss\": \"reference_and_previous_mpc\""
            << ", \"closing_corridor\": \"projected_cut_in_and_parallel_neighbor\"";
    if (c.uses_predictive_barrier()) {
        out << ", \"barrier_mode\": \"predictive_footprint\""
            << ", \"barrier_witness_selection\": \"best_directional_rate\""
            << ", \"qp_solver_mode\": \"ROBUST\", \"qp_require_native_success\": true"
            << ", \"qp_retry_initialization\": \"measured_actuator_rollout\""
            << ", \"qp_retry_max_iterations\": " << rp_core::kPreviewRetryQpIterations
            << ", \"barrier_margin_m\": " << rp_core::kPreviewMarginM
            << ", \"barrier_brake_mps2\": " << rp_core::kPreviewBrakeMps2;
    }
    if ((c.rp_cfg.controller_mask & RP_CTRL_CBF) && (!conflict || c.uses_k2()))
        out << ", \"kernel_orientation\": "
            << std::quoted(c.uses_front_rotated_kernel() ? "front_rotated" : "world_axis_aligned");
    {
        const auto &cfg = c.rp_cfg;
        out << ",\n  \"method\": " << std::quoted(c.method)
            << ", \"ego_x0_m\": " << c.scenario.ego_x0 << ", \"ego_y0_m\": " << c.scenario.ego_y0
            << ", \"planner_mode\": " << cfg.planner_mode << ", \"controller_mask\": " << cfg.controller_mask
            << ", \"prediction_mode\": " << cfg.prediction_mode
            << ", \"time_tau_s\": " << cfg.prisk.time_tau << ", \"mcts_iterations\": " << cfg.mcts.iterations
            << ", \"legacy_mean_output\": " << cfg.mcts.legacy_mean_output
            << ",\n  \"obstacle_risk_objective\": false, \"road_half_width_m\": " << cfg.road_half_w
            << ", \"road_comfort_coordinate\": \"ego_center_road_normal_d\", \"road_comfort_half_width_m\": ";
        if (rp_controller_has_road_comfort_band()) out << RP_ROAD_COMFORT_HALF_WIDTH_M;
        else out << "null";
        out << ", \"road_comfort_weight\": ";
        if (rp_controller_has_road_comfort_band()) out << rp_controller_road_comfort_weight();
        else out << "null";
    }
    if (include_mcts_settings && c.rp_cfg.planner_mode == RP_PLANNER_MCTS) {
        const auto &m = c.rp_cfg.mcts;
        out << ",\n  \"mcts_gamma\": " << m.gamma << ", \"w_risk\": " << m.w_risk
            << ", \"w_speed\": " << m.w_speed << ", \"w_lane\": " << m.w_lane
            << ", \"mcts_use_risk\": " << m.use_risk;
    }
    out << ",\n  \"actors\": [";
    for (size_t i = 0; i < c.scenario.actors.size(); ++i) {
        const auto &a = c.scenario.actors[i];
        const auto &lc = a.lc;
        if (i) out << ',';
        const double duration = lc.type == rp_sim::LcSpec::NONE ? 0.0 : lc.duration(a.y0);
        out << "\n    {\"x0\":" << a.x0 << ",\"y0\":" << a.y0 << ",\"v0\":" << a.v0
            << ",\"length\":" << a.len << ",\"width\":" << a.width
            << ",\"lc_type\":" << lc.type << ",\"d0\":" << lc.d0 << ",\"t0\":" << lc.t0
            << ",\"ttc0\":" << lc.ttc0 << ",\"t_min\":" << lc.t_min << ",\"delay_s\":" << lc.delay
            << ",\"y_to\":" << lc.y_to << ",\"vlat_mean\":" << lc.vlat << ",\"t_lc_s\":" << duration;
        out << ",\"slot\":" << i + 1 << ",\"active\":" << (a.is_parked() ? "false" : "true")
            << ",\"t_lc_override_s\":" << lc.t_lc;
        out << ",\"speed_events\":[";
        for (size_t j = 0; j < a.speed.size(); ++j) {
            const auto &e = a.speed[j];
            if (j) out << ',';
            out << '[' << e.t << ',' << e.v_target << ',' << e.accel << ']';
        }
        out << "]}";
    }
    out << "\n  ]\n}\n";
    return out.str();
}

bool write_settings_file(const std::string &path, const std::string &settings) {
    std::ofstream stream(path, std::ios::binary);
    stream << settings;
    stream.close();
    return !stream.fail();
}

rp_sim::RunMetrics run_single_case(const rp_sim::CaseConfig &cc,
                                   const CliOpts &opts) {
    const auto wall_t0 = std::chrono::steady_clock::now();
    std::vector<rp_sim::StepSample> trace;
    std::string err;
    std::ofstream viewer;
    if (opts.viewer) {
        viewer.open(opts.out_dir + "/" + cc.name + ".jsonl");
        if (!viewer) return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0, 0, -1,
                                                        "Cannot open viewer recording");
    }
    double t_end = 0.0;

    const bool online = mgs::pipe_enabled();
    mgs::Pipe pipe;
    if (online && !pipe.open(opts.out_dir))
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0., 0., -1., pipe.error());

    rp_sim::ScenarioEngine scn;
    scn.init(cc.scenario, cc.rp_cfg.veh.length);

    rp_planner *planner = nullptr;
    if (rp_create(&cc.rp_cfg, &planner) != RP_OK || !planner) {
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0.0, 0.0, -1.0,
                                           "rp_create 初始化失败（请检查参数或 acados）");
    }
    const bool conflict = cc.uses_conflict_amplitude();
    const bool rotated = cc.uses_front_rotated_kernel();
    const bool record_kernel_yaw = rotated || (opts.suite == "ch4kernel" && !conflict &&
                                   (cc.rp_cfg.controller_mask & RP_CTRL_CBF)) ||
                                   (cc.chapter == "CH5" && (cc.method == "joint" || cc.method == "joint_cbf"));
    if (rotated && rp_core::configure_front_rotated_kernel(planner) != RP_OK) {
        rp_destroy(planner);
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0.0, 0.0, -1.0,
                                           cc.method + " requires the ch4-rotated solver build");
    }
    if (cc.uses_k2() && rp_core::configure_lane_half(planner, cc.lane_half_m) != RP_OK) {
        rp_destroy(planner);
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0.0, 0.0, -1.0,
                                           cc.method + " requires a valid lane half-width and the NP=35 rotated solver");
    }
    if (conflict && rp_core::configure_conflict_amplitude(planner, cc.conflict) != RP_OK) {
        rp_destroy(planner);
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0.0, 0.0, -1.0,
                                           "Invalid conflict amplitude settings");
    }
    if (cc.uses_predictive_barrier() && rp_core::configure_predictive_barrier(planner) != RP_OK) {
        rp_destroy(planner);
        return rp_sim::compute_run_metrics(cc, opts.plant, trace, 0.0, 0.0, -1.0,
                                           "Cannot enable the predictive footprint barrier");
    }
    const char *amp_trace = std::getenv("RP_CI_AMP_TRACE");
    const bool record_cutin = opts.save_traj && uses_cutin_stage_amplitude(cc) &&
                              amp_trace && std::strcmp(amp_trace, "1") == 0;
    const bool record_barrier = opts.save_traj &&
        ((opts.suite == "ch4kernel" && cc.method == "full_k2") || cc.uses_predictive_barrier() || record_cutin);
    if (record_barrier) rp_core::enable_barrier_activity(planner);

    std::unique_ptr<rp_sim::IPlant> plant;
    if (opts.plant == "carsim") {
        plant = std::make_unique<rp_sim::CarSimPlant>(opts.carsim_template, opts.keep_erd);
    } else {
        plant = std::make_unique<rp_sim::BicyclePlant>();
    }

    const std::string work_dir = opts.out_dir + "/carsim_tmp/" + cc.name;
    if (!plant->init(cc.scenario.ego_x0, cc.scenario.ego_y0, cc.scenario.ego_v0,
                     cc.mu, cc.rp_cfg.stop_time, work_dir, err)) {
        rp_destroy(planner);
        const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_t0).count();
        return rp_sim::compute_run_metrics(cc, plant->name(), trace, 0.0, wall_s, -1.0, err);
    }

    const double Ts = cc.rp_cfg.mpc.Ts;
    const int n_steps = static_cast<int>(std::llround(cc.rp_cfg.stop_time / Ts));
    const int viewer_stride = std::max(1, static_cast<int>(std::lround(0.1 / Ts)));
    const int prediction_stride = opts.is_kernel_suite()
        ? std::max(1, static_cast<int>(std::lround(cc.rp_cfg.plan.dt / Ts))) : viewer_stride;
    rp_ego_state ego{cc.scenario.ego_x0, cc.scenario.ego_y0, 0.0, cc.scenario.ego_v0, 0.0, 0.0};
    const bool use_oracle = !online && (cc.rp_cfg.prediction_mode == RP_PRED_EXTERNAL);

    trace.reserve(static_cast<size_t>(n_steps + 1));
    for (int k = 0; k <= n_steps; ++k) {
        const double t = static_cast<double>(k) * Ts;
        scn.step(t, ego);

        using Clock = mgs::Pipe::Clock;
        const auto begin = online ? Clock::now() : Clock::time_point{};
        rp_observation obs{};
        scn.fill_observation(t, ego, use_oracle, obs);
        const auto tx = online ? Clock::now() : Clock::time_point{};
        if (online && k%2==0 && !pipe.exchange(obs)) {err=pipe.error(); break;}

        rp_plan_output plan{};
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        const auto step = online ? Clock::now() : Clock::time_point{};
        const rp_status st = rp_step(planner, &obs, &plan, &ctrl, &diag);
        if (online && !pipe.record(k,obs,diag,st,begin,tx,step,Clock::now(),planner)) {err=pipe.error(); break;}

        rp_sim::StepSample s;
        s.t = t;
        s.ego = ego;
        s.obs = obs;
        s.plan = plan;
        s.ctrl = ctrl;
        s.diag = diag;
        s.step_status = st;
        if (conflict) s.conflict = rp_core::last_conflict_amplitudes(*planner);
        if (record_kernel_yaw)
            s.kernel_yaw = rp_core::last_kernel_orientations(*planner);
        if (record_barrier) s.barrier = rp_core::last_barrier_activity(*planner);
        s.plan_status = rp_get_last_plan_status(planner);
        rp_get_last_control_state(planner, &s.control_state);
        if (opts.viewer && (k % viewer_stride == 0 || k == n_steps)) {
            rp_sim::write_viewer_frame(viewer, s, *planner, cc.rp_cfg);
            if (!viewer) {
                err = "Cannot write viewer recording";
                break;
            }
        }
        if (k % prediction_stride == 0 &&
            rp_get_last_prediction_slots(planner, RP_PREDICTION_AGENTS, nullptr, s.prediction) == RP_OK) {
            s.has_p2 = true;
            s.p2_rows = std::min(cc.rp_cfg.plan.N, static_cast<int>(RP_MAX_PRED));
        }
        trace.push_back(s);
        t_end = t;

        if (st != RP_OK && st != RP_ERR_SOLVER && !rp_plan_is_emergency(st) &&
            !(st == RP_ERR_DIVERGED && ctrl.n >= 5 && s.control_state.source == RP_CONTROL_FAULT_STOP)) {
            err = "rp_step 异常终止 (status=" + std::to_string(static_cast<int>(st)) + ")";
            break;
        }
        if (k < n_steps) {
            std::string perr;
            if (!plant->step(static_cast<double>(k + 1) * Ts, ctrl, ego, perr)) {
                /* 若 CarSim 因越界/失控早停，记录 t_end 并仍计算指标 */
                std::printf("  [WARN] %s @ t=%.3fs: %s\n", cc.name.c_str(), t, perr.c_str());
                break;
            }
        }
    }

    if (online && !pipe.close() && err.empty()) err=pipe.error();
    plant->close(t_end);
    rp_destroy(planner);

    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_t0).count();
    if (opts.save_traj && !trace.empty()) {
        rp_sim::ensure_directories(opts.out_dir + "/traj");
        if (!rp_sim::write_trajectory_csv(opts.out_dir + "/traj/" + cc.name + ".csv", trace,
                                          record_kernel_yaw, record_barrier, record_cutin) && err.empty())
            err = "Cannot write trajectory CSV";
    }
    return rp_sim::compute_run_metrics(cc, opts.plant, trace, t_end, wall_s, scn.first_trigger_time(), err);
}

} // namespace

int main(int argc, char **argv) {
    CliOpts opts;
    if (argc == 1) {
        print_help();
        return 0;
    }
    if (!parse_args(argc, argv, opts)) return 1;
    if (opts.show_help) return 0;
    if (opts.manifest.empty() && !opts.list_cases && !opts.describe_case)
        std::printf("[safety] stage=%d\n", rp_core::safety_stage());

    if (opts.suite == "ch5kernel" && !rp_core::lane_half_supported()) {
        std::fprintf(stderr, "ch5kernel requires the NP=35 ch4-rotated solver build.\n");
        return 1;
    }
    std::vector<rp_sim::CaseConfig> all;
    if (opts.suite == "ch3") all = rp_sim::build_ch3_cases();
    else if (opts.suite == "ch4") all = rp_sim::build_ch4_cases();
    else if (opts.suite == "ch4kernel") all = rp_sim::build_ch4_kernel_cases();
    else if (opts.suite == "ch5kernel") all = rp_sim::build_ch5_kernel_cases();
    else if (opts.suite == "ch5") all = opts.engineering_typical
        ? rp_sim::build_typical_ch5_supplement() : rp_sim::build_ch5_cases();
    else if (opts.suite == "smoke") all = rp_sim::build_smoke_cases();
    else if (opts.suite == "v2ch3" || opts.suite == "v2ch4" || opts.suite == "v2ch5" || opts.suite == "v2base") {
        try {
            all = rp_sim::build_v2_cases(opts.suite, opts.quantiles, opts.engineering_typical);
        } catch (const std::exception &e) {
            std::fprintf(stderr, "Invalid scenario inputs: %s\n", e.what());
            return 1;
        }
    }
    else {
        std::fprintf(stderr, "Unknown --suite %s\n", opts.suite.c_str());
        return 1;
    }

    const bool chapter5 = opts.is_chapter5();
    const bool chapter4 = opts.suite == "v2ch4" || opts.suite == "ch4" || opts.suite == "ch4kernel";
    auto requested = [&](const std::string &method) {
        return opts.method_filter == method || opts.case_name.find("_" + method + "_run") != std::string::npos;
    };
    if (requested("joint_preview") || requested("ch4only_preview")) {
        if (opts.suite != "ch5kernel" || !rp_core::predictive_barrier_supported()) {
            std::fprintf(stderr, "Chapter 5 preview methods require --suite ch5kernel and the NP=76 predictive barrier solver build.\n");
            return 1;
        }
        // Explicit selection preserves the released catalog and the paired case's forecast and seed.
        for (auto &c : all) {
            if (c.method == "joint_k2" && requested("joint_preview")) c.method = "joint_preview";
            else if (c.method == "ch4only" && requested("ch4only_preview")) c.method = "ch4only_preview";
            else continue;
            c.name = c.chapter + "_" + c.scenario_label + "_" + c.method + "_run" + std::to_string(c.run_id);
        }
    }
    if (requested("risk_cost_only")) {
        std::fprintf(stderr, "risk_cost_only requires the retired obstacle-risk objective; open its archived recording.\n");
        return 1;
    }
    const bool ch4_kernel_suite = opts.suite == "ch4kernel";
    if (ch4_kernel_suite && requested("full_preview") && !rp_core::predictive_barrier_supported()) {
        std::fprintf(stderr, "full_preview requires the predictive barrier solver build.\n");
        return 1;
    }
    if (ch4_kernel_suite && rp_core::predictive_barrier_supported()) {
        const size_t original_count = all.size();
        for (size_t i = 0; i < original_count; ++i) {
            if (all[i].method != "full_k2") continue;
            auto preview = all[i];
            preview.method = "full_preview";
            preview.name = preview.chapter + "_" + preview.scenario_label + "_full_preview_run" + std::to_string(preview.run_id);
            all.push_back(std::move(preview));
        }
    }
    if (((ch4_kernel_suite && requested("full_k2")) || (chapter5 && requested("joint_k2"))) &&
        !rp_core::lane_half_supported()) {
        std::fprintf(stderr, "Kernel v2 requires the NP=35 ch4-rotated solver build.\n");
        return 1;
    }
    if (ch4_kernel_suite && requested("full_rotated") && !rp_core::front_rotated_kernel_supported()) {
        std::fprintf(stderr, "full_rotated requires the ch4-rotated solver build.\n");
        return 1;
    }
    if (opts.suite == "v2ch3" && (opts.method_filter == "MCTSnoRisk" ||
                                  opts.case_name.find("_MCTSnoRisk_run") != std::string::npos)) {
        // Use the same scenario, planner seed and controller as each paired MCTS case.
        all.erase(std::remove_if(all.begin(), all.end(), [](const rp_sim::CaseConfig &c) {
            return c.method != "MCTS";
        }), all.end());
        for (auto &c : all) {
            c.method = "MCTSnoRisk";
            c.name = c.chapter + "_" + c.scenario_label + "_" + c.method + "_run" + std::to_string(c.run_id);
            c.rp_cfg.mcts.use_risk = 0;
        }
    }
    if (chapter5 && opts.suite != "ch5kernel") {
        if (requested("joint_rotated") && !rp_core::front_rotated_kernel_supported()) {
            std::fprintf(stderr, "joint_rotated requires the ch4-rotated solver build.\n");
            return 1;
        }
        if (rp_core::front_rotated_kernel_supported()) rp_sim::append_ch5_rotated_pairs(all);
        if (rp_core::lane_half_supported()) rp_sim::append_ch5_k2_pairs(all);
    }
    const bool paired_ellipse = ch4_kernel_suite && requested("ellipse");
    if (paired_ellipse || (chapter4 && requested("cbf_only")) || (chapter5 && requested("joint_cbf"))) {
        const std::string canonical = chapter4 ? "full" : "joint";
        const std::string method = paired_ellipse ? "ellipse" : (chapter4 ? "cbf_only" : "joint_cbf");
        all.erase(std::remove_if(all.begin(), all.end(), [&](const rp_sim::CaseConfig &c) {
            return c.method != canonical;
        }), all.end());
        for (auto &c : all) {
            c.method = method;
            c.name = c.chapter + "_" + c.scenario_label + "_" + method + "_run" + std::to_string(c.run_id);
            if (paired_ellipse) c.rp_cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_ELLIPSE;
        }
    }
    std::vector<rp_sim::CaseConfig> selected;
    std::set<std::string> changed_mcts_cases;
    bool any_ci = false;
    const bool exact_scenario = opts.suite == "ch5kernel" && !opts.scen_filter.empty() &&
        std::any_of(all.begin(), all.end(), [&](const rp_sim::CaseConfig &c) {
            return c.scenario_label == opts.scen_filter;
        });
    for (const auto &c : all) {
        if (!opts.case_name.empty() && c.name != opts.case_name) continue;
        if (exact_scenario ? c.scenario_label != opts.scen_filter :
            c.scenario_label.find(opts.scen_filter) == std::string::npos) continue;
        if (!opts.method_filter.empty()) {
            const bool exact = opts.is_kernel_suite() ||
                (opts.suite == "v2ch3" && (opts.method_filter == "MCTS" || opts.method_filter == "MCTSnoRisk")) || (chapter5 &&
                (opts.method_filter == "joint" || opts.method_filter == "joint_rotated" ||
                 opts.method_filter == "joint_k2" || opts.method_filter == "joint_cbf"));
            if (exact ? c.method != opts.method_filter :
                c.method.find(opts.method_filter) == std::string::npos) continue;
        }
        if (c.method == "full_conflict" && !requested("full_conflict")) continue;
        if (c.uses_k2() && !rp_core::lane_half_supported()) continue;
        if (c.method == "full_rotated" && !rp_core::front_rotated_kernel_supported()) continue;
        if (opts.tier_filter > 0 && c.tier != opts.tier_filter) continue;
        if (opts.ci_local_radius >= 0. && !uses_cutin_stage_amplitude(c)) {
            std::fprintf(stderr, "--ci-local-radius requires the non-preview kernel v2 controller.\n");
            return 1;
        }
        if (!c.uses_k2() && (opts.has_k2_overrides() ||
            (chapter5 && (opts.ctl_sigma > 0 || opts.ctl_base >= 0 || opts.conflict_tuned)))) {
            std::fprintf(stderr, "Select a kernel v2 method or case for these overrides. %s uses a different controller.\n",
                         c.name.c_str());
            return 1;
        }
        if (opts.conflict_tuned && !c.uses_conflict_amplitude()) {
            std::fprintf(stderr, "Select a conflict-amplitude method or case to override its parameters.\n");
            return 1;
        }
        selected.push_back(c);
        auto &configured = selected.back();
        if (opts.duration_s > 0.) {
            const double ticks = opts.duration_s / configured.rp_cfg.mpc.Ts;
            if (!std::isfinite(ticks) || ticks < 1. || ticks >= std::numeric_limits<int>::max() ||
                std::abs(ticks - std::round(ticks)) > 1.e-7) {
                std::fprintf(stderr, "--duration-s must span an integral number of control steps.\n");
                return 1;
            }
            configured.rp_cfg.stop_time = opts.duration_s;
        }
        if (opts.has_mcts_overrides() && c.rp_cfg.planner_mode == RP_PLANNER_MCTS) {
            auto &m = configured.rp_cfg.mcts;
            if (opts.mcts_gamma >= 0) m.gamma = opts.mcts_gamma;
            if (opts.w_risk >= 0) m.w_risk = opts.w_risk;
            if (opts.w_speed >= 0) m.w_speed = opts.w_speed;
            if (opts.w_lane >= 0) m.w_lane = opts.w_lane;
            const auto &base = c.rp_cfg.mcts;
            if (m.gamma != base.gamma || m.w_risk != base.w_risk ||
                m.w_speed != base.w_speed || m.w_lane != base.w_lane) changed_mcts_cases.insert(c.name);
        }
        if (opts.v0_override_kmh >= 0.0) {
            auto &scene = configured.scenario;
            const double speed = opts.v0_override_kmh / 3.6;
            if (scene.id == "CI" && !scene.actors.empty() &&
                (std::isfinite(opts.ci_d0) || std::isfinite(opts.ci_dv))) {
                // Preserve the original approach timing while rebuilding the gap trigger below.
                scene.actors[0].v0 += speed - scene.ego_v0;
            }
            scene.ego_v0 = speed;
            configured.rp_cfg.v_des = configured.scenario.ego_v0;
        }
        if (opts.mu_override > 0.0) configured.mu = opts.mu_override;
        if (opts.time_tau_override >= 0.f) configured.rp_cfg.prisk.time_tau = opts.time_tau_override;
        if (opts.legacy_uct_output) configured.rp_cfg.mcts.legacy_mean_output = 1;
        if (opts.ctl_sigma > 0) configured.rp_cfg.ctl.sigma_min = opts.ctl_sigma;
        if (opts.ctl_base >= 0) configured.rp_cfg.ctl.a_base = opts.ctl_base;
        if (opts.conflict_tuned && c.uses_conflict_amplitude()) configured.conflict = opts.conflict;
        if (c.uses_k2()) {
            if (opts.lane_half > 0) configured.lane_half_m = opts.lane_half;
            if (opts.ci_local_radius > 0.) {
                if (opts.ci_local_radius < configured.lane_half_m ||
                    opts.ci_local_radius >= configured.rp_cfg.lane_width) {
                    std::fprintf(stderr, "--ci-local-radius must be at least the base radius and below the lane width.\n");
                    return 1;
                }
                if (opts.ci_local_radius > configured.lane_half_m && !rp_core::cutin_local_radius_supported()) {
                    std::fprintf(stderr, "--ci-local-radius expansion requires the NP40 solver build.\n");
                    return 1;
                }
                configured.conflict.cutin_radius_m = opts.ci_local_radius;
            }
            if (opts.r_thr > 0) configured.rp_cfg.ctl.r_thr = opts.r_thr;
            if (opts.gamma_cbf > 0) configured.rp_cfg.ctl.gamma_cbf = opts.gamma_cbf;
        }
        if (opts.has_ci_overrides() && c.scenario_label.compare(0, 3, "CI-") == 0) {
            try {
                rp_sim::apply_ch4_ci_overrides(configured, opts.ci_d0, opts.ci_dv, opts.ci_tlc, opts.ci_delay);
            } catch (const std::exception &e) {
                std::fprintf(stderr, "%s: %s\n", c.name.c_str(), e.what());
                return 1;
            }
            any_ci = true;
        }
        if (!opts.actor_params.empty()) {
            try {
                rp_sim::apply_actor_overrides(configured, opts.actor_params);
            } catch (const std::exception &e) {
                std::fprintf(stderr, "%s: %s\n", c.name.c_str(), e.what());
                return 1;
            }
        }
    }

    if (selected.empty()) {
        std::fprintf(stderr, "No cases matched filters in suite=%s\n", opts.suite.c_str());
        return 1;
    }
    if (mgs::pipe_enabled()) {
        auto& c = selected.front();
        if (selected.size()!=1 || opts.suite!="ch5kernel" || opts.resume ||
            c.rp_cfg.plan.N!=61 || c.rp_cfg.plan.dt!=.05 ||
            c.rp_cfg.mpc.N!=50 || c.rp_cfg.mpc.Ts!=.025) {
            std::fprintf(stderr, "RP_MGS_PIPE requires one fresh ch5kernel case on the P2 grid\n");
            return 1;
        }
        c.rp_cfg.prediction_mode = RP_PRED_EXTERNAL;
        c.scenario.scheduled_oracle = false;
    }
    if (opts.has_ci_overrides() && !any_ci) {
        std::fprintf(stderr, "CI overrides require a Chapter 4 CI grid case.\n");
        return 1;
    }
    if (opts.has_mcts_overrides() && std::none_of(selected.begin(), selected.end(),
        [](const rp_sim::CaseConfig &c) { return c.rp_cfg.planner_mode == RP_PLANNER_MCTS; })) {
        std::fprintf(stderr, "MCTS parameter overrides require at least one MCTS case.\n");
        return 1;
    }
    if (opts.list_cases) {
        for (const auto &c : selected) std::puts(c.name.c_str());
        return 0;
    }
    if (opts.describe_case) {
        const auto settings = run_settings(selected.front(), opts);
        std::fputs(settings.c_str(), stdout);
        return 0;
    }
    if (!opts.manifest.empty()) {
        try {
            rp_sim::write_v2_scenario_manifest(opts.manifest, selected, opts.is_kernel_suite() || any_ci,
                                               !opts.actor_params.empty(), opts.has_mcts_overrides() || opts.suite == "ch5kernel",
                                               opts.suite == "ch5kernel");
        } catch (const std::exception &e) {
            std::fprintf(stderr, "Manifest failed: %s\n", e.what());
            return 1;
        }
        return 0;
    }

    if (!rp_sim::ensure_directories(opts.out_dir)) {
        std::fprintf(stderr, "Cannot create output directory: %s\n", opts.out_dir.c_str());
        return 1;
    }
    const std::string csv_path = opts.out_dir + "/metrics_" + opts.suite + "_" + opts.plant + ".csv";
    const std::string profile_path = opts.out_dir + "/controller_" + opts.suite + "_" + opts.plant + ".txt";
    std::ostringstream profile;
    profile << std::setprecision(std::numeric_limits<double>::max_digits10)
            << "obstacle_risk_objective=0\nroad_comfort_half_width_m=";
    if (rp_controller_has_road_comfort_band()) profile << RP_ROAD_COMFORT_HALF_WIDTH_M;
    else profile << "none";
    profile << "\nroad_comfort_weight=";
    if (rp_controller_has_road_comfort_band()) profile << rp_controller_road_comfort_weight();
    else profile << "none";
    profile << '\n';
    const auto &mpc = selected.front().rp_cfg.mpc;
    const std::string legacy_profile = profile.str();
    const bool historical_grid = mpc.Ts == 0.025 && mpc.N == 50;
    profile << "mpc_sample_time_s=" << mpc.Ts << "\nmpc_intervals=" << mpc.N
            << "\nmpc_horizon_s=" << mpc.Ts * mpc.N << '\n';
    std::set<std::string> done_cases;
    if (opts.resume && rp_sim::file_exists(csv_path)) {
        std::ifstream existing(csv_path);
        std::string line;
        std::getline(existing, line);
        if (std::getline(existing, line)) {
            std::ifstream signature(profile_path, std::ios::binary);
            std::ostringstream saved;
            saved << signature.rdbuf();
            if (!signature.is_open() || (saved.str() != profile.str() &&
                !(historical_grid && saved.str() == legacy_profile))) {
                std::fprintf(stderr, "Cannot resume metrics with a different MPC objective, road comfort band or sampling grid: %s\nUse a separate output directory.\n", csv_path.c_str());
                return 1;
            }
        }
        done_cases = load_completed_cases(csv_path);
    } else {
        if (!rp_sim::write_metrics_csv_header(csv_path)) {
            std::fprintf(stderr, "Failed to create metrics CSV: %s\n", csv_path.c_str());
            return 1;
        }
    }
    if (!write_settings_file(profile_path, profile.str())) {
        std::fprintf(stderr, "Cannot record MPC configuration: %s\n", profile_path.c_str());
        return 1;
    }
    for (const auto &c : selected) {
        const auto path = opts.out_dir + "/" + c.name + ".scenario.json";
        const auto effective = run_settings(c, opts);
        if (opts.resume && done_cases.count(c.name)) {
            std::ifstream file(path, std::ios::binary);
            std::ostringstream saved;
            saved << file.rdbuf();
            const std::string recorded = saved.str();
            const bool has_timing = recorded.find("\"mpc_sample_time_s\"") != std::string::npos;
            const bool legacy_mcts = opts.suite != "ch5kernel" && !c.uses_k2() && !changed_mcts_cases.count(c.name);
            if (!file.is_open() || (!has_timing && !historical_grid) ||
                (recorded != run_settings(c, opts, true, has_timing) &&
                 !(legacy_mcts && recorded == run_settings(c, opts, false, has_timing)))) {
                std::fprintf(stderr, "Cannot resume %s with different or unrecorded settings: %s\n",
                             c.name.c_str(), path.c_str());
                return 1;
            }
        } else if (!write_settings_file(path, effective)) {
            std::fprintf(stderr, "Cannot write %s\n", path.c_str());
            return 1;
        }
        if (selected.size() == 1 && !write_settings_file(opts.out_dir + "/scenario.json", effective))
            return 1;
    }
    try {
        rp_sim::write_v2_scenario_manifest(opts.out_dir + "/scenario_manifest.csv", selected, true,
                                           !opts.actor_params.empty(), opts.has_mcts_overrides() || opts.suite == "ch5kernel",
                                           opts.suite == "ch5kernel");
    } catch (const std::exception &e) {
        std::fprintf(stderr, "Cannot record effective scenarios: %s\n", e.what());
        return 1;
    }

    std::printf("=== rp_sim_runner suite=%s plant=%s matched=%zu resumed=%zu ===\n",
                opts.suite.c_str(), opts.plant.c_str(), selected.size(), done_cases.size());

    int n_ok = 0, n_fail = 0, n_err = 0;
    for (size_t i = 0; i < selected.size(); ++i) {
        const auto &c = selected[i];
        if (done_cases.count(c.name)) continue;

        std::printf("[planner] case=%s time_tau=%.7g legacy_mean_output=%d\n",
                    c.name.c_str(), c.rp_cfg.prisk.time_tau, c.rp_cfg.mcts.legacy_mean_output);
        const auto m = run_single_case(c, opts);
        rp_sim::append_metrics_csv_row(csv_path, m);

        if (m.error) {
            ++n_err;
            std::printf("[%zu/%zu] %-30s ERROR: %s\n", i + 1, selected.size(),
                        c.name.c_str(), m.error_message.c_str());
        } else {
            if (m.success) ++n_ok;
            else ++n_fail;
            std::printf("[%zu/%zu] %-30s succ=%d col=%d off=%d infeas=%.3f mpc=%.2fms min_gap=%.2fm t_end=%.2fs wall=%.2fs\n",
                        i + 1, selected.size(), c.name.c_str(),
                        m.success ? 1 : 0, m.collision ? 1 : 0, m.offroad ? 1 : 0,
                        m.infeasible_ratio, m.mpc_ms_mean, m.min_gap_m, m.t_end, m.wall_s);
        }
    }

    std::printf("=== Summary: %d success, %d non-success, %d errors | CSV: %s ===\n",
                n_ok, n_fail, n_err, csv_path.c_str());
    return (n_err == 0) ? 0 : 2;
}
