#include "scenario_engine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace rp_sim {
namespace {
constexpr double kLane = 3.5;
constexpr double kLen[] = {5.27, 5.09, 4.69, 5.27, 5.09};
constexpr double kWidth[] = {1.95, 1.88, 1.90, 1.95, 1.88};
constexpr double kEgoLen = 4.69;
constexpr double kTypicalStopTime = 20.0;
constexpr double kChapter3StopTime = 30.0;
constexpr double kApproachTime = 2.5;
struct QuantileRow { int n; std::array<double, 3> q; };
using Quantiles = std::map<std::string, QuantileRow>;

Quantiles read_quantiles(const std::string &path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read highD quantiles: " + path);
    std::string line;
    if (!std::getline(in, line) || line.find("family,metric,n,p10,p50,p90") == std::string::npos)
        throw std::runtime_error("expected family,metric,n,p10,p50,p90 in " + path);
    Quantiles rows;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::istringstream record(line);
        std::string family, metric, count, v;
        std::getline(record, family, ',');
        std::getline(record, metric, ',');
        std::getline(record, count, ',');
        QuantileRow row{std::stoi(count), {}};
        if (row.n > 0) {
            for (double &q : row.q) {
                if (!std::getline(record, v, ',')) throw std::runtime_error("incomplete quantile row " + line);
                q = std::stod(v);
                if (!std::isfinite(q)) throw std::runtime_error("nonfinite quantile: " + line);
            }
        }
        rows.emplace(family + "." + metric, row);
    }
    return rows;
}

std::string label_of(const std::string &family, int variant) {
    return family + "-" + (variant < 10 ? "0" : "") + std::to_string(variant);
}

// FNV-1a with separate named draws keeps all methods and chapters paired.
// The resulting inputs are stable across standard library RNG implementations.
std::uint32_t stable_hash(const std::string &key) {
    std::uint32_t hash = 2166136261u;
    for (unsigned char ch : key) hash = (hash ^ ch) * 16777619u;
    return hash;
}
double perturb(const std::string &label, int seed, const char *quantity, double half_range) {
    const auto h = stable_hash(label + "/" + quantity + "/" + std::to_string(seed));
    // Avalanche adjacent seed strings before mapping to the interval.
    std::uint32_t x = h ^ (h >> 16);
    x *= 0x85ebca6bu;
    x ^= x >> 13;
    x *= 0xc2b2ae35u;
    x ^= x >> 16;
    return half_range * (2.0 * (x / 4294967295.0) - 1.0);
}

ActorSpec actor(int slot, double x, double y, double v) {
    return {x, y, v, kLen[slot], kWidth[slot], {}, {}};
}
LcSpec time_lc(double t0, double target_y, double mean_vlat) {
    LcSpec lc;
    lc.type = LcSpec::TIME;
    lc.t0 = t0;
    lc.y_to = target_y;
    lc.vlat = mean_vlat;
    return lc;
}
double bumper_to_center(double net_gap, int slot) {
    return net_gap + 0.5 * (kEgoLen + kLen[slot]);
}

void place_gap_trigger_at_approach(const ScenarioSpec &scene, ActorSpec &actor) {
    // x0 is relative to ego. At nominal cruise, the center gap reaches d0 after the approach.
    actor.x0 = actor.lc.d0 + (scene.ego_v0 - actor.v0) * kApproachTime;
}

ScenarioSpec make_traffic(const Quantiles *quantiles, const std::string &family, int variant, int seed) {
    ScenarioSpec s;
    s.id = label_of(family, variant);
    s.scheduled_oracle = true;
    s.parameter_source.clear();
    const double ego = s.ego_v0;
    const double dg = perturb(s.id, seed, "gap_m", 1.5);
    const double dv = perturb(s.id, seed, "speed_mps", 0.4);
    const double dt = perturb(s.id, seed, "time_s", 0.25);
    const int i = variant - 1;
    auto measured = [&](const std::string &key, int quantile, double lo, double hi, double fallback) {
        if (!s.parameter_source.empty()) s.parameter_source += " | ";
        if (!quantiles) {
            s.parameter_source += "engineering " + key + "=" + std::to_string(fallback);
            return fallback;
        }
        const auto it = quantiles->find(key);
        if (it == quantiles->end()) throw std::runtime_error("missing highD metric: " + key);
        if (it->second.n == 0) {
            s.parameter_source += key + " n=0; engineering fallback";
            return fallback;
        }
        const char *percentile[] = {"p10", "p50", "p90"};
        s.parameter_source += key + "." + percentile[quantile] + " clipped[" +
            std::to_string(lo) + ":" + std::to_string(hi) + "]";
        return std::max(lo, std::min(it->second.q.at(quantile), hi));
    };

    if (family == "CI") {
        constexpr int gaps[] = {1, 0, 2, 0};
        constexpr int speeds[] = {1, 2, 1, 0};
        const double gap = measured("cut_in_following.gap_m", gaps[i], 8, 48, 22) + dg;
        const double closing = measured("cut_in_following.closing_speed_mps", speeds[i], -4, 6, 2) + dv;
        // For quintic y(t), peak crossing speed is 1.875 times mean speed.
        const double vlat = measured("cut_in_following.lateral_speed_mps", i % 3, 0.8, 2.4, 1.3) / 1.875;
        const double t0 = 2.0 + dt;
        const double cross_t = t0 + 0.5 * kLane / vlat;
        const double side = (variant % 2 == 0 ? -kLane : kLane);
        s.actors = {actor(0, bumper_to_center(gap, 0) + closing * cross_t, side, ego - closing),
                    actor(1, 78 + dg, 0, ego + 1.2), actor(2, -18 - dg, -side, ego - 0.8)};
        s.actors[0].lc = time_lc(t0, 0, vlat);
    } else if (family == "CO") {
        const double gap = measured("cut_out.exposed_gap_m", i, 25, 65, 36) + dg;
        const double closing = measured("cut_out.closing_speed_mps", 1 + i, 1.0, 5.0, 3.0) + dv;
        const double t0 = 1.7 + dt;
        const double cross_t = t0 + 0.5 * kLane / 0.9;
        s.actors = {actor(0, bumper_to_center(12 + dg, 0), 0, ego - 0.6),
                    actor(1, bumper_to_center(gap, 1) + closing * cross_t, 0, ego - closing),
                    actor(2, -18 - dg, -kLane, ego - 1.0)};
        s.actors[0].lc = time_lc(t0, kLane, 0.9);
        s.actors[1].speed = {{cross_t + 0.7, ego - closing - 3.0, 2.6}};
    } else if (family == "LC") {
        // The engineering LC-01 places the fast rear 15 m closer. Historical
        // highD cases keep their measured gap and original missing-data fallback.
        const double nominal_gap = quantiles ? 22.0 : 7.0;
        const double gap = measured("fast_rear.gap_m", i, 8, 40, nominal_gap) + dg;
        const double closing = measured("fast_rear.closing_speed_mps", 2 - i, 2.7, 5.6, 4.0) + dv;
        s.actors = {actor(0, 37 + dg, 0, ego - 3.8),
                    actor(1, -bumper_to_center(gap, 1), kLane, ego + closing),
                    actor(2, 19 - dg, -kLane, ego - 2.6)};
        if (variant == 2) s.actors[1].speed = {{2.0 + dt, ego - 0.5, 2.0}};
    } else if (family == "DN") {
        const double gap = measured("dense_following.min_gap_m", i, 8, 33, 18) + dg;
        const double spread = measured("dense_following.speed_std_mps", 2 - i, 0.5, 2.0, 1.2);
        const double head = bumper_to_center(gap, 0);
        const double lead_shift = quantiles ? 0.0 : 10.0;
        // Three consecutive main-lane vehicles (including ego); both flanks occupied.
        s.actors = {actor(0, head + lead_shift, 0, ego - spread + dv), actor(1, 2 * head + 3, 0, ego - 0.5 * spread),
                    actor(2, -8 - dg, kLane, ego + spread), actor(3, 18 + dg, -kLane, ego - spread),
                    actor(4, 32 + dg, kLane, ego + spread)};
        s.actors[0].speed = {{2.7 + dt, ego - 2.0 * spread, 1.0},
                             {6.5 + dt, ego - spread, 0.8}};
    } else if (family == "BR") {
        constexpr double decel[] = {3.0, 5.0, 8.0};
        const double thw = measured("hard_brake.initial_thw_s", i, 0.9, 1.8, i == 0 ? 1.5 : 1.0);
        s.actors = {actor(0, bumper_to_center(thw * ego + dg, 0), 0, ego + dv),
                    actor(1, -12 - dg, kLane, ego + 0.7), actor(2, 14 + dg, -kLane, ego - 0.7)};
        s.actors[0].speed = {{2.0 + dt, 2.0, decel[i]}};
        s.parameter_source += " | prescribed stress brake 3/5/8 mps2";
    } else if (family == "BS" || family == "CH") {
        const bool chain = family == "CH";
        const double gap = measured("cut_in_following.gap_m", i, 10, 32, 20) + dg;
        const double vlat = measured("cut_in_following.lateral_speed_mps", 1, 0.9, 2, 1.3) / 1.875;
        const double cut_speed = ego - 2.2 + dv;
        s.actors = {actor(0, bumper_to_center(gap, 0) + 9, kLane, cut_speed),
                    actor(1, bumper_to_center(gap + 28, 1) + 9, chain ? kLane : -kLane, cut_speed + 0.5),
                    actor(2, 95 + dg, 0, ego + 1.5), actor(3, -24 - dg, -kLane, ego - 1.5)};
        const double t0 = 1.8 + dt;
        // In a chain the forward actor goes first, followed by its rear neighbor.
        s.actors[0].lc = time_lc(chain ? t0 + (i == 0 ? 2.5 : 4) : t0, 0, vlat);
        s.actors[1].lc = time_lc(chain ? t0 : t0 + (i == 0 ? 0 : 2.2), 0, vlat);
        s.parameter_source += " | engineering multi-vehicle event composition/timing";
    } else if (family == "MG") {
        constexpr double gaps[] = {20, 10, 20, 30};
        const double main_speed = (variant == 3 || variant == 4 ? 80.0 : 60.0) / 3.6 + dv;
        const double gap = gaps[i] + dg;
        // Slot is defined at the reference midpoint x=70 for a nominal constant-speed ego.
        const double dx = (ego - main_speed) * (70.0 / ego);
        s.ego_y0 = -kLane;
        s.actors = {actor(0, dx + bumper_to_center(gap, 0), 0, main_speed),
                    actor(1, dx - bumper_to_center(gap, 1), 0, main_speed),
                    actor(2, dx + 42, kLane, main_speed + 0.6),
                    actor(3, dx - 26, kLane, main_speed - 0.6)};
        if (variant == 2) s.actors[1].speed = {{2.3 + dt, main_speed + 2.2, 1.25},
                                              {6.8 + dt, main_speed, 1.25}};
        if (variant == 3) s.actors[1].speed = {{2.3 + dt, main_speed - 3.0, 1.5}};
        s.parameter_source = "engineering ramp geometry, gap, cruise/block/yield response; exiD unavailable";
    } else {
        throw std::runtime_error("unknown v2 scenario family " + family);
    }
    if (!quantiles && family != "MG") {
        // Preserve the seed's timing jitter and the offsets between all maneuvers.
        double first_event = std::numeric_limits<double>::infinity();
        for (const auto &a : s.actors) {
            if (a.lc.type == LcSpec::TIME) first_event = std::min(first_event, a.lc.t0);
            for (const auto &event : a.speed) first_event = std::min(first_event, event.t);
        }
        const double event_shift = std::isfinite(first_event) ? 2.75 + dt - first_event : 0.0;
        for (auto &a : s.actors) {
            const bool timed = a.lc.type == LcSpec::TIME || !a.speed.empty();
            // A timed actor recovers its original gap at the corresponding
            // maneuver. Background traffic recovers its original opening gap at 2.5 s.
            a.x0 += (ego - a.v0) * (timed ? event_shift : kApproachTime);
            if (a.lc.type == LcSpec::TIME) a.lc.t0 += event_shift;
            for (auto &event : a.speed) event.t += event_shift;
        }
        s.parameter_source += " | nominal 2.5 s approach; background x back-projected at relative speed";
    }
    return s;
}

void set_merge_reference(rp_config &cfg) {
    // Long straight approach and exit keep both the planner and controller inside the route.
    cfg.ref.n = 391;
    for (int k = 0; k < cfg.ref.n; ++k) {
        const double x = -40.0 + k;
        const double u = std::max(0.0, std::min((x - 35.0) / 70.0, 1.0));
        cfg.ref.x[k] = x;
        cfg.ref.y[k] = kLane * (u * u * u * (10.0 + u * (-15.0 + 6.0 * u)) - 1.0);
    }
}

struct Method { const char *name; int planner; int control; };
constexpr int tr = RP_CTRL_TRACKING;
constexpr int cbf = RP_CTRL_CBF;
const std::vector<Method> ch3 = {{"MCTS", RP_PLANNER_MCTS, tr}, {"DP", RP_PLANNER_DP, tr}};
const std::vector<Method> ch4 = {{"full", RP_PLANNER_LANE, tr|cbf},
                                 {"tracking", RP_PLANNER_LANE, tr}};
const std::vector<Method> ch5 = {{"joint", RP_PLANNER_MCTS, tr|cbf}, {"ch3only", RP_PLANNER_MCTS, tr},
                                 {"ch4only", RP_PLANNER_LANE, tr|cbf}};
const std::vector<Method> base = {{"mcts", RP_PLANNER_MCTS, tr}, {"dp", RP_PLANNER_DP, tr},
                                  {"idm_mobil", RP_PLANNER_IDM_MOBIL, tr}, {"frenet", RP_PLANNER_FRENET, tr}};

void set_method(CaseConfig &c, const char *method) {
    c.method = method;
    c.name = c.chapter + "_" + c.scenario_label + "_" + c.method + "_run" + std::to_string(c.run_id);
}

void set_k2_defaults(CaseConfig &c) {
    c.kernel = CaseConfig::Kernel::FrontCompact;
    c.rp_cfg.ctl.sigma_min = 3.0;
    c.rp_cfg.ctl.a_base = 0.0;
    c.lane_half_m = 2.2;
}

void append_joint_kernel(std::vector<CaseConfig> &cases, CaseConfig::Kernel kernel) {
    const auto original_count = cases.size();
    for (size_t i = 0; i < original_count; ++i) {
        if (cases[i].chapter != "CH5" || cases[i].method != "joint") continue;
        CaseConfig variant = cases[i];
        if (kernel == CaseConfig::Kernel::FrontCompact) {
            set_method(variant, "joint_k2");
            set_k2_defaults(variant);
        } else {
            set_method(variant, "joint_rotated");
            variant.kernel = kernel;
        }
        cases.push_back(std::move(variant));
    }
}

std::string actors_text(const ScenarioSpec &scene) {
    std::ostringstream out;
    out << std::setprecision(12);
    for (size_t i = 0; i < scene.actors.size(); ++i) {
        if (i) out << '|';
        const auto &a = scene.actors[i];
        out << (i+1) << ':' << !a.is_parked() << ':' << a.x0 << ':' << a.y0 << ':' << a.v0
            << ':' << a.len << ':' << a.width << ':' << a.lc.type << ':' << a.lc.t0 << ':' << a.lc.d0
            << ':' << a.lc.ttc0 << ':' << a.lc.t_min << ':' << a.lc.delay << ':' << a.lc.y_to << ':' << a.lc.vlat;
        for (const auto &e : a.speed) out << '@' << e.t << ':' << e.v_target << ':' << e.accel;
    }
    return out.str();
}
} // namespace

std::vector<CaseConfig> build_v2_cases(const std::string &suite, const std::string &quantile_csv,
                                       bool force_engineering_typical) {
    const bool engineering_typical = force_engineering_typical || quantile_csv.empty();
    const Quantiles quantiles = engineering_typical ? Quantiles{} : read_quantiles(quantile_csv);
    const bool is_ch3 = suite == "v2ch3", is_ch4 = suite == "v2ch4", is_ch5 = suite == "v2ch5";
    if (!is_ch3 && !is_ch4 && !is_ch5 && suite != "v2base") throw std::runtime_error("unknown v2 suite " + suite);
    const std::string chapter = is_ch3 ? "CH3" : is_ch4 ? "CH4" : is_ch5 ? "CH5" : "BASE";
    std::vector<std::pair<std::string, int>> families = {{"CI",4},{"CO",2},{"LC",3},{"DN",3},{"BS",2},{"CH",2},{"MG",4}};
    std::vector<CaseConfig> cases;
    if (is_ch4) {
        // The historical CI grid and the engineering case share gap triggers and driver delays.
        for (auto &c : build_ch4_cases()) {
            if (engineering_typical && c.scenario_label != "CI-7") continue;
            if (engineering_typical) {
                auto &s = c.scenario;
                place_gap_trigger_at_approach(s, s.actors.front());
                s.parameter_source = "engineering CI-7; original gap trigger and driver delay; nominal 2.5 s approach";
                c.rp_cfg.stop_time = kTypicalStopTime;
            }
            if (c.method == "full" || c.method == "ellipse" || c.method == "tracking") cases.push_back(std::move(c));
        }
        families = {{"BR",3},{"BS",2},{"MG",3}};
    }
    for (const auto &family_count : families) {
        const auto &family = family_count.first;
        if (engineering_typical && family == "MG") continue;
        const int count = (is_ch5 || suite == "v2base") ? 1 : family_count.second;
        const auto &methods = is_ch3 ? ch3 : is_ch4 ? ch4 : is_ch5 ? ch5 : base;
        for (int variant = 1; variant <= count; ++variant) {
            if (engineering_typical && variant != (family == "BR" ? 2 : 1)) continue;
            for (int seed : {1,2,3,4,5,70689,54101,23332}) { if (suite=="v2base" ? seed>5 : (seed==4 || seed==5)) continue;
                const auto scene = make_traffic(engineering_typical ? nullptr : &quantiles, family, variant, seed);
                for (const auto &m : methods) {
                    if (is_ch4 && family == "BS" && std::string(m.name) == "tracking") continue;
                    CaseConfig c;
                    c.chapter = chapter;
                    c.scenario_label = scene.id;
                    c.method = m.name;
                    c.run_id = seed;
                    c.name = chapter + "_" + scene.id + "_" + m.name + "_run" + std::to_string(seed);
                    c.scenario = scene;
                    rp_default_config(&c.rp_cfg);
                    c.rp_cfg.seed = stable_hash(scene.id + "/" + std::to_string(seed));
                    c.rp_cfg.stop_time = engineering_typical ? kTypicalStopTime : 15.0;
                    if (engineering_typical && (is_ch3 || is_ch5 || suite == "v2base"))
                        c.rp_cfg.stop_time = kChapter3StopTime;
                    c.rp_cfg.planner_mode = m.planner;
                    c.rp_cfg.controller_mask = m.control;
                    c.rp_cfg.prediction_mode = RP_PRED_EXTERNAL;
                    if (family == "MG") set_merge_reference(c.rp_cfg);
                    cases.push_back(std::move(c));
                }
            }
        }
    }
    return cases;
}

void append_ch5_rotated_pairs(std::vector<CaseConfig> &cases) {
    append_joint_kernel(cases, CaseConfig::Kernel::FrontGaussian);
}

void append_ch5_k2_pairs(std::vector<CaseConfig> &cases) {
    append_joint_kernel(cases, CaseConfig::Kernel::FrontCompact);
}

std::vector<CaseConfig> build_typical_ch5_supplement() {
    auto cases = build_ch5_cases();
    for (auto &c : cases) {
        c.rp_cfg.stop_time = kTypicalStopTime;
        auto &scene = c.scenario;
        for (auto &a : scene.actors) {
            if (a.is_parked()) continue;
            if (a.lc.type == LcSpec::GAP) {
                place_gap_trigger_at_approach(scene, a);
            } else {
                a.x0 += (scene.ego_v0 - a.v0) * kApproachTime;
            }
        }
        scene.parameter_source = "engineering dual-model supplement; nominal 2.5 s approach";
    }
    return cases;
}

std::vector<CaseConfig> build_ch4_kernel_cases() {
    std::vector<CaseConfig> cases;
    auto add_methods = [&](const CaseConfig &base) {
        cases.push_back(base);
        for (const char *method : {"full_rotated", "full_conflict", "full_k2"}) {
            CaseConfig c = base;
            set_method(c, method);
            if (c.method == "full_k2") set_k2_defaults(c);
            if (c.method == "full_rotated") c.kernel = CaseConfig::Kernel::FrontGaussian;
            cases.push_back(std::move(c));
        }
    };
    for (const auto &c : build_ch4_cases())
        if (c.method == "full" && c.tier == 1) add_methods(c);
    for (const auto &c : build_v2_cases("v2ch4"))
        if (c.method == "full" && (c.scenario_label == "BR-02" || c.scenario_label == "BS-01"))
            add_methods(c);

    for (const std::string label : {"FOLLOW-01", "SIDE-01"}) {
        for (int seed = 1; seed <= 3; ++seed) {
            CaseConfig c;
            c.chapter = "CH4";
            c.method = "full";
            c.scenario_label = label;
            c.run_id = seed;
            c.name = "CH4_" + label + "_full_run" + std::to_string(seed);
            rp_default_config(&c.rp_cfg);
            c.rp_cfg.seed = stable_hash(label + "/" + std::to_string(seed));
            c.rp_cfg.stop_time = kTypicalStopTime;
            c.rp_cfg.planner_mode = RP_PLANNER_LANE;
            c.rp_cfg.controller_mask = tr | cbf;
            c.rp_cfg.prediction_mode = RP_PRED_EXTERNAL;
            c.scenario.id = label;
            c.scenario.scheduled_oracle = true;
            c.scenario.parameter_source = "engineering constant-speed negative control";
            const bool follow = label == "FOLLOW-01";
            c.scenario.actors = {actor(0, follow ? bumper_to_center(35.0, 0) : 0.0,
                                       follow ? 0.0 : kLane, c.scenario.ego_v0)};
            add_methods(c);
        }
    }
    return cases;
}

std::vector<CaseConfig> build_ch5_kernel_cases() {
    std::vector<CaseConfig> cases;
    auto add_methods = [&](const CaseConfig &source) {
        // Keep the source's traffic, seed, prediction mode and observation window
        // identical for each planner/controller pair, including the single domains.
        for (const auto &method : ch5) {
            CaseConfig c = source;
            c.chapter = "CH5";
            set_method(c, method.name);
            c.rp_cfg.planner_mode = method.planner;
            c.rp_cfg.controller_mask = method.control;
            if (c.method == "ch4only") set_k2_defaults(c);
            cases.push_back(std::move(c));
        }
    };

    for (const auto &c : build_v2_cases("v2ch3"))
        if (c.method == "MCTS") add_methods(c);
    for (const auto &c : build_ch4_kernel_cases())
        if (c.method == "full" && (c.scenario.id == "CI" || c.scenario_label == "BR-02")) add_methods(c);
    // CI-6/7 above retain the Chapter 4 cut-in inputs. The two remaining
    // Chapter 5 scenarios carry their original LSTM inputs and observation windows.
    for (const auto &c : build_ch5_cases())
        if (c.method == "joint" && (c.scenario_label == "S1-dense" || c.scenario_label == "S5-mixed"))
            add_methods(c);
    append_ch5_k2_pairs(cases);
    return cases;
}

void apply_ch4_ci_overrides(CaseConfig &c, double d0_m, double dv_kmh, double t_lc_s, double delay_s) {
    if (std::isnan(d0_m) && std::isnan(dv_kmh) && std::isnan(t_lc_s) && std::isnan(delay_s)) return;
    auto &s = c.scenario;
    if (c.chapter != "CH4" || s.id != "CI" || s.actors.empty())
        throw std::invalid_argument("CI options require a chapter 4 CI case");
    auto &a = s.actors.front();
    if ((!std::isnan(d0_m) && (!std::isfinite(d0_m) || d0_m <= 0)) ||
        (!std::isnan(dv_kmh) && (!std::isfinite(dv_kmh) || dv_kmh > 3.6 * s.ego_v0)) ||
        (!std::isnan(t_lc_s) && (!std::isfinite(t_lc_s) || t_lc_s < 0)) ||
        (!std::isnan(delay_s) && (!std::isfinite(delay_s) || delay_s < 0)))
        throw std::invalid_argument("invalid CI distance, relative speed, duration or delay");
    if (!std::isnan(d0_m) || !std::isnan(dv_kmh)) {
        const double old_dv = s.ego_v0 - a.v0;
        const bool gap_trigger = a.lc.type == LcSpec::GAP;
        const double old_d0 = gap_trigger ? a.lc.d0 : a.x0;
        const double approach = gap_trigger && std::fabs(old_dv) > 1e-9
            ? (a.x0 - old_d0) / old_dv : a.lc.t0;
        const double dv = std::isnan(dv_kmh) ? old_dv : dv_kmh / 3.6;
        const double d0 = std::isnan(d0_m) ? old_d0 : d0_m;
        a.v0 = s.ego_v0 - dv;
        a.x0 = d0 + dv * approach;
        const bool timed = std::fabs(dv) < 1e-9;
        a.lc.type = timed ? LcSpec::TIME : LcSpec::GAP;
        a.lc.t0 = timed ? approach : 0.0;
        a.lc.d0 = timed ? 0.0 : d0;
    }
    if (!std::isnan(t_lc_s)) a.lc.t_lc = t_lc_s;
    if (!std::isnan(delay_s)) a.lc.delay = delay_s;
}

void write_v2_scenario_manifest(const std::string &path, const std::vector<CaseConfig> &cases,
                                bool include_ci_parameters, bool include_actor_durations, bool include_mcts_settings,
                                bool include_kernel_settings) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("cannot write " + path);
    include_kernel_settings = include_kernel_settings || std::any_of(cases.begin(), cases.end(),
        [](const CaseConfig &c){ return c.chapter == "CH5" && c.uses_k2(); });
    const bool include_local_radius = std::any_of(cases.begin(), cases.end(),
        [](const CaseConfig &c){ return c.conflict.cutin_radius_m > 0.; });
    out << "name,chapter,scenario,method,run_id,planner_seed,mu,ego_x_m,ego_y_m,ego_v_mps,stop_time_s,"
           "n_actors,planner_mode,controller_mask,prediction_mode,route,actors,parameter_source";
    if (include_ci_parameters) out << ",ci_d0_m,ci_dv_kmh,ci_tlc_s,ci_delay_s";
    if (include_actor_durations) out << ",actor_tlc_s_by_slot";
    if (include_mcts_settings) out << ",mcts_gamma,w_risk,w_speed,w_lane,mcts_use_risk";
    if (include_kernel_settings)
        out << ",kernel_orientation,lateral_kernel,amplitude_mode,lane_half_m,sigma_min_m,a_base,"
               "gain,ttc_ref_s,d_enter_m,r_thr,gamma_cbf";
    if (include_local_radius) out << ",cutin_local_radius_m";
    out << ",obstacle_risk_objective,road_comfort_half_width_m,road_half_width_m,road_comfort_coordinate,road_comfort_weight"
           ",mpc_sample_time_s,mpc_intervals,mpc_horizon_s\n";
    out << std::setprecision(12);
    for (const auto &c : cases) {
        const auto &s = c.scenario;
        const auto n = std::count_if(s.actors.begin(), s.actors.end(), [](const ActorSpec &a){ return !a.is_parked(); });
        out << c.name << ',' << c.chapter << ',' << c.scenario_label << ',' << c.method << ',' << c.run_id << ','
            << c.rp_cfg.seed << ',' << c.mu << ',' << s.ego_x0 << ',' << s.ego_y0 << ',' << s.ego_v0 << ','
            << c.rp_cfg.stop_time << ',' << n << ',' << c.rp_cfg.planner_mode << ',' << c.rp_cfg.controller_mask << ','
            << c.rp_cfg.prediction_mode << ',' << (c.rp_cfg.ref.n > 0 ? "ramp_35m_to_105m" : "straight") << ','
            << std::quoted(actors_text(s)) << ',' << std::quoted(s.parameter_source);
        if (include_ci_parameters) {
            if (s.id == "CI" && !s.actors.empty()) {
                const auto &a = s.actors.front();
                const double d0 = a.lc.type == LcSpec::GAP ? a.lc.d0 : a.x0;
                out << ',' << d0 << ',' << (s.ego_v0 - a.v0) * 3.6 << ','
                    << a.lc.duration(a.y0) << ',' << a.lc.delay;
            } else {
                out << ",,,,";
            }
        }
        if (include_actor_durations) {
            out << ',';
            for (size_t i = 0; i < s.actors.size(); ++i) {
                const auto &a = s.actors[i];
                if (i) out << '|';
                if (!a.is_parked() && a.lc.type != LcSpec::NONE) out << a.lc.duration(a.y0);
            }
        }
        if (include_mcts_settings) {
            if (c.rp_cfg.planner_mode == RP_PLANNER_MCTS) {
                const auto &m = c.rp_cfg.mcts;
                out << ',' << m.gamma << ',' << m.w_risk << ',' << m.w_speed << ',' << m.w_lane << ',' << m.use_risk;
            } else {
                out << ",,,,,";
            }
        }
        if (include_kernel_settings) {
            if (c.rp_cfg.controller_mask & RP_CTRL_CBF) {
                const auto &ctl = c.rp_cfg.ctl;
                out << ',' << (c.uses_front_rotated_kernel() ? "front_rotated" : "world_axis_aligned")
                    << ',' << (c.uses_k2() ? "compact_cubic" : "gaussian")
                    << ',' << (c.uses_conflict_amplitude() ? "conflict" : "patent") << ',';
                if (c.uses_k2()) out << c.lane_half_m;
                out << ',' << ctl.sigma_min << ',' << ctl.a_base;
                if (c.uses_conflict_amplitude())
                    out << ',' << c.conflict.gain << ',' << c.conflict.t_ref << ',' << c.conflict.d_enter;
                else
                    out << ",,,";
                out << ',' << ctl.r_thr << ',' << ctl.gamma_cbf;
            } else {
                out << ",none,none,none,,,,,,,,";
            }
        }
        if (include_local_radius) out << ',' << c.conflict.cutin_radius_m;
        out << ",false,";
        if (rp_controller_has_road_comfort_band()) out << RP_ROAD_COMFORT_HALF_WIDTH_M;
        out << ',' << c.rp_cfg.road_half_w << ",ego_center_road_normal_d,";
        if (rp_controller_has_road_comfort_band()) {
            out << std::setprecision(std::numeric_limits<double>::max_digits10)
                << rp_controller_road_comfort_weight() << std::setprecision(12);
        }
        out << ',' << c.rp_cfg.mpc.Ts << ',' << c.rp_cfg.mpc.N << ',' << c.rp_cfg.mpc.Ts * c.rp_cfg.mpc.N << '\n';
    }
    if (!out) throw std::runtime_error("incomplete write to " + path);
}
} // namespace rp_sim
