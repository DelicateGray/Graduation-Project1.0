#include "scenarios/scenario_engine.hpp"
#include "reference_line.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace {
void check(bool condition, const std::string &message) {
    if (!condition) throw std::runtime_error(message);
}
bool close(double a, double b, double tol = 1e-7) { return std::abs(a-b) <= tol; }

struct Car { double x, y, yaw, len, wid; };
bool overlap(const Car &p, const Car &q) {
    if (std::hypot(p.x-q.x, p.y-q.y) > (std::hypot(p.len,p.wid) + std::hypot(q.len,q.wid))/2) return false;
    const auto projection = [](const Car &c, double angle) {
        return 0.5*(c.len*std::abs(std::cos(angle-c.yaw)) + c.wid*std::abs(std::sin(angle-c.yaw)));
    };
    const double half_pi = std::acos(-1.0)*0.5;
    for (double axis : {p.yaw, p.yaw+half_pi, q.yaw, q.yaw+half_pi}) {
        const double dist = std::abs((p.x-q.x)*std::cos(axis) + (p.y-q.y)*std::sin(axis));
        if (dist > projection(p,axis) + projection(q,axis)) return false;
    }
    return true;
}

void validate_traffic(const rp_sim::CaseConfig &c, double nominal_gap_trigger = 4.0) {
    const auto &s=c.scenario;
    rp_sim::ScenarioEngine engine;
    engine.init(s);
    rp_ego_state ego{s.ego_x0, s.ego_y0, 0, s.ego_v0, 0, 0};
    check(close(s.ego_y0, c.scenario_label.find("MG-")==0 ? -3.5 : 0), c.name+" initial y");
    rp_observation oracle{};
    engine.fill_observation(0, ego, true, oracle);
    check(s.actors.size()<=5, c.name+" too many actors");
    const int last_tick = static_cast<int>(std::lround(c.rp_cfg.stop_time / 0.05));
    for (int k=0; k<=last_tick; ++k) {
        const double t=k*0.05;
        ego.x=s.ego_x0+s.ego_v0*t;
        engine.step(t, ego);
        const auto &states=engine.states();
        std::vector<Car> traffic;
        for (size_t i=0; i<states.size(); ++i) {
            const auto &a=s.actors[i];
            if (a.is_parked()) continue;
            const auto &st=states[i];
            const Car car{st.x,st.y,st.yaw(),a.len,a.width};
            check(std::abs(st.y) + (a.width*std::abs(std::cos(car.yaw))+a.len*std::abs(std::sin(car.yaw)))/2 < 5.25,
                  c.name+" traffic off the carriageway");
            if (k==0) check(!overlap(car,{ego.x,ego.y,0,4.69,1.85}), c.name+" initial overlap with ego");
            for (const auto &other:traffic) check(!overlap(car,other), c.name+" overlapping traffic at t="+std::to_string(t));
            traffic.push_back(car);
            if (s.scheduled_oracle && k>=1 && k<=61) {
                check(close(st.x,oracle.pred[i].x[k-1],1e-6) && close(st.y,oracle.pred[i].y[k-1],1e-6),
                      c.name+" oracle differs from replay");
            }
            if (k==last_tick && a.lc.type!=rp_sim::LcSpec::NONE) {
                check(st.trig && (st.t_trig>0) && close(st.y,a.lc.y_to), c.name+" uncompleted lane change");
                if (a.lc.type == rp_sim::LcSpec::GAP) {
                    check(std::abs(st.t_trig - nominal_gap_trigger) < 0.02, c.name + " nominal gap trigger");
                    check(close(st.t_lc0, st.t_trig + a.lc.delay), c.name + " cut-in response delay");
                }
            }
        }
    }
    if (c.rp_cfg.ref.n>0) {
        rp_core::ReferenceLine ref;
        ref.init(c.rp_cfg.ref);
        double prev=0;
        for (int k=0;k<=250;++k) {
            const double u=std::min(1.0,std::max(0.0,(k-35)/70.0));
            const double y=3.5*(u*u*u*(10+u*(-15+6*u))-1);
            double along,lat,x2,y2,heading,curv;
            ref.xy2sd(k,y,along,lat);
            ref.sd2xy(along,0,x2,y2,heading,curv);
            check(along>prev && close(lat,0) && close(x2,k,1e-5) && close(y2,y,1e-5),c.name+" ramp geometry");
            prev=along;
        }
    }
}

void check_typical_scenarios() {
    const std::set<std::string> traffic{"CI-01","CO-01","LC-01","DN-01","BS-01","CH-01"};
    const std::set<std::string> emergency{"CI-7","BR-02","BS-01"};
    const std::map<std::string,int> totals{{"v2ch3",72},{"v2ch4",36},{"v2ch5",108},{"v2base",120}};
    check(rp_sim::build_v2_cases("v2ch3", "deliberately-missing.csv", true).size() == 72,
          "explicit engineering mode ignored the dataset path");
    for (const auto &suite : totals) {
        const auto cases = rp_sim::build_v2_cases(suite.first);
        check(static_cast<int>(cases.size()) == suite.second, suite.first + " typical case count");
        std::set<std::string> scenarios, names;
        std::set<std::pair<std::string,int>> environments;
        for (const auto &c : cases) {
            const auto &s = c.scenario;
            check(names.insert(c.name).second, "duplicate typical case " + c.name);
            const double duration = suite.first == "v2ch4" ? 20.0 : 30.0;
            check(close(c.rp_cfg.stop_time, duration), c.name + " typical run duration");
            check(s.parameter_source.find("engineering") != std::string::npos, c.name + " parameter source");
            scenarios.insert(c.scenario_label);
            if (!environments.emplace(c.scenario_label, c.run_id).second) continue;
            validate_traffic(c, 2.5);
            const auto &first = s.actors.at(0);
            double first_event = 20.0;
            for (const auto &actor : s.actors) {
                if (actor.lc.type == rp_sim::LcSpec::TIME) first_event = std::min(first_event, actor.lc.t0);
                for (const auto &event : actor.speed) first_event = std::min(first_event, event.t);
            }
            if (c.scenario_label != "LC-01" && c.scenario_label != "CI-7") {
                check(first_event >= 2.5 && first_event <= 3.0, c.name + " first scripted maneuver");
            }
            if (c.scenario_label == "CI-01") {
                check(s.scheduled_oracle && s.actors.size() == 3 &&
                      first.lc.type == rp_sim::LcSpec::TIME &&
                      !s.actors[1].is_parked() && !s.actors[2].is_parked(), "timed cut-in with background traffic");
                check(first.lc.t0 >= 2.5 && first.lc.t0 <= 3.0, c.name + " cut-in onset");
                const auto &pace = s.actors[1];
                const double dg = pace.x0 + (pace.v0 - s.ego_v0) * 2.5 - 78.0;
                const double crossing = first.lc.t0 + 0.5 * std::abs(first.y0 - first.lc.y_to) / first.lc.vlat;
                check(close(first.x0 + (first.v0 - s.ego_v0) * crossing - (4.69 + first.len)/2,
                            22.0 + dg), c.name + " nominal cut-in crossing gap");
            } else if (c.scenario_label == "CO-01") {
                const auto &exposed = s.actors.at(1);
                const auto &flank = s.actors.at(2);
                const double dg = -18.0 - (flank.x0 + (flank.v0 - s.ego_v0) * 2.5);
                const double crossing = first.lc.t0 + 1.75 / first.lc.vlat;
                check(exposed.speed.size() == 1 && close(exposed.speed[0].t, crossing + 0.7) &&
                      close(exposed.x0 + (exposed.v0 - s.ego_v0) * crossing - (4.69 + exposed.len)/2,
                            36.0 + dg), c.name + " exposed lead gap and braking time");
            } else if (c.scenario_label == "LC-01") {
                auto approach_x = [&](const rp_sim::ActorSpec &a) {
                    return a.x0 + (a.v0 - s.ego_v0) * 2.5;
                };
                const auto &fast = s.actors[1];
                const double dg = approach_x(first) - 37.0;
                check(close(-approach_x(fast) - (4.69 + fast.len)/2, 7.0 + dg) &&
                      close(fast.y0, 3.5) && fast.v0 > s.ego_v0 &&
                      close(approach_x(s.actors[2]), 19.0 - dg), c.name + " fast-rear approach geometry");
            } else if (c.scenario_label == "DN-01") {
                const auto &flank = s.actors[3];
                const double dg = flank.x0 + (flank.v0 - s.ego_v0) * 2.5 - 18.0;
                const auto &left_rear = s.actors.at(2);
                const auto &left_front = s.actors.at(4);
                check(close(left_rear.y0, 3.5) && close(left_front.y0, 3.5) &&
                      close(left_rear.x0 + (left_rear.v0 - s.ego_v0) * 2.5, -8.0 - dg) &&
                      close(left_front.x0 + (left_front.v0 - s.ego_v0) * 2.5, 32.0 + dg),
                      c.name + " left-lane pair approach positions");
                check(first.speed.size() == 2 && first.speed[0].t >= 2.5 && first.speed[0].t <= 3.0 &&
                      close(first.speed[1].t - first.speed[0].t, 3.8) &&
                      close(first.x0 + (first.v0 - s.ego_v0) * 0.05 - (4.69 + first.len)/2, 28.0 + dg),
                      c.name + " dense-following lead braking geometry");
            } else if (c.scenario_label == "CI-7") {
                check(!s.scheduled_oracle && first.lc.type == rp_sim::LcSpec::GAP &&
                      close(first.lc.d0, 20) && close(first.lc.vlat, 0.5) &&
                      s.actors[1].is_parked() && s.actors[2].is_parked(), "single cut-in with 20 m gap trigger");
            } else if (c.scenario_label == "BR-02") {
                const auto &flank = s.actors.at(2);
                const double dg = flank.x0 + (flank.v0 - s.ego_v0) * 2.5 - 14.0;
                check(first.speed.size() == 1 && close(first.speed[0].accel, 5) &&
                      close(first.x0 + (first.v0 - s.ego_v0) * 0.75 - (4.69 + first.len)/2,
                            s.ego_v0 + dg), c.name + " lead brake severity and onset geometry");
            } else if (c.scenario_label == "BS-01" || c.scenario_label == "CH-01") {
                const auto &second = s.actors.at(1);
                const bool chain = c.scenario_label == "CH-01";
                check(first.lc.type == rp_sim::LcSpec::TIME && second.lc.type == rp_sim::LcSpec::TIME &&
                      close(first.lc.y_to, 0) && close(second.lc.y_to, 0) &&
                      close(first.y0, chain ? second.y0 : -second.y0) &&
                      close(first.lc.t0 - second.lc.t0, chain ? 2.5 : 0), c.name + " paired cut-in timing");
                const auto &pace = s.actors.at(2);
                const double gap = 20.0 + pace.x0 + (pace.v0 - s.ego_v0) * 2.5 - 95.0;
                const double shift = 2.75 - 1.8;
                check(close(first.x0 + (first.v0 - s.ego_v0) * shift - (4.69 + first.len)/2, gap + 9.0) &&
                      close(second.x0 + (second.v0 - s.ego_v0) * shift - (4.69 + second.len)/2, gap + 37.0),
                      c.name + " both cut-in vehicles retain their event geometry");
            }
        }
        check(scenarios == (suite.first == "v2ch4" ? emergency : traffic), suite.first + " typical scenario IDs");
        const int seeds = suite.first == "v2base" ? 5 : 6;
        const std::set<int> expected_ids = suite.first == "v2base" ? std::set<int>{1,2,3,4,5} :
                                           std::set<int>{1,2,3,70689,54101,23332};
        for (const auto &item : environments)
            check(expected_ids.count(item.second) == 1, "unexpected run id in " + item.first);
        check(environments.size() == scenarios.size() * seeds, suite.first + " typical paired seeds");
    }
}

void check_ch4_kernel() {
    const auto cases = rp_sim::build_ch4_kernel_cases();
    check(cases.size() == (12*6+2*3)*4, "12 six-ID scenarios, two three-ID probes, four methods");
    std::map<std::string, rp_sim::CaseConfig> prior;
    for (const auto &c : rp_sim::build_ch4_cases())
        if (c.method == "full" && c.tier == 1) prior.emplace(c.name, c);
    for (size_t i = 0; i < cases.size(); i += 4) {
        const auto &base = cases[i];
        const auto &variant = cases[i + 1];
        const auto &previous = cases[i + 2];
        const auto &k2 = cases[i + 3];
        check(k2.method == "full_k2" && k2.scenario_label == base.scenario_label &&
              k2.run_id == base.run_id && k2.rp_cfg.seed == base.rp_cfg.seed &&
              k2.rp_cfg.controller_mask == base.rp_cfg.controller_mask &&
              k2.uses_front_rotated_kernel() && k2.uses_conflict_amplitude() &&
              close(k2.lane_half_m, 2.2) && close(k2.rp_cfg.ctl.sigma_min, 3.) &&
              close(k2.rp_cfg.ctl.a_base, 0.) && close(k2.conflict.gain, 1.5) &&
              close(k2.conflict.t_ref, 4.) && close(k2.conflict.d_enter, 1.75),
              base.name + " paired compact kernel defaults");
        check(base.method == "full" && variant.method == "full_rotated" && previous.method == "full_conflict" &&
              previous.scenario_label == base.scenario_label && previous.rp_cfg.seed == base.rp_cfg.seed &&
              base.scenario_label == variant.scenario_label && base.run_id == variant.run_id &&
              base.rp_cfg.seed == variant.rp_cfg.seed && base.rp_cfg.stop_time == variant.rp_cfg.stop_time &&
              base.rp_cfg.controller_mask == variant.rp_cfg.controller_mask, base.name + " paired methods");
        const auto &s = base.scenario;
        const auto &a = s.actors.front();
        if (s.id == "CI") {
            const auto &old = prior.at(base.name);
            const auto &original = old.scenario.actors.front();
            check(base.rp_cfg.stop_time == old.rp_cfg.stop_time && a.x0 == original.x0 &&
                  a.lc.delay == original.lc.delay && a.lc.vlat == original.lc.vlat && a.lc.t_lc == 0,
                  base.name + " preserves the legacy CI baseline");
        }
        if (s.id == "SIDE-01" || s.id == "FOLLOW-01") {
            check(s.actors.size() == 1 && a.v0 == s.ego_v0 && a.speed.empty() &&
                  a.lc.type == rp_sim::LcSpec::NONE, base.name + " constant-speed negative control");
            check(s.id == "SIDE-01" ? a.x0 == s.ego_x0 && a.y0 != s.ego_y0
                                     : a.x0 > s.ego_x0 && a.y0 == s.ego_y0, base.name + " control geometry");
        }
    }

    auto c = prior.at("CH4_CI-7_full_run1");
    const double keep = std::numeric_limits<double>::quiet_NaN();
    rp_sim::apply_ch4_ci_overrides(c, 30.0, -10.0, 4.5, 0.2);
    const auto &s = c.scenario;
    const auto &a = s.actors.front();
    check(close(a.lc.d0, 30) && a.lc.type == rp_sim::LcSpec::GAP &&
          close(a.x0 + (a.v0 - s.ego_v0) * 4, 30) && close(a.lc.delay, 0.2), "modified CI trigger");
    rp_sim::apply_ch4_ci_overrides(c, keep, 0, keep, keep);
    check(a.lc.type == rp_sim::LcSpec::TIME && close(a.lc.t0, 4) && close(a.v0, s.ego_v0) &&
          close(a.x0, 30) && close(a.lc.t_lc, 4.5) && close(a.lc.delay, 0.2), "constant-speed CI");
    rp_sim::ScenarioEngine engine;
    engine.init(s);
    rp_ego_state ego{};
    ego.vx = s.ego_v0;
    for (int k = 0; k <= 260; ++k) {
        const double t = 0.025 * k;
        ego.x = ego.vx * t;
        engine.step(t, ego);
    }
    const auto &runtime = engine.states().front();
    check(close(runtime.T_lc, 4.5) && close(runtime.t_lc0 - runtime.t_trig, 0.2) &&
          runtime.y > 1.5 && runtime.y < 1.8, "configured duration drives the simulated manoeuvre");
    rp_sim::apply_ch4_ci_overrides(c, keep, keep, 0.0, keep);
    check(close(a.lc.duration(a.y0), 7), "zero duration restores legacy mean velocity");
}

void check_supplement() {
    const auto cases = rp_sim::build_typical_ch5_supplement();
    const auto archived = rp_sim::build_ch5_cases();
    check(cases.size() == 72 && cases.size() == archived.size(), "dual-model supplement count");
    for (size_t i = 0; i < cases.size(); ++i) {
        const auto &c = cases[i];
        const auto &old = archived[i];
        const auto &s = c.scenario;
        check(c.name == old.name && c.rp_cfg.seed == old.rp_cfg.seed &&
              c.rp_cfg.stop_time == 20 && s.actors.size() == old.scenario.actors.size(),
              c.name + " paired 20 s supplement");
        if (c.method != "ch3only") continue;
        for (size_t j = 0; j < s.actors.size(); ++j) {
            const auto &a = s.actors[j];
            const auto &before = old.scenario.actors[j];
            check(a.v0 == before.v0 && a.y0 == before.y0 && a.lc.type == before.lc.type &&
                  a.lc.delay == before.lc.delay && a.lc.vlat == before.lc.vlat, c.name + " actor parameters");
            if (a.is_parked()) {
                check(a.x0 == before.x0, c.name + " inactive actor");
            } else {
                const double anchor = a.lc.type == rp_sim::LcSpec::GAP ? before.lc.d0 : before.x0;
                check(close(a.x0 + (a.v0 - s.ego_v0) * 2.5, anchor), c.name + " approach geometry");
            }
        }
        validate_traffic(c, 2.5);
    }
}

void check_ch5_matches_ch3(const std::string &quantiles = "") {
    const auto third = rp_sim::build_v2_cases("v2ch3", quantiles);
    const auto fifth = rp_sim::build_v2_cases("v2ch5", quantiles);
    for (const auto &c : fifth) {
        const auto match = std::find_if(third.begin(), third.end(), [&](const rp_sim::CaseConfig &base) {
            return base.method == "MCTS" && base.scenario_label == c.scenario_label && base.run_id == c.run_id;
        });
        check(match != third.end(), c.name + " has a Chapter 3 counterpart");
        auto cfg = c.rp_cfg;
        cfg.planner_mode = match->rp_cfg.planner_mode;
        cfg.controller_mask = match->rp_cfg.controller_mask;
        check(std::memcmp(&cfg, &match->rp_cfg, sizeof(cfg)) == 0, c.name + " identical Chapter 3 inputs");
        check(c.mu == match->mu && c.scenario.parameter_source == match->scenario.parameter_source,
              c.name + " identical traffic source and friction");
        if (c.method != "ch3only") continue;
        rp_sim::ScenarioEngine a, b;
        a.init(c.scenario); b.init(match->scenario);
        rp_ego_state ego{};
        ego.vx = c.scenario.ego_v0;
        for (double t : {0.0, 2.5, 5.0, 10.0, c.rp_cfg.stop_time}) {
            ego.x = c.scenario.ego_x0 + t * ego.vx;
            a.step(t, ego); b.step(t, ego);
            rp_observation left{}, right{};
            a.fill_observation(t, ego, true, left);
            b.fill_observation(t, ego, true, right);
            check(std::memcmp(&left, &right, sizeof(left)) == 0, c.name + " identical observations and future traffic");
        }
    }
}

void check_ch5_rotated_pairs(std::vector<rp_sim::CaseConfig> cases) {
    const size_t old_count = cases.size();
    rp_sim::append_ch5_rotated_pairs(cases);
    const auto ch3_cases = rp_sim::build_v2_cases("v2ch3");
    const auto &ch3 = ch3_cases.front().rp_cfg;
    const int full = RP_CTRL_TRACKING | RP_CTRL_CBF;
    std::map<std::string, const rp_sim::CaseConfig *> original;
    for (size_t i = 0; i < old_count; ++i) {
        const auto &c = cases[i];
        check(!c.uses_front_rotated_kernel(), c.name + " retains the world-axis kernel");
        if (c.method == "joint") original.emplace(c.scenario_label + std::to_string(c.run_id), &c);
        check(c.method != "joint_cbf" && !(c.rp_cfg.controller_mask & RP_CTRL_RISK_COST),
              c.name + " unique active method without obstacle risk objective");
    }
    check(cases.size() == old_count + original.size() && !original.empty(), "one rotated method per joint case");
    for (size_t i = old_count; i < cases.size(); ++i) {
        const auto &rot = cases[i];
        const auto &c = *original.at(rot.scenario_label + std::to_string(rot.run_id));
        check(rot.uses_front_rotated_kernel() && rot.method == "joint_rotated" &&
              rot.name == "CH5_" + c.scenario_label + "_joint_rotated_run" + std::to_string(c.run_id), c.name + " rotated method");
        for (const auto *cfg : {&c.rp_cfg, &rot.rp_cfg}) {
            check(cfg->planner_mode == RP_PLANNER_MCTS && cfg->controller_mask == full &&
                  cfg->prediction_mode == c.rp_cfg.prediction_mode && cfg->mcts.iterations == ch3.mcts.iterations &&
                  cfg->mcts.legacy_mean_output == ch3.mcts.legacy_mean_output && cfg->prisk.time_tau == ch3.prisk.time_tau &&
                  cfg->mcts.w_lane == ch3.mcts.w_lane && cfg->mcts.w_speed == ch3.mcts.w_speed,
                  c.name + " Chapter 3 planner configuration and full Chapter 4 controller");
        }
        check(rot.rp_cfg.seed == c.rp_cfg.seed && rot.rp_cfg.stop_time == c.rp_cfg.stop_time &&
              rot.rp_cfg.ctl.a_base == c.rp_cfg.ctl.a_base && rot.rp_cfg.ctl.sigma_min == c.rp_cfg.ctl.sigma_min &&
              rot.scenario.actors.size() == c.scenario.actors.size(), c.name + " paired seed and conditions");
        rp_sim::ScenarioEngine left, right;
        left.init(c.scenario); right.init(rot.scenario);
        rp_ego_state ego{};
        ego.vx = c.scenario.ego_v0;
        for (double t : {0.0, 2.5, 5.0}) {
            ego.x = c.scenario.ego_x0 + t * ego.vx;
            left.step(t, ego); right.step(t, ego);
            for (size_t j = 0; j < left.states().size(); ++j) {
                const auto &a = left.states()[j], &b = right.states()[j];
                check(a.x == b.x && a.y == b.y && a.v == b.v && a.vy == b.vy && a.t_trig == b.t_trig,
                      c.name + " identical traffic replay under nominal ego");
            }
        }
    }
}
}
int main(int argc,char **argv) {
    if(argc>2) return 2;
    try {
        if (argc == 1) {
            check_typical_scenarios();
            check_ch4_kernel();
            check_supplement();
            check_ch5_matches_ch3();
            check_ch5_rotated_pairs(rp_sim::build_v2_cases("v2ch5"));
            check_ch5_rotated_pairs(rp_sim::build_ch5_cases());
            check_ch5_rotated_pairs(rp_sim::build_typical_ch5_supplement());
            std::puts("Verified 336 engineering cases and 72 dual-model supplement cases, including traffic geometry and triggers.");
            return 0;
        }
        const std::map<std::string,int> expected={{"v2ch3",240},{"v2ch4",264},{"v2ch5",126},{"v2base",140}};
        int checked=0;
        for (const auto &item:expected) {
            const auto cases=rp_sim::build_v2_cases(item.first,argv[1]);
            check(static_cast<int>(cases.size())==item.second,"suite count "+item.first);
            if (item.first == "v2ch5") {
                check_ch5_rotated_pairs(cases);
                check_ch5_matches_ch3(argv[1]);
            }
            std::set<std::string> names;
            std::set<std::pair<std::string,int>> environments;
            for(const auto &c:cases) {
                check(names.insert(c.name).second,"duplicate "+c.name);
                if(environments.emplace(c.scenario_label,c.run_id).second) { validate_traffic(c); ++checked; }
            }
        }
        std::printf("Verified 770 case registrations, %d chapter/template/seed traffic replays at 20 Hz\n",checked);
    } catch(const std::exception &e) {std::fprintf(stderr,"%s\n",e.what());return 1;}
    return 0;
}
