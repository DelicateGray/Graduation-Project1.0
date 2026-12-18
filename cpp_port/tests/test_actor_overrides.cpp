#include "scenarios/scenario_engine.hpp"
#include "vehicle_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace rp_sim;
void require(bool result, const char *message) {
    if (!result) throw std::runtime_error(message);
}
bool near(double x, double y, double tol=1e-8) { return std::abs(x-y) < tol; }
CaseConfig selected(const std::vector<CaseConfig> &cases, const std::string &scene,
                    const std::string &method, int run) {
    for (const auto &c : cases)
        if (c.scenario_label == scene && c.method == method && c.run_id == run) return c;
    throw std::runtime_error("missing test case: " + scene + "/" + method);
}
void rejected(CaseConfig &c, const std::vector<std::string> &items) {
    try { apply_actor_overrides(c,items); }
    catch (const std::invalid_argument &) { return; }
    throw std::runtime_error("unexpected acceptance: "+items.front());
}
void advance(ScenarioEngine &engine, const ScenarioSpec &spec, int count) {
    for (int k=0; k<=count; ++k) {
        const double t=.025*k;
        rp_ego_state ego{};
        ego.x=spec.ego_x0+t*spec.ego_v0;
        ego.y=spec.ego_y0;
        ego.vx=spec.ego_v0;
        engine.step(t,ego);
    }
}
void dual_cut_in() {
    const auto bs = selected(build_v2_cases("v2ch4"),"BS-01","full",2);
    auto c=bs;
    apply_actor_overrides(c,{});
    require(c.scenario.actors[0].lc.t0==bs.scenario.actors[0].lc.t0 &&
            c.scenario.actors[1].x0==bs.scenario.actors[1].x0,"seeded defaults changed");
    apply_actor_overrides(c,{"1.trigger=time","1.t0_s=0.4","1.tlc_s=1","1.delay_s=0.2",
                             "1.dv_kmh=7.2","1.x0_m=35","2.trigger=gap","2.x0_m=-30",
                             "2.d0_m=-20","2.dv_kmh=-18","2.tlc_s=1.5","2.delay_s=0.3"});
    require(c.rp_cfg.seed==bs.rp_cfg.seed && c.scenario.scheduled_oracle==bs.scenario.scheduled_oracle &&
            c.scenario.actors[2].x0==bs.scenario.actors[2].x0 && c.scenario.actors[3].v0==bs.scenario.actors[3].v0,
            "background or seed changed");
    require(near(c.scenario.actors[0].v0,c.scenario.ego_v0-2.) &&
            near(c.scenario.actors[1].v0,c.scenario.ego_v0+5.),"relative speed sign");
    ScenarioEngine eng;
    eng.init(c.scenario,c.rp_cfg.veh.length);
    advance(eng,c.scenario,180);
    const auto &left=eng.states()[0], &right=eng.states()[1];
    require(left.trig && near(left.t_trig,.4,.01) && near(left.t_lc0,left.t_trig+.2) &&
            near(left.T_lc,1.) && near(left.y,0.),"left independent time maneuver");
    require(right.trig && near(right.t_trig,2.,.01) && near(right.t_lc0,right.t_trig+.3) &&
            near(right.T_lc,1.5) && near(right.y,0.),"rear-right signed gap maneuver");
    rejected(c,{"3.x0_m=3"});
    rejected(c,{"2.trigger=ttc","2.ttc0_s=2"});
    rejected(c,{"1.dv_kmh=1000"});
    rejected(c,{"1.v0_kmh=45","1.dv_kmh=5"});
    rejected(c,{"1.tlc_s=1","1.tlc_s=2"});
    rejected(c,{"1.delay_s=nan"});
    rejected(c,{"1.x0_m=101","2.tlc_s=-1"});
    require(c.scenario.actors[0].x0==35.,"invalid second actor partially changed first actor");
}
void mixed_traffic() {
    const auto cases = build_typical_ch5_supplement();
    for (int run=1; run<=3; ++run) {
        const auto c=selected(cases,"S5-mixed","joint",run);
        const auto &s=c.scenario;
        ScenarioEngine eng;
        eng.init(s,c.rp_cfg.veh.length);
        for (int k=0; k<=800; ++k) {
            const double t=.025*k;
            rp_ego_state ego{};
            ego.x=s.ego_x0+t*s.ego_v0;
            ego.vx=s.ego_v0;
            eng.step(t,ego);
            auto box=[&](size_t i) {
                const auto &a=eng.states()[i];
                return rp_geometry::VehicleBox(a.x,a.y,a.yaw(),s.actors[i].len,s.actors[i].width);
            };
            for (size_t i=0; i<s.actors.size(); ++i)
                for (size_t j=0; j<i; ++j)
                    require(!rp_geometry::overlap(box(i),box(j)),"S5 background vehicles overlap");
        }
        const auto &lead=eng.states()[0], &merge=eng.states()[1];
        require(merge.trig && near(merge.T_lc,7.) && near(merge.y,0.) &&
                near(merge.v,lead.v) && near(lead.v,40./3.6) &&
                lead.x-merge.x-.5*(s.actors[0].len+s.actors[1].len)>2.,
                "S5 must complete the seeded merge behind the original lead");
    }
}
void chapter_five() {
    const auto cases=build_v2_cases("v2ch5");
    for (const char *family : {"CI-01","CO-01","LC-01","DN-01","BS-01","CH-01"}) {
        auto c=selected(cases,family,"joint",2);
        const auto seed=c.rp_cfg.seed;
        const size_t n=c.scenario.actors.size();
        apply_actor_overrides(c,{std::to_string(n)+".dv_kmh=-7.2","1.length_m=4.8","1.width_m=1.9"});
        require(c.rp_cfg.seed==seed && near(c.scenario.actors[n-1].v0,c.scenario.ego_v0+2) &&
                near(c.scenario.actors.front().len,4.8),"chapter 5 active slots including fifth");
    }
    auto c=selected(build_typical_ch5_supplement(),"S5-mixed","joint",1);
    apply_actor_overrides(c,{"1.v0_kmh=28.8","1.events=0.5:18:2,1.5:36:4",
                             "2.trigger=ttc","2.ttc0_s=2.5","2.x0_m=20","2.dv_kmh=18",
                             "2.t_min_s=0","2.y0_m=3","2.y_to_m=-0.5","2.vlat_mps=1","2.tlc_s=0"});
    require(near(c.scenario.actors[1].lc.duration(c.scenario.actors[1].y0),3.5),
            "zero explicit duration must retain mean lateral speed");
    ScenarioEngine eng;
    eng.init(c.scenario,c.rp_cfg.veh.length);
    advance(eng,c.scenario,120);
    require(near(eng.states()[0].v,10.,.01) && eng.states()[1].trig &&
            near(eng.states()[1].t_trig,.522,.015),"actual speed events and front TTC net-gap trigger");
    rejected(c,{"1.events=2:18:2,1:30:3"});
    rejected(c,{"1.events=2:18:2,"});
    rejected(c,{"1.events=2:18:-2"});
    apply_actor_overrides(c,{"1.events=none","2.trigger=none"});
    require(c.scenario.actors[0].speed.empty() && c.scenario.actors[1].lc.type==LcSpec::NONE,
            "clear optional traffic events");
    auto ci=selected(build_ch5_cases(),"CI-7","joint",1);
    rejected(ci,{"2.x0_m=11"});
}
} // namespace

int main() {
    try { dual_cut_in(); chapter_five(); mixed_traffic(); }
    catch(const std::exception &e) { std::fprintf(stderr,"Actor parameters: %s\n",e.what()); return 1; }
    std::puts("Actor scenario override tests passed.");
    return 0;
}
