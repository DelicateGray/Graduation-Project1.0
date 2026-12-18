// Open-loop replay only. No vehicle model or live CarSim run.
#include "mgs_pipe.hpp"
#include "scenarios/scenario_engine.hpp"
#include "conflict_amplitude.hpp"
#include "kernel_orientation.hpp"
#include <memory>

int main(int argc, char** argv) {
    if (argc != 3 || !mgs::pipe_enabled()) return 1;
    std::string dir(argv[1]);
    std::ifstream src(dir + "/state.txt");
    auto cases=rp_sim::build_ch5_kernel_cases();
    auto it=std::find_if(cases.begin(),cases.end(),[&](const rp_sim::CaseConfig& z){return z.name==argv[2];});
    if (!src || it==cases.end() || it->method!="joint_k2") return 2;
    auto c=*it;
    c.rp_cfg.prediction_mode=RP_PRED_EXTERNAL;
    c.scenario.scheduled_oracle=false;
    c.conflict.cutin_radius_m=2.8;
    rp_planner *planner=nullptr;
    if (rp_create(&c.rp_cfg,&planner)!=RP_OK || !planner) return 3;
    std::unique_ptr<rp_planner,decltype(&rp_destroy)> guard(planner,rp_destroy);
    if (rp_core::configure_front_rotated_kernel(planner)!=RP_OK ||
        rp_core::configure_lane_half(planner,c.lane_half_m)!=RP_OK ||
        rp_core::configure_conflict_amplitude(planner,c.conflict)!=RP_OK) return 4;
    mgs::Pipe pipe;
    if (!pipe.open(dir)) return 5;
    using Clock=mgs::Pipe::Clock;
    int k=0;
    double t;
    while (src >> t) {
        rp_observation o{};
        o.t=t;
        auto& e=o.ego;
        src >> e.x >> e.y >> e.yaw >> e.vx >> e.vy >> e.r;
        for (int i=0; i<5; ++i) {
            auto& a=o.agents[i];
            src >> a.valid >> a.x >> a.y >> a.yaw >> a.vx >> a.vy >> a.length >> a.width;
        }
        if (!src || std::abs(t-k*.025)>1e-9) return 6;
        const auto begin=Clock::now();
        if (k%2==0 && !pipe.exchange(o)) return 7;
        rp_diag diag{};
        rp_plan_output plan{};
        rp_ctrl_output ctrl{};
        const auto step=Clock::now();
        const auto status=rp_step(planner,&o,&plan,&ctrl,&diag);
        if (!pipe.record(k,o,diag,status,begin,begin,step,Clock::now(),planner)) return 8;
        ++k;
    }
    return k>0 && src.eof() && pipe.close() ? 0 : 9;
}
