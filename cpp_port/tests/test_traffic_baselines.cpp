#include "traffic_baselines.hpp"

#include <cmath>
#include <cstdio>

int main() {
    rp_config cfg{};
    rp_default_config(&cfg);
    rp_core::ReferenceLine road;
    road.init(cfg.ref);
    rp_observation obs{};
    obs.ego.x = 70;
    obs.ego.vx = cfg.v_des;
    std::vector<rp_polyline> predictions(5);
    int target = 0, candidates = 0;
    bool changing = false;
    rp_plan_output path{};
    auto run = [&]() {
        return rp_core::plan_traffic_baseline(cfg,road,obs,predictions,target,changing,path,candidates);
    };
    auto add_vehicle = [&](int slot,double x,double y,double speed) {
        auto &vehicle=obs.agents[slot];
        vehicle.valid=1;
        vehicle.x=x;
        vehicle.y=y;
        vehicle.vx=speed;
        vehicle.length=cfg.veh.length;
        vehicle.width=cfg.veh.width;
        auto &pred=predictions[slot];
        pred.n=cfg.plan.N;
        for (int k=0; k<pred.n; ++k) {
            pred.x[k]=x+speed*k*cfg.plan.dt;
            pred.y[k]=y;
        }
    };
    for (auto mode : {RP_PLANNER_FRENET,RP_PLANNER_IDM_MOBIL}) {
        cfg.planner_mode=mode;
        if (!run() || path.n!=cfg.plan.N || std::abs(path.plan[path.n-1].y)>1e-6 ||
            std::abs(path.plan[path.n-1].x-obs.ego.x-cfg.v_des*cfg.plan.T)>1e-5) {
            std::fprintf(stderr,"free-road constant-speed reference failed in mode %d\n",mode);
            return 1;
        }
    }
    // Target-lane followers would have to brake hard. Check both MOBIL safety tests
    // and the IDM response to a slow leader. Put one follower in obstacle slot five.
    add_vehicle(0,obs.ego.x+11,0,6);
    add_vehicle(1,obs.ego.x-6, cfg.lane_width,cfg.v_des+4);
    add_vehicle(4,obs.ego.x-6,-cfg.lane_width,cfg.v_des+4);
    if (!run() || changing || path.plan[path.n-1].v>=obs.ego.vx-2) {
        std::fprintf(stderr,"MOBIL safety or IDM deceleration failed\n");
        return 1;
    }
    obs.agents[4].valid=0;  // Right lane is now free.
    if (!run() || !changing || target!=-1) {
        std::fprintf(stderr,"MOBIL incentive failed to select a safe adjacent lane\n");
        return 1;
    }
    cfg.planner_mode=RP_PLANNER_FRENET;
    add_vehicle(4,obs.ego.x,0,obs.ego.vx);
    if (run()) {
        std::fprintf(stderr,"Frenet candidate overlapped obstacle slot five\n");
        return 1;
    }
    return 0;
}
