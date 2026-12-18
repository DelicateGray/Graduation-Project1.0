/* 临时诊断：复现 CH5_S1-dense_joint 在 t=8.5 的“无故左变道”，并逐项关闭奖励项定位来源。
 * 不修改算法；只调用冻结接口。 */
#include "risk_planner_api.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace {

struct Frame {
    double t;
    double ex, ey, evx, eyaw;
    double a1x, a1y, a1v;
    double a2x, a2y, a2v;
    double a3x, a3y, a3v;
};

/* 从 CH5_S1-dense_joint_run1 的 25 ms 轨迹中抽取的 6 帧（t = 6.0 … 8.5 s）。 */
const Frame kFrames[] = {
    {6.0, 96.3018, -1.67100, 15.88970, 0.1168, 71.667, 0.000, 6.944, 62.000, 3.500, 8.333, 121.667, -3.500, 11.111},
    {6.5, 104.2213, -0.86740, 15.94990, 0.0860, 75.139, 0.000, 6.944, 66.167, 3.500, 8.333, 127.222, -3.500, 11.111},
    {7.0, 112.1914, -0.34520, 15.99890, 0.0489, 78.611, 0.000, 6.944, 70.333, 3.500, 8.333, 132.778, -3.500, 11.111},
    {7.5, 120.1965, -0.08010, 16.03830, 0.0213, 82.083, 0.000, 6.944, 74.500, 3.500, 8.333, 138.333, -3.500, 11.111},
    {8.0, 128.2232, 0.01840, 16.07010, 0.0059, 85.556, 0.000, 6.944, 78.667, 3.500, 8.333, 143.889, -3.500, 11.111},
    {8.5, 136.2647, 0.03520, 16.09510, -0.0004, 89.028, 0.000, 6.944, 82.833, 3.500, 8.333, 149.444, -3.500, 11.111},
};

rp_observation make_obs(const Frame &f) {
    rp_observation obs;
    std::memset(&obs, 0, sizeof(obs));
    obs.t = f.t;
    obs.ego.x = f.ex;
    obs.ego.y = f.ey;
    obs.ego.yaw = f.eyaw;
    obs.ego.vx = f.evx;
    const double ax[3] = {f.a1x, f.a2x, f.a3x};
    const double ay[3] = {f.a1y, f.a2y, f.a3y};
    const double av[3] = {f.a1v, f.a2v, f.a3v};
    for (int i = 0; i < 3; ++i) {
        obs.agents[i].valid = 1;
        obs.agents[i].x = ax[i];
        obs.agents[i].y = ay[i];
        obs.agents[i].yaw = 0.0;
        obs.agents[i].vx = av[i];
        obs.agents[i].vy = 0.0;
        obs.agents[i].length = 5.0;
        obs.agents[i].width = 1.9;
        obs.pred[i].valid = 1;
        obs.pred[i].n = 61;
        obs.pred[i].dt = 0.05;
        for (int j = 0; j < 61; ++j) {
            obs.pred[i].x[j] = ax[i] + av[i] * 0.05 * (j + 1);
            obs.pred[i].y[j] = ay[i];
        }
    }
    return obs;
}

struct Variant {
    const char *name;
    int use_lane;
    int use_comfort;
    int use_risk;
    unsigned seed;
    double w_lane;
    double comfort_lat;
    int iterations;
    double plan_T;
};

void run(const Variant &v) {
    rp_config cfg;
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_MCTS;
    cfg.controller_mask = RP_CTRL_TRACKING;
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.stop_time = 15.0;
    cfg.seed = v.seed;
    cfg.mcts.use_lane = v.use_lane;
    cfg.mcts.use_comfort = v.use_comfort;
    cfg.mcts.use_risk = v.use_risk;
    cfg.mcts.w_lane = v.w_lane;
    cfg.mcts.comfort[2] = v.comfort_lat;
    cfg.mcts.iterations = v.iterations;
    cfg.plan.T = v.plan_T;

    rp_planner *p = nullptr;
    if (rp_create(&cfg, &p) != RP_OK) {
        std::printf("%-22s create failed\n", v.name);
        return;
    }
    rp_plan_output plan{};
    for (const Frame &f : kFrames) {
        rp_observation obs = make_obs(f);
        plan = rp_plan_output{};
        const rp_status st = rp_step(p, &obs, &plan, nullptr, nullptr);
        if (st != RP_OK) {
            std::printf("%-22s step t=%.1f status=%d\n", v.name, f.t, (int)st);
            break;
        }
        if (f.t >= 7.9) {
            std::printf("%-22s t=%.1f a0=%2d y_end=%+.2f actions=", v.name, f.t,
                        plan.n_actions > 0 ? plan.actions[0] : -1, plan.plan[plan.n - 1].y);
            for (int k = 0; k < plan.n_actions; ++k) std::printf("%d", plan.actions[k]);
            std::printf("\n");
        }
    }
    rp_destroy(p);
}

} // namespace

int main() {
    const Variant vs[] = {
        {"base_T3", 1, 1, 1, 1, 0.5, -100.0, 150, 3.0},
        {"all_off_T3", 0, 0, 0, 1, 0.5, -100.0, 150, 3.0},
        {"H1_T0.5", 1, 1, 1, 1, 0.5, -100.0, 150, 0.5},
        {"H2_T1.0", 1, 1, 1, 1, 0.5, -100.0, 150, 1.0},
        {"H1_lane50", 1, 1, 1, 1, 50.0, -100.0, 150, 0.5},
        {"H1_no_comfort", 1, 0, 1, 1, 0.5, -100.0, 150, 0.5},
        {"w_lane5_T3", 1, 1, 1, 1, 5.0, -100.0, 150, 3.0},
        {"comfort1000_T3", 1, 1, 1, 1, 0.5, -1000.0, 150, 3.0},
        {"comfort_pos_T3", 1, 1, 1, 1, 0.5, 1000.0, 150, 3.0},
    };
    for (const auto &v : vs) run(v);
    return 0;
}
