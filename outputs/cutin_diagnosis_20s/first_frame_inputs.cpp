#include "scenarios/scenario_engine.hpp"

#include <algorithm>
#include <cstdio>
#include <string>

int main(int argc, char **argv) {
    if (argc != 4) return 2;
    const std::string suite = argv[1];
    const std::string name = argv[2];
    const std::string condition = argv[3];
    auto cases = suite == "ch5" ? rp_sim::build_typical_ch5_supplement()
                                : rp_sim::build_v2_cases(suite, "", true);
    auto found = std::find_if(cases.begin(), cases.end(), [&](const rp_sim::CaseConfig &c) {
        return c.name == name;
    });
    if (found == cases.end()) return 15;
    auto c = *found;
    if (condition == "no_risk") c.rp_cfg.mcts.use_risk = 0;
    for (size_t i = 0; i < c.scenario.actors.size(); ++i) {
        auto &a = c.scenario.actors[i];
        if (condition == "no_event") a.lc = {};
        const auto slot = std::to_string(i + 1);
        const bool keep_other = condition.compare(0, 4, "only") == 0 && condition != "only" + slot;
        if (condition == "drop" + slot || keep_other) {
            a.x0 = -300;
            a.y0 = -15;
            a.v0 = 0;
            a.lc = {};
            a.speed.clear();
        }
    }

    rp_sim::ScenarioEngine engine;
    engine.init(c.scenario);
    rp_ego_state ego{c.scenario.ego_x0, c.scenario.ego_y0, 0, c.scenario.ego_v0, 0, 0};
    rp_observation observation{};
    engine.step(0, ego);
    engine.fill_observation(0, ego, c.rp_cfg.prediction_mode == RP_PRED_EXTERNAL, observation);
    rp_planner *planner = nullptr;
    if (rp_create(&c.rp_cfg, &planner) != RP_OK) return 3;
    rp_plan_output plan{};
    rp_ctrl_output control{};
    rp_diag diagnostic{};
    const auto status = rp_step(planner, &observation, &plan, &control, &diagnostic);
    std::printf("CHOSEN,%s,%s,%d,%d", c.name.c_str(), condition.c_str(), status, plan.n_actions);
    for (int i = 0; i < plan.n_actions; ++i) std::printf(",%d", plan.actions[i]);
    std::puts("");
    rp_destroy(planner);
    return 0;
}
