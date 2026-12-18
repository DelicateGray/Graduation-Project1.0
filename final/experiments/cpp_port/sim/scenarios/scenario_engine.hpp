#pragma once

#include "risk_planner_api.h"
#include "../../src/conflict_amplitude.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace rp_sim {

struct LcSpec {
    enum Type { NONE = 0, TIME = 1, GAP = 2, TTC = 3 };
    Type type = NONE;
    double t0 = 0.0;
    double d0 = 0.0;
    double ttc0 = 0.0;
    double t_min = 0.0;
    double y_to = 0.0;
    double vlat = 0.5;
    double delay = 0.0;
    double t_lc = 0.0;  /* explicit manoeuvre duration; zero uses mean vlat */

    double duration(double y_from) const {
        if (t_lc > 0.0) return t_lc;
        return std::max(std::fabs(y_to - y_from) / std::max(vlat, 1e-6), 0.5);
    }
};

struct SpeedEvent {
    double t = 0.0;
    double v_target = 0.0;
    double accel = 0.0;
};

struct ActorSpec {
    double x0 = 0.0;
    double y0 = 0.0;
    double v0 = 0.0;
    double len = 4.69;
    double width = 1.85;
    LcSpec lc{};
    std::vector<SpeedEvent> speed;
    bool is_parked() const { return (v0 == 0.0 && y0 < -10.0); }
};

struct ActorRuntime {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double v = 0.0;
    double vy = 0.0;
    bool trig = false;
    double t_trig = -1.0;
    double t_lc0 = 1e30;
    double y_from = 0.0;
    double T_lc = 1.0;
    double dy = 0.0;
    double sgn0 = 1.0;

    double yaw() const { return std::atan2(vy, (v > 0.1 ? v : 0.1)); }
};

struct ScenarioSpec {
    std::string id;
    double ego_x0 = 0.0;
    double ego_y0 = 0.0;
    double ego_v0 = 60.0 / 3.6;
    std::vector<ActorSpec> actors;
    bool scheduled_oracle = false; /* v2 time-programmed traffic is known in Ch3/Ch4 */
    std::string parameter_source = "chapter4-compatible legacy engineering grid";
};

struct CaseConfig {
    std::string name;       /* e.g. CH4_CI-7_full_run1 */
    std::string chapter;    /* CH3 / CH4 / SMOKE */
    std::string scenario_label;
    std::string method;
    int run_id = 1;
    int tier = 1;
    double mu = 0.85;
    rp_config rp_cfg{};
    ScenarioSpec scenario{};
    rp_core::ConflictAmplitudeOptions conflict{};
    enum class Kernel { WorldGaussian, FrontGaussian, FrontCompact };
    Kernel kernel = Kernel::WorldGaussian;
    double lane_half_m = 0.0;
    bool uses_k2() const { return kernel == Kernel::FrontCompact; }
    bool uses_predictive_barrier() const {
        return method == "full_preview" || method == "joint_preview" || method == "ch4only_preview";
    }
    bool uses_conflict_amplitude() const { return method == "full_conflict" || uses_k2(); }
    bool uses_front_rotated_kernel() const {
        return kernel != Kernel::WorldGaussian;
    }
};

/* 对齐 exp_scenario_lib.m 的参数化场景生成 */
ScenarioSpec make_scenario_s1(const std::string &density, int run_id);
ScenarioSpec make_scenario_s2(double thw, int run_id);
ScenarioSpec make_scenario_s3(double rear_dv_kmh, bool has_rear, int run_id);
ScenarioSpec make_scenario_s4(double ttc0, int run_id);
ScenarioSpec make_scenario_ci(double d0, double dv_kmh, double vlat, int run_id);
ScenarioSpec make_scenario_s5(double d0, double dv_kmh, double vlat, int run_id);

/* 生成完整工况表：CH3 (126 个参数化算例)、CH4 (372 个参数化算例)、
 * CH5 联合实验 (48 个算例)、冒烟集 (7 个核心算例) */
std::vector<CaseConfig> build_ch3_cases();
std::vector<CaseConfig> build_ch4_cases();
std::vector<CaseConfig> build_ch4_kernel_cases();
/* NaN preserves the case value; dv = (ego speed - cut-in speed) in km/h. */
void apply_ch4_ci_overrides(CaseConfig &c, double d0_m, double dv_kmh, double t_lc_s, double delay_s);
/* Apply one-based SLOT.FIELD=VALUE edits to this seeded case, atomically.
 * In Chapter 4 BS, slots 1 and 2 are the two cut-in actors. All active Chapter 5
 * slots can be edited. x0_m and d0_m are signed centre distances. */
void apply_actor_overrides(CaseConfig &c, const std::vector<std::string> &items);
std::vector<CaseConfig> build_ch5_cases();
std::vector<CaseConfig> build_ch5_kernel_cases();
std::vector<CaseConfig> build_typical_ch5_supplement();
void append_ch5_rotated_pairs(std::vector<CaseConfig> &cases);
void append_ch5_k2_pairs(std::vector<CaseConfig> &cases);
std::vector<CaseConfig> build_smoke_cases();
std::vector<CaseConfig> build_v2_cases(const std::string &suite, const std::string &quantile_csv = "",
                                       bool force_engineering_typical = false);
void write_v2_scenario_manifest(const std::string &path, const std::vector<CaseConfig> &cases,
                                bool include_ci_parameters = false, bool include_actor_durations = false,
                                bool include_mcts_settings = false, bool include_kernel_settings = false);

/* 参数化场景运行期引擎：支持幂等推进与 oracle 预测 */
class ScenarioEngine {
public:
    void init(const ScenarioSpec &spec, double ego_len = 4.69);
    void reset();

    /* 更新自车轨迹参考点并推进所有周车到时刻 t */
    void step(double t, const rp_ego_state &ego);

    /* 将当前 t 时刻所有周车位置及（若需要）oracle 未来 61 点填入 obs */
    void fill_observation(double t, const rp_ego_state &ego, bool with_oracle, rp_observation &obs);

    const std::vector<ActorRuntime> &states() const { return rt_; }
    double first_trigger_time() const {
        double earliest = -1.0;
        for (double t : trig_log_) {
            if (t >= 0.0 && (earliest < 0.0 || t < earliest)) earliest = t;
        }
        return earliest;
    }

private:
    ActorRuntime integrate_dyn(ActorRuntime st, const ActorSpec &sp,
                               double t0, double t1, bool allow_trigger) const;

    ScenarioSpec spec_{};
    double ego_len_ = 4.69;
    std::vector<ActorRuntime> rt_;
    double trig_log_[8]{-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
    double last_ego_t_ = 0.0;
    double last_ego_x_ = 0.0;
    double last_ego_vx_ = 0.0;
};

} // namespace rp_sim
