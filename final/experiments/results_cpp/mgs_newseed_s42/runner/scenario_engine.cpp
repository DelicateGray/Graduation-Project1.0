#include "scenario_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>

namespace rp_sim {

namespace {
constexpr double kKmh = 1.0 / 3.6;
constexpr double kObsLen[3] = {5.27, 5.09, 4.69};
constexpr double kObsWid[3] = {1.95, 1.88, 1.90};

ActorSpec make_parked(int slot_idx) {
    ActorSpec a;
    a.x0 = -300.0;
    a.y0 = -15.0;
    a.v0 = 0.0;
    a.len = kObsLen[slot_idx % 3];
    a.width = kObsWid[slot_idx % 3];
    return a;
}

double sample_delay(int run_id, const std::string &id) {
    const unsigned int seed = static_cast<unsigned int>(7919 * run_id + static_cast<int>(id.size()));
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    return 0.3 * u01(rng);
}

unsigned int make_case_seed(const std::string &chapter, const std::string &scen_name, int run_id) {
    int chap_num = 4;
    if (chapter.size() >= 3 && chapter[2] >= '0' && chapter[2] <= '9') {
        chap_num = chapter[2] - '0';
    }
    int sum_ch = 0;
    for (unsigned char c : scen_name) sum_ch += static_cast<int>(c);
    long long s = 1000LL * chap_num + 10LL * sum_ch + run_id;
    return static_cast<unsigned int>(s % 2147483647LL);
}

CaseConfig make_case_entry(const std::string &chapter,
                           const std::string &scen_label,
                           const std::string &method,
                           int run_id,
                           int tier,
                           const rp_config &rp_cfg,
                           const ScenarioSpec &scn,
                           double mu) {
    CaseConfig c;
    c.chapter = chapter;
    c.scenario_label = scen_label;
    c.method = method;
    c.run_id = run_id;
    c.tier = tier;
    c.mu = mu;
    c.rp_cfg = rp_cfg;
    c.rp_cfg.seed = make_case_seed(chapter, scen_label, run_id);
    c.scenario = scn;
    c.name = chapter + "_" + scen_label + "_" + method + "_run" + std::to_string(run_id);
    return c;
}

} // namespace

ScenarioSpec make_scenario_s1(const std::string &density, int run_id) {
    (void)run_id;
    ScenarioSpec s;
    s.id = "S1";
    s.actors.resize(3);
    if (density == "dense") {
        s.actors[0] = {30.0, 0.0, 25.0 * kKmh, kObsLen[0], kObsWid[0], {}, {}};
        s.actors[1] = {12.0, 3.5, 30.0 * kKmh, kObsLen[1], kObsWid[1], {}, {}};
        s.actors[2] = {55.0, -3.5, 40.0 * kKmh, kObsLen[2], kObsWid[2], {}, {}};
    } else {
        s.actors[0] = {35.0, 0.0, 30.0 * kKmh, kObsLen[0], kObsWid[0], {}, {}};
        s.actors[1] = {20.0, 3.5, 35.0 * kKmh, kObsLen[1], kObsWid[1], {}, {}};
        s.actors[2] = {90.0, -3.5, 55.0 * kKmh, kObsLen[2], kObsWid[2], {}, {}};
    }
    return s;
}

ScenarioSpec make_scenario_s2(double thw, int run_id) {
    (void)run_id;
    ScenarioSpec s;
    s.id = "S2";
    const double vl = 45.0 * kKmh;
    const double gap = thw * s.ego_v0 + 0.5 * (4.69 + kObsLen[0]);
    s.actors.resize(3);
    s.actors[0] = {gap, 0.0, vl, kObsLen[0], kObsWid[0], {}, {}};
    s.actors[1] = {2.0, 3.5, vl, kObsLen[1], kObsWid[1], {}, {}};
    s.actors[2] = {-8.0, -3.5, vl, kObsLen[2], kObsWid[2], {}, {}};
    return s;
}

ScenarioSpec make_scenario_s3(double rear_dv_kmh, bool has_rear, int run_id) {
    (void)run_id;
    ScenarioSpec s;
    s.id = "S3";
    const double vd = s.ego_v0;
    s.actors.resize(3);
    s.actors[0] = {45.0, 0.0, 35.0 * kKmh, kObsLen[0], kObsWid[0], {}, {}};
    if (has_rear) {
        s.actors[1] = {-30.0, 3.5, vd + rear_dv_kmh * kKmh, kObsLen[1], kObsWid[1], {}, {}};
    } else {
        s.actors[1] = make_parked(1);
    }
    s.actors[2] = {25.0, -3.5, 38.0 * kKmh, kObsLen[2], kObsWid[2], {}, {}};
    return s;
}

ScenarioSpec make_scenario_s4(double ttc0, int run_id) {
    ScenarioSpec s;
    s.id = "S4";
    const double vd = s.ego_v0;
    s.actors.resize(3);
    LcSpec lc;
    lc.type = LcSpec::TTC;
    lc.ttc0 = ttc0;
    lc.t_min = 2.0;
    lc.y_to = 0.0;
    lc.vlat = 0.8;
    lc.delay = sample_delay(run_id, s.id);
    s.actors[0] = {60.0, -3.5, vd - 15.0 * kKmh, kObsLen[0], kObsWid[0], lc, {}};
    s.actors[1] = {-15.0, 3.5, vd, kObsLen[1], kObsWid[1], {}, {}};
    s.actors[2] = make_parked(2);
    return s;
}

ScenarioSpec make_scenario_ci(double d0, double dv_kmh, double vlat, int run_id) {
    ScenarioSpec s;
    s.id = "CI";
    const double vd = s.ego_v0;
    const double dv = dv_kmh * kKmh;
    const double vc = vd - dv;
    LcSpec lc;
    lc.t_min = 2.0;
    lc.y_to = 0.0;
    lc.vlat = vlat;
    lc.delay = sample_delay(run_id, s.id);
    double x0 = d0;
    if (std::fabs(dv_kmh) < 1e-6) {
        lc.type = LcSpec::TIME;
        lc.t0 = 4.0;
    } else {
        lc.type = LcSpec::GAP;
        lc.d0 = d0;
        x0 = d0 + dv * 4.0;
    }
    s.actors.resize(3);
    s.actors[0] = {x0, 3.5, vc, kObsLen[0], kObsWid[0], lc, {}};
    s.actors[1] = make_parked(1);
    s.actors[2] = make_parked(2);
    return s;
}

ScenarioSpec make_scenario_s5(double d0, double dv_kmh, double vlat, int run_id) {
    /* 第五章混合场景：同车道慢车（要求长时域换道）+ 左车道切入（要求短时域避险）
     * + 右车道并行慢车（压缩可逃逸空间），三个障碍覆盖“规划能力 × 避险能力”两个维度。 */
    ScenarioSpec s;
    s.id = "S5";
    const double vd = s.ego_v0;
    const double dv = dv_kmh * kKmh;
    s.actors.resize(3);
    s.actors[0] = {55.0, 0.0, 40.0 * kKmh, kObsLen[0], kObsWid[0], {}, {}};
    LcSpec lc;
    lc.type = LcSpec::GAP;
    lc.t_min = 2.0;
    lc.y_to = 0.0;
    lc.vlat = vlat;
    lc.d0 = d0;
    lc.delay = sample_delay(run_id, s.id);
    // The merging actor yields to the slower car in the destination lane.
    // Keep the original gap trigger and seeded lateral timing. The speed
    // event is scheduled independently of the ego controller and its plan.
    constexpr double nominal_trigger_s = 4.;
    s.actors[1] = {d0 + dv * nominal_trigger_s, 3.5, vd - dv, kObsLen[1], kObsWid[1], lc, {}};
    if (s.actors[1].v0 > s.actors[0].v0)
        s.actors[1].speed.push_back({nominal_trigger_s, s.actors[0].v0, 2.});
    s.actors[2] = {30.0, -3.5, 45.0 * kKmh, kObsLen[2], kObsWid[2], {}, {}};
    return s;
}

std::vector<CaseConfig> build_ch3_cases() {
    std::vector<CaseConfig> out;
    struct SDef { const char *label; double stop_t; int kind; double param; bool flag; const char *tag; };
    const SDef scens[] = {
        {"S1-medium", 25.0, 1, 0.0, false, "medium"},
        {"S1-dense",  25.0, 1, 0.0, false, "dense"},
        {"S2-thw1.5", 20.0, 2, 1.5, false, ""},
        {"S2-thw2.5", 20.0, 2, 2.5, false, ""},
        {"S3-none",   20.0, 3, 0.0, false, ""},
        {"S3-rear10", 20.0, 3, 10.0, true, ""},
        {"S3-rear20", 20.0, 3, 20.0, true, ""},
        {"S4-ttc2",   20.0, 4, 2.0, false, ""},
        {"S4-ttc3",   20.0, 4, 3.0, false, ""},
        {"S4-ttc4",   20.0, 4, 4.0, false, ""},
    };
    auto gen_scn = [](const SDef &sd, int r) {
        if (sd.kind == 1) return make_scenario_s1(sd.tag, r);
        if (sd.kind == 2) return make_scenario_s2(sd.param, r);
        if (sd.kind == 3) return make_scenario_s3(sd.param, sd.flag, r);
        return make_scenario_s4(sd.param, r);
    };

    const char *meths[3] = {"MCTS", "DP", "MCTSnoRisk"};
    for (const auto &sd : scens) {
        for (int m = 0; m < 3; ++m) {
            for (int r = 1; r <= 3; ++r) {
                rp_config cfg;
                rp_default_config(&cfg);
                cfg.controller_mask = RP_CTRL_TRACKING;
                cfg.prediction_mode = RP_PRED_EXTERNAL;
                cfg.stop_time = sd.stop_t;
                if (m == 0) cfg.planner_mode = RP_PLANNER_MCTS;
                else if (m == 1) cfg.planner_mode = RP_PLANNER_DP;
                else { cfg.planner_mode = RP_PLANNER_MCTS; cfg.mcts.use_risk = 0; }
                out.push_back(make_case_entry("CH3", sd.label, meths[m], r, 1, cfg, gen_scn(sd, r), 0.85));
            }
        }
    }

    const int rep_idx[2] = {1 /* S1-dense */, 8 /* S4-ttc3 */};
    const char *abl_names[6] = {"MCTSnoComf", "MCTSlinear", "MCTSnormMax", "MCTSit50", "MCTSit100", "MCTSit300"};
    for (int idx : rep_idx) {
        const auto &sd = scens[idx];
        for (int a = 0; a < 6; ++a) {
            for (int r = 1; r <= 3; ++r) {
                rp_config cfg;
                rp_default_config(&cfg);
                cfg.planner_mode = RP_PLANNER_MCTS;
                cfg.controller_mask = RP_CTRL_TRACKING;
                cfg.prediction_mode = RP_PRED_EXTERNAL;
                cfg.stop_time = sd.stop_t;
                if (a == 0) cfg.mcts.use_comfort = 0;
                else if (a == 1) cfg.mcts.shaping = 1;
                else if (a == 2) cfg.prisk.normalize_max = 1;
                else if (a == 3) cfg.mcts.iterations = 50;
                else if (a == 4) cfg.mcts.iterations = 100;
                else if (a == 5) cfg.mcts.iterations = 300;
                out.push_back(make_case_entry("CH3", sd.label, abl_names[a], r, 2, cfg, gen_scn(sd, r), 0.85));
            }
        }
    }
    return out;
}

std::vector<CaseConfig> build_ch4_cases() {
    std::vector<CaseConfig> out;
    struct CiRow { double d0, dv, vlat; };
    const CiRow cig[10] = {
        {35, 0, 0.5},   /* CI-1 */
        {20, 0, 0.5},   /* CI-2 */
        {50, 0, 0.5},   /* CI-3 */
        {35, -20, 0.5}, /* CI-4 */
        {20, -20, 0.5}, /* CI-5 */
        {35, 20, 0.5},  /* CI-6 */
        {20, 20, 0.5},  /* CI-7 */
        {35, 0, 1.0},   /* CI-8 */
        {20, 0, 1.0},   /* CI-9 */
        {50, 20, 1.0},  /* CI-10 */
    };
    auto apply_ctrl = [](rp_config &cfg, int m) {
        cfg.planner_mode = RP_PLANNER_LANE;
        cfg.prediction_mode = RP_PRED_EXTERNAL;
        cfg.stop_time = 15.0;
        switch (m) {
        case 0: cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_CBF; break;
        case 1: cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_ELLIPSE; break;
        case 2: cfg.controller_mask = RP_CTRL_TRACKING; break;
        }
    };
    const char *meth_names[3] = {"full", "ellipse", "tracking"};

    /* 1) 主对比 */
    for (int i = 0; i < 10; ++i) {
        const std::string sl = "CI-" + std::to_string(i + 1);
        for (int m = 0; m < 3; ++m) {
            for (int r : {1,2,3,70689,54101,23332}) {
                rp_config cfg;
                rp_default_config(&cfg);
                apply_ctrl(cfg, m);
                out.push_back(make_case_entry(
                    "CH4", sl, meth_names[m], r, 1, cfg,
                    make_scenario_ci(cig[i].d0, cig[i].dv, cig[i].vlat, r), 0.85));
            }
        }
    }

    /* 2) 低附着 (24) */
    const double mus[2] = {0.5, 0.3};
    const int mu_ci[2] = {0 /* CI-1 */, 6 /* CI-7 */};
    for (double mu : mus) {
        char buf[32];
        for (int ci_idx : mu_ci) {
            const std::string sl = "CI-" + std::to_string(ci_idx + 1);
            for (int m = 0; m < 2; ++m) {
                std::snprintf(buf, sizeof(buf), "%s_mu%.2g", meth_names[m], mu);
                for (int r = 1; r <= 3; ++r) {
                    rp_config cfg;
                    rp_default_config(&cfg);
                    apply_ctrl(cfg, m);
                    out.push_back(make_case_entry(
                        "CH4", sl, buf, r, 2, cfg,
                        make_scenario_ci(cig[ci_idx].d0, cig[ci_idx].dv, cig[ci_idx].vlat, r), mu));
                }
            }
        }
    }

    /* 3) 预测误差注入 (162) */
    struct NzDef { const char *name; int type; double val; };
    const NzDef nzs[9] = {
        {"iid0.1",   RP_NOISE_IID,   0.1},
        {"iid0.3",   RP_NOISE_IID,   0.3},
        {"iid0.5",   RP_NOISE_IID,   0.5},
        {"drift0.2", RP_NOISE_DRIFT, 0.2},
        {"drift0.5", RP_NOISE_DRIFT, 0.5},
        {"delay0.1", RP_NOISE_DELAY, 0.1},
        {"delay0.2", RP_NOISE_DELAY, 0.2},
        {"hold0.2",  RP_NOISE_HOLD,  0.2},
        {"hold0.4",  RP_NOISE_HOLD,  0.4},
    };
    const int nz_ci[3] = {0 /* CI-1 */, 6 /* CI-7 */, 8 /* CI-9 */};
    for (int ci_idx : nz_ci) {
        const std::string sl = "CI-" + std::to_string(ci_idx + 1);
        for (const auto &nz : nzs) {
            for (int m = 0; m < 2; ++m) {
                for (int r = 1; r <= 3; ++r) {
                    rp_config cfg;
                    rp_default_config(&cfg);
                    apply_ctrl(cfg, m);
                    cfg.noise.type = nz.type;
                    if (nz.type == RP_NOISE_IID) cfg.noise.pos_std = nz.val;
                    else if (nz.type == RP_NOISE_DRIFT) cfg.noise.vel_std = nz.val;
                    else if (nz.type == RP_NOISE_DELAY) cfg.noise.delay = nz.val;
                    else if (nz.type == RP_NOISE_HOLD) cfg.noise.hold = nz.val;
                    out.push_back(make_case_entry(
                        "CH4", sl, std::string(meth_names[m]) + "_" + nz.name, r, 2, cfg,
                        make_scenario_ci(cig[ci_idx].d0, cig[ci_idx].dv, cig[ci_idx].vlat, r), 0.85));
                }
            }
        }
    }

    /* 4) 参数敏感性 (36) */
    const double gs[4] = {0.1, 0.25, 0.5, 1.0};
    const double ths[3] = {0.1, 0.2, 0.3};
    for (double g : gs) {
        for (double th : ths) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "full_g%.2g_thr%.2g", g, th);
            for (int r = 1; r <= 3; ++r) {
                rp_config cfg;
                rp_default_config(&cfg);
                apply_ctrl(cfg, 0);
                cfg.ctl.gamma_cbf = g;
                cfg.ctl.r_thr = th;
                out.push_back(make_case_entry(
                    "CH4", "CI-7", buf, r, 3, cfg,
                    make_scenario_ci(cig[6].d0, cig[6].dv, cig[6].vlat, r), 0.85));
            }
        }
    }
    return out;
}

std::vector<CaseConfig> build_ch5_cases() {
    /* 第五章补充实验采用 LSTM 预测，对比单独规划、单独控制与联合方法。 */
    std::vector<CaseConfig> out;
    struct ScnDef {
        const char *label;
        int kind;      /* 0 = S1-dense, 1 = S5 混合, 2 = CI 切入 */
        double a;      /* S5 / CI: d0 */
        double b;      /* S5 / CI: dv (km/h) */
        double stop_t;
    };
    const ScnDef scns[] = {
        {"S1-dense", 0, 0.0, 0.0, 25.0},
        {"S5-mixed", 1, 25.0, 15.0, 20.0},
        {"CI-6", 2, 35.0, 20.0, 15.0},
        {"CI-7", 2, 20.0, 20.0, 15.0},
    };
    const char *meth[3] = {"ch3only", "ch4only", "joint"};
    for (const auto &sd : scns) {
        for (int m = 0; m < 3; ++m) {
            for (int r : {1,2,3,70689,54101,23332}) {
                rp_config cfg;
                rp_default_config(&cfg);
                cfg.stop_time = sd.stop_t;
                cfg.prediction_mode = RP_PRED_LSTM;
                switch (m) {
                case 0: /* 第三章单独：MCTS + 纯跟踪，无 CBF */
                    cfg.planner_mode = RP_PLANNER_MCTS;
                    cfg.controller_mask = RP_CTRL_TRACKING;
                    break;
                case 1: /* 第四章单独：车道保持参考 + CBF */
                    cfg.planner_mode = RP_PLANNER_LANE;
                    cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_CBF;
                    break;
                case 2: /* 第五章联合：MCTS + CBF */
                    cfg.planner_mode = RP_PLANNER_MCTS;
                    cfg.controller_mask = RP_CTRL_TRACKING | RP_CTRL_CBF;
                    break;
                }
                ScenarioSpec scn;
                if (sd.kind == 0) scn = make_scenario_s1("dense", r);
                else if (sd.kind == 1) scn = make_scenario_s5(sd.a, sd.b, 0.5, r);
                else scn = make_scenario_ci(sd.a, sd.b, 0.5, r);
                out.push_back(make_case_entry("CH5", sd.label, meth[m], r, 1, cfg, scn, 0.85));
            }
        }
    }
    return out;
}

std::vector<CaseConfig> build_smoke_cases() {
    std::vector<CaseConfig> out;
    auto ch3 = build_ch3_cases();
    auto ch4 = build_ch4_cases();
    auto pick = [&](const std::vector<CaseConfig> &src, const std::string &name) {
        for (const auto &c : src) {
            if (c.name == name) { out.push_back(c); break; }
        }
    };
    pick(ch3, "CH3_S1-dense_MCTS_run1");
    pick(ch3, "CH3_S1-dense_DP_run1");
    pick(ch4, "CH4_CI-1_full_run1");
    pick(ch4, "CH4_CI-7_full_run1");
    pick(ch4, "CH4_CI-7_ellipse_run1");
    pick(ch4, "CH4_CI-7_tracking_run1");
    pick(ch4, "CH4_CI-7_full_mu0.3_run1");
    return out;
}

void ScenarioEngine::init(const ScenarioSpec &spec, double ego_len) {
    spec_ = spec;
    ego_len_ = ego_len;
    reset();
}

void ScenarioEngine::reset() {
    rt_.clear();
    rt_.resize(spec_.actors.size());
    for (size_t i = 0; i < spec_.actors.size(); ++i) {
        const auto &sp = spec_.actors[i];
        ActorRuntime &st = rt_[i];
        st.t = 0.0;
        st.x = spec_.ego_x0 + sp.x0;
        st.y = sp.y0;
        st.v = sp.v0;
        st.vy = 0.0;
        st.trig = false;
        st.t_trig = -1.0;
        st.t_lc0 = 1e30;
        st.y_from = sp.y0;
        st.T_lc = 1.0;
        st.dy = 0.0;
        const double d = sp.x0 - sp.lc.d0 + (sp.x0 == sp.lc.d0 ? 1.0 : 0.0);
        st.sgn0 = (d > 0.0) ? 1.0 : ((d < 0.0) ? -1.0 : 0.0);
    }
    for (double &v : trig_log_) v = -1.0;
    last_ego_t_ = 0.0;
    last_ego_x_ = spec_.ego_x0;
    last_ego_vx_ = spec_.ego_v0;
}

ActorRuntime ScenarioEngine::integrate_dyn(ActorRuntime st, const ActorSpec &sp,
                                           double t0, double t1, bool allow_trigger) const {
    if (t1 <= t0) return st;
    const double h0 = 0.005;
    const int n = std::max(1, static_cast<int>(std::ceil((t1 - t0) / h0 - 1e-9)));
    const double h = (t1 - t0) / static_cast<double>(n);
    double t = t0;
    for (int k = 0; k < n; ++k) {
        t += h;
        double vt = sp.v0, aa = 0.0;
        for (const auto &ev : sp.speed) {
            if (t >= ev.t) { vt = ev.v_target; aa = ev.accel; }
        }
        if (aa > 0.0) {
            st.v += std::max(-aa * h, std::min(aa * h, vt - st.v));
        }
        st.x += st.v * h;

        if (!st.trig && allow_trigger && sp.lc.type != LcSpec::NONE && t >= sp.lc.t_min) {
            const double ex = last_ego_x_ + last_ego_vx_ * (t - last_ego_t_);
            const double gap = st.x - ex;
            bool fire = false;
            if (sp.lc.type == LcSpec::TIME) {
                fire = (t >= sp.lc.t0);
            } else if (sp.lc.type == LcSpec::GAP) {
                fire = ((gap - sp.lc.d0) * st.sgn0 <= 0.0);
            } else if (sp.lc.type == LcSpec::TTC) {
                const double clos = last_ego_vx_ - st.v;
                const double gb = gap - 0.5 * (ego_len_ + sp.len);
                fire = (clos > 0.1 && (gb / clos) <= sp.lc.ttc0);
            }
            if (fire) {
                st.trig = true;
                st.t_trig = t;
                st.t_lc0 = t + sp.lc.delay;
                st.y_from = st.y;
                st.dy = sp.lc.y_to - st.y;
                st.T_lc = sp.lc.duration(st.y_from);
            }
        }

        if (st.trig && t >= st.t_lc0) {
            const double r = std::min((t - st.t_lc0) / st.T_lc, 1.0);
            const double r2 = r * r;
            const double r3 = r2 * r;
            st.y = st.y_from + st.dy * (10.0 * r3 - 15.0 * r3 * r + 6.0 * r3 * r2);
            st.vy = (r < 1.0) ? (st.dy / st.T_lc * (30.0 * r2 - 60.0 * r3 + 30.0 * r2 * r2)) : 0.0;
        } else {
            st.vy = 0.0;
        }
    }
    st.t = t1;
    return st;
}

void ScenarioEngine::step(double t, const rp_ego_state &ego) {
    last_ego_t_ = t;
    last_ego_x_ = ego.x;
    last_ego_vx_ = ego.vx;
    for (size_t i = 0; i < rt_.size(); ++i) {
        if (t < rt_[i].t - 1e-9) {
            reset();
            break;
        }
    }
    for (size_t i = 0; i < rt_.size(); ++i) {
        if (t > rt_[i].t) {
            rt_[i] = integrate_dyn(rt_[i], spec_.actors[i], rt_[i].t, t, true);
            if (rt_[i].trig && trig_log_[i] < 0.0) {
                trig_log_[i] = rt_[i].t_trig;
            }
        }
    }
}

void ScenarioEngine::fill_observation(double t, const rp_ego_state &ego, bool with_oracle, rp_observation &obs) {
    std::memset(&obs, 0, sizeof(obs));
    obs.t = t;
    obs.ego = ego;
    const size_t nv = std::min<size_t>(rt_.size(), RP_MAX_AGENTS);
    for (size_t i = 0; i < nv; ++i) {
        const auto &sp = spec_.actors[i];
        const auto &st = rt_[i];
        const bool parked = sp.is_parked();
        obs.agents[i].valid = parked ? 0 : 1;
        obs.agents[i].x = st.x;
        obs.agents[i].y = st.y;
        obs.agents[i].yaw = st.yaw();
        obs.agents[i].vx = st.v;
        obs.agents[i].vy = st.vy;
        obs.agents[i].length = sp.len;
        obs.agents[i].width = sp.width;

        if (with_oracle && !parked) {
            ActorRuntime pred_st = st;
            if (!spec_.scheduled_oracle && t < pred_st.t_lc0) pred_st.trig = false;
            double tp = t;
            obs.pred[i].valid = 1;
            obs.pred[i].n = 61;
            obs.pred[i].dt = 0.05;
            for (int j = 0; j < 61; ++j) {
                const double t_target = t + 0.05 * static_cast<double>(j + 1);
                pred_st = integrate_dyn(pred_st, sp, tp, t_target, spec_.scheduled_oracle);
                tp = t_target;
                obs.pred[i].x[j] = pred_st.x;
                obs.pred[i].y[j] = pred_st.y;
            }
        }
    }
}

namespace {
double actor_number(const std::string &value, const std::string &field) {
    char *end = nullptr;
    errno = 0;
    const double n = std::strtod(value.c_str(), &end);
    if (end == value.c_str() || *end || errno == ERANGE || !std::isfinite(n))
        throw std::invalid_argument(field + ": expected a finite number");
    return n;
}

std::vector<SpeedEvent> actor_speed_events(const std::string &text) {
    std::vector<SpeedEvent> events;
    if (text == "none") return events;
    if (text.empty() || text.back() == ',') throw std::invalid_argument("events: empty event");
    std::istringstream list(text);
    std::string item;
    while (std::getline(list, item, ',')) {
        const auto a = item.find(':'), b = item.find(':', a == std::string::npos ? a : a + 1);
        if (a == std::string::npos || b == std::string::npos || item.find(':', b + 1) != std::string::npos)
            throw std::invalid_argument("events: use time_s:target_kmh:accel_mps2 separated by commas, or none");
        const double t = actor_number(item.substr(0,a), "event time");
        const double v = actor_number(item.substr(a+1,b-a-1), "event speed");
        const double accel = actor_number(item.substr(b+1), "event acceleration");
        if (t < 0.0 || (!events.empty() && t <= events.back().t) || v < 0.0 || accel <= 0.0)
            throw std::invalid_argument("events: require ascending nonnegative times, nonnegative speeds and positive acceleration magnitudes");
        events.push_back({t, v / 3.6, accel});
    }
    return events;
}

void set_actor_field(ActorSpec &a, const std::string &field, const std::string &value, double ego_v0) {
    if (field == "trigger") {
        if (value == "none") a.lc.type = LcSpec::NONE;
        else if (value == "time") a.lc.type = LcSpec::TIME;
        else if (value == "gap") a.lc.type = LcSpec::GAP;
        else if (value == "ttc") a.lc.type = LcSpec::TTC;
        else throw std::invalid_argument("trigger: expected none, time, gap or ttc");
        return;
    }
    if (field == "events") {
        a.speed = actor_speed_events(value);
        return;
    }
    const double n = actor_number(value, field);
    if (field == "x0_m") a.x0 = n;
    else if (field == "y0_m") a.y0 = n;
    else if (field == "v0_kmh") a.v0 = n / 3.6;
    else if (field == "dv_kmh") a.v0 = ego_v0 - n / 3.6;
    else if (field == "length_m") a.len = n;
    else if (field == "width_m") a.width = n;
    else if (field == "t0_s") a.lc.t0 = n;
    else if (field == "d0_m") a.lc.d0 = n;
    else if (field == "ttc0_s") a.lc.ttc0 = n;
    else if (field == "t_min_s") a.lc.t_min = n;
    else if (field == "delay_s") a.lc.delay = n;
    else if (field == "tlc_s") a.lc.t_lc = n;
    else if (field == "vlat_mps") a.lc.vlat = n;
    else if (field == "y_to_m") a.lc.y_to = n;
    else throw std::invalid_argument("unknown actor field: " + field);
}
} // namespace

void apply_actor_overrides(CaseConfig &c, const std::vector<std::string> &items) {
    if (items.empty()) return;
    const bool bs = c.chapter == "CH4" && c.scenario_label.compare(0,3,"BS-") == 0;
    if (!bs && c.chapter != "CH5")
        throw std::invalid_argument("actor parameters require a Chapter 4 BS or a Chapter 5 case");
    std::map<int, std::map<std::string, std::string>> edits;
    for (const auto &item : items) {
        const auto dot = item.find('.'), eq = item.find('=');
        if (dot != 1 || item[0] < '1' || item[0] > '5' || eq == std::string::npos ||
            eq <= dot+1 || eq+1 >= item.size() || item.find('=',eq+1) != std::string::npos)
            throw std::invalid_argument("actor parameter must be SLOT.FIELD=VALUE (slot 1..5): " + item);
        const int slot = item[0]-'1';
        if (static_cast<size_t>(slot) >= c.scenario.actors.size() || c.scenario.actors[slot].is_parked())
            throw std::invalid_argument("actor slot is absent in " + c.name + ": " + item);
        if (bs && slot > 1) throw std::invalid_argument("Chapter 4 BS allows only cut-in actor slots 1 and 2");
        if (!edits[slot].emplace(item.substr(dot+1,eq-dot-1), item.substr(eq+1)).second)
            throw std::invalid_argument("duplicate actor parameter: " + item.substr(0,eq));
    }

    auto actors = c.scenario.actors;
    for (const auto &edit : edits) {
        auto &a = actors[edit.first];
        const auto &fields = edit.second;
        if (fields.count("v0_kmh") && fields.count("dv_kmh"))
            throw std::invalid_argument("choose either v0_kmh or dv_kmh for the same actor");
        for (const auto &kv : fields)
            set_actor_field(a, kv.first, kv.second, c.scenario.ego_v0);
        if (!std::isfinite(a.v0) || a.v0 < 0.) throw std::invalid_argument("actor initial speed must be nonnegative");
        if (a.len <= 0. || a.width <= 0. || a.lc.vlat <= 0.)
            throw std::invalid_argument("length_m, width_m and vlat_mps must be positive");
        if (a.lc.t0 < 0. || a.lc.t_min < 0. || a.lc.delay < 0. || a.lc.t_lc < 0. || a.lc.ttc0 < 0.)
            throw std::invalid_argument("actor trigger, delay and duration times must be nonnegative");
        if (a.lc.type == LcSpec::TTC && (fields.count("trigger") || fields.count("x0_m") || fields.count("ttc0_s")) &&
            (a.x0 <= 0. || a.lc.ttc0 <= 0.))
            throw std::invalid_argument("front TTC needs x0_m > 0 and ttc0_s > 0; use a signed gap for a rear actor");
        if (a.is_parked())
            throw std::invalid_argument("these parameters would convert an active actor into an unused parking slot");
    }
    c.scenario.actors.swap(actors);
}

} // namespace rp_sim
