#include "kernel_orientation.hpp"
#include "conflict_amplitude.hpp"
#include "safety_stage.hpp"
extern "C" {
#include "acados_solver_cbf_mpc_model.h"
#include "cbf_mpc_model_constraints/cbf_mpc_model_constraints.h"
}
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>

namespace {
using namespace rp_core;
constexpr double pi = 3.14159265358979323846;
bool check(bool value, const char *label) {
    if (!value) std::fprintf(stderr, "Front kernel: %s\n", label);
    return value;
}
bool close(double a, double b, double tol = 1e-8) { return std::abs(a - b) < tol; }

int direction_tests() {
    rp_ego_state ego{};
    ego.yaw = pi / 2;
    rp_agent_state actor{1, -1., 2., .4, 0., 0., 5., 2.};
    double x[]{-1., -1., 0., 0.}, y[]{2., -2., -2., -2.}, angle[4]{};
    fill_front_kernel_orientations(ego, actor, x, y, 4, angle, 1);
    bool ok = check(close(angle[0], .4) && close(angle[1], -pi/2) && angle[2] == 0. && angle[3] == 0.,
                    "project in ego frame; a front actor keeps yaw-tangent updates after crossing behind");
    fill_front_kernel_orientations(ego, actor, x, y, 4, angle, 1, false);
    ok &= check(std::all_of(angle,angle+4,[&](double v){ return close(v,actor.yaw); }),
                "new slot holds measured yaw until the predictor refreshes");
    actor.y = -2.;
    std::swap(y[0], y[1]);
    fill_front_kernel_orientations(ego, actor, x, y, 4, angle, 1);
    ok &= check(std::all_of(angle, angle+4, [](double v){ return v == 0.; }),
                "rear actor stays world-aligned after crossing ahead");
    actor.y = 0.;
    fill_front_kernel_orientations(ego, actor, x, y, 4, angle, 1);
    ok &= check(angle[0] == 0., "a centre abreast is not ahead");
    actor.y = 2.;
    std::fill_n(x,4,actor.x); std::fill_n(y,4,actor.y);
    fill_front_kernel_orientations(ego, actor, x, y, 4, angle, 1);
    ok &= check(std::all_of(angle,angle+4,[&](double v){ return close(v,actor.yaw); }),
                "stationary actor retains measured yaw through horizon");
    return ok ? 0 : 1;
}

// Independent reference at stage zero: the external predictor falls back
// to constant obstacle velocity, so S = |v| * Ts * N analytically.
double expected_risk(const rp_config &cfg, const rp_observation &obs, double x, double y, bool rotate) {
    double raw = 0.;
    for (const auto &a : obs.agents) {
        if (!a.valid) continue;
        const double ahead = (a.x-obs.ego.x)*std::cos(obs.ego.yaw) + (a.y-obs.ego.y)*std::sin(obs.ego.yaw);
        const double phi = rotate && ahead > 0. ? a.yaw : 0.;
        const double u = (x-a.x)*std::cos(phi) + (y-a.y)*std::sin(phi);
        const double v = -(x-a.x)*std::sin(phi) + (y-a.y)*std::cos(phi);
        const double length = std::hypot(a.vx,a.vy)*cfg.mpc.Ts*cfg.mpc.N;
        const double amplitude = cfg.ctl.a_base + cfg.ctl.q*length*length;
        const double sigma = std::max(cfg.ctl.sigma0,cfg.ctl.sigma_min);
        raw += amplitude * std::exp(-.5*(std::pow(u/(5*sigma),2) + std::pow(v/(1.2*sigma),2)));
    }
    return raw/(1+raw);
}

bool check_compact_kernel(rp_config cfg) {
    rp_planner *raw = nullptr;
    cfg.ctl.a_base = .6;
    cfg.ctl.sigma_min = 3.;
    if (rp_create(&cfg, &raw) != RP_OK || !raw) return false;
    std::unique_ptr<rp_planner, decltype(&rp_destroy)> planner(raw, rp_destroy);
    constexpr double radius = 2.2;
    if (CBF_MPC_MODEL_NP != 35 && CBF_MPC_MODEL_NP != kCutinRadiusNP && CBF_MPC_MODEL_NP != 76)
        return check(!lane_half_supported() && configure_lane_half(raw, radius) == RP_ERR_NOT_IMPLEMENTED,
                     "older layouts reject compact support");
    if (!check(lane_half_supported() && configure_conflict_amplitude(raw, {}) == RP_OK &&
               configure_front_rotated_kernel(raw) == RP_OK, "rotation after conflict amplitude")) return false;
    for (double bad : {0., 1., 3.5, std::numeric_limits<double>::quiet_NaN()})
        if (!check(configure_lane_half(raw, bad) == RP_ERR_ARG, "invalid compact radius")) return false;
    if (configure_lane_half(raw, radius) != RP_OK) return false;

    // Inside, on and outside the support; repeat after reset to test persistence.
    for (double offset : {.8, radius, 3.5}) {
        if (rp_reset(raw) != RP_OK) return false;
        rp_observation obs{};
        obs.ego.vx = 8.; obs.ego.vy = .1;
        const double phi = offset == .8 ? .15 : 0.;
        const double cs = std::cos(phi), sn = std::sin(phi);
        obs.agents[0] = {1, 16.*cs - offset*sn, 16.*sn + offset*cs, phi, 8., 0., 5., 1.9};
        rp_plan_output plan{};
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        if (!check(rp_step(raw, &obs, &plan, &ctrl, &diag) == RP_OK && diag.solver_status == 0,
                   "compact kernel solve")) return false;
        const double *obstacle = diag.ctl_p0;
        if (!check(last_conflict_amplitudes(*raw)[0].valid && obstacle[2] >= .6 &&
                   close(last_kernel_orientations(*raw)[0], phi), "applied amplitude and heading")) return false;
        const auto risk = [&](double t, double effective_radius) {
            const double dx = t*obs.ego.vx - obstacle[0], dy = t*obs.ego.vy - obstacle[1];
            const double dl = cs*dx + sn*dy, dt = -sn*dx + cs*dy;
            const double raw_risk = obstacle[2] * std::pow(std::max(0., 1. - std::pow(dt/effective_radius, 2)), 3)
                                  * std::exp(-.5 * std::pow(dl/(5.*obstacle[3]), 2));
            return raw_risk / (1. + raw_risk);
        };
        const double eps = 1e-5;
        const auto expected = [&](double r) {
            return cfg.ctl.gamma_cbf * (cfg.ctl.r_thr - risk(0., r))
                 - (risk(eps, r) - risk(-eps, r))/(2.*eps);
        };

        // Evaluate the generated stage-0 and path expressions on the same input.
        // A diagnostic-only implementation would otherwise pass a finite-difference check.
        double x[CBF_MPC_MODEL_NX]{}, u[CBF_MPC_MODEL_NU]{}, h[CBF_MPC_MODEL_NH]{};
        double p[std::max(kCutinRadiusNP, CBF_MPC_MODEL_NP)]{};
        x[3] = obs.ego.vx; x[4] = obs.ego.vy;
        for (int i = 0; i < 5; ++i) p[4*i+3] = cfg.ctl.sigma_min;
        std::copy_n(obstacle, 4, p);
        p[21] = cfg.ctl.gamma_cbf; p[22] = cfg.ctl.r_thr; p[29] = phi; p[34] = radius;
        const double *args[] = {x, u, nullptr, p};
        double *out[] = {h};
        for (auto fun : {cbf_mpc_model_constr_h_0_fun, cbf_mpc_model_constr_h_fun}) {
            if (!check(fun(args, out, nullptr, nullptr, nullptr) == 0 && close(h[2], expected(radius)) &&
                       close(diag.rnorm_max, risk(0.,radius)) && close(diag.cbf_res_min, expected(radius)),
                       "generated and diagnostic compact CBF match finite differences")) return false;
            if (CBF_MPC_MODEL_NP == kCutinRadiusNP) {
                p[kCutinRadiusOffset + 1] = .4;
                if (!check(fun(args, out, nullptr, nullptr, nullptr) == 0 && close(h[2], expected(radius)),
                           "an inactive neighbour cannot change the first kernel")) return false;
                p[kCutinRadiusOffset] = .4;
                if (!check(fun(args, out, nullptr, nullptr, nullptr) == 0 && close(h[2], expected(radius + .4)),
                           "generated local-radius CBF matches finite differences")) return false;
                p[kCutinRadiusOffset] = p[kCutinRadiusOffset + 1] = 0.;
            }
        }
    }
    return true;
}
} // namespace

int main() {
    if (direction_tests()) return 1;
    bool ok = true;
    rp_config cfg{};
    rp_default_config(&cfg);
    cfg.planner_mode = RP_PLANNER_LANE;
    cfg.prediction_mode = RP_PRED_EXTERNAL;
    cfg.v_des = 8.;
    rp_observation obs{};
    obs.ego.yaw = .05; obs.ego.vx = 8.; obs.ego.vy = .1;
    obs.agents[0] = {1,12.,3.5,-.25,9.,-.55,5.,1.9};
    obs.agents[1] = {1,-9.,-3.5,.52,9.,0.,5.,1.9};
    const int last = rp_controller_obstacle_slots() - 1;
    obs.agents[last] = {1,11.,5.5,.43,10.,.1,5.,1.9};
    constexpr bool supports = CBF_MPC_MODEL_NP == 34 || CBF_MPC_MODEL_NP == 35 ||
                              CBF_MPC_MODEL_NP == kCutinRadiusNP || CBF_MPC_MODEL_NP == 76;
    ok &= check_compact_kernel(cfg);
    rp_diag baseline{};
    for (bool rotate : {false,true}) {
        rp_planner *raw = nullptr;
        if (rp_create(&cfg,&raw) != RP_OK || !raw) return 1;
        std::unique_ptr<rp_planner,decltype(&rp_destroy)> planner(raw, rp_destroy);
        if (rotate) {
            const auto rc = configure_front_rotated_kernel(raw);
            if (!supports) {
                ok &= check(rc == RP_ERR_NOT_IMPLEMENTED, "old generated model refuses rotated mode");
                continue;
            }
            if (!check(rc == RP_OK, "new solver accepts rotated mode")) return 1;
            ok &= check(rp_reset(raw) == RP_OK, "reset preserves rotation mode");
        }
        rp_plan_output plan{};
        rp_ctrl_output ctrl{};
        rp_diag diag{};
        if (!check(rp_step(raw,&obs,&plan,&ctrl,&diag) == RP_OK && diag.solver_status == 0, "MPC solves"))
            return 1;
        const auto &orient = last_kernel_orientations(*raw);
        ok &= check(close(orient[0],rotate ? obs.agents[0].yaw : 0.) && orient[1] == 0. &&
                    close(orient[last],rotate ? obs.agents[last].yaw : 0.), "actual slot angles at stage zero");
        if (last == 4) ok &= check(std::isnan(orient[2]) && std::isnan(orient[3]), "empty slots");
        const double vwx = obs.ego.vx*std::cos(obs.ego.yaw)-obs.ego.vy*std::sin(obs.ego.yaw);
        const double vwy = obs.ego.vx*std::sin(obs.ego.yaw)+obs.ego.vy*std::cos(obs.ego.yaw);
        const double eps=1e-5, x=obs.ego.x, y=obs.ego.y;
        const double norm=expected_risk(cfg,obs,x,y,rotate);
        const double rate=(expected_risk(cfg,obs,x+eps*vwx,y+eps*vwy,rotate) -
                           expected_risk(cfg,obs,x-eps*vwx,y-eps*vwy,rotate))/(2*eps);
        ok &= check(close(diag.rnorm_max,norm) && close(diag.h_min,cfg.ctl.r_thr-norm) &&
                    close(diag.cbf_res_min,-rate+cfg.ctl.gamma_cbf*(cfg.ctl.r_thr-norm)),
                    "normalized risk and analytic CBF match finite differences");
        if (!rotate) { baseline=diag; continue; }
        ok &= check(std::equal(diag.ctl_p0,diag.ctl_p0+16,baseline.ctl_p0), "patent parameters unchanged");
        ok &= check(std::abs(baseline.rnorm_max-diag.rnorm_max)>1e-4,"nonzero yaw changes risk");
        ok &= check(configure_conflict_amplitude(raw,{}) == RP_OK, "conflict amplitude after rotation");
        if (safety_stage() >= 2) {
            obs.t=.05;
            obs.agents[0] = {1,5.,0.,.2,0.,0.,5.,1.9};
            const auto rc=rp_step(raw,&obs,&plan,&ctrl,&diag);
            ok &= check(rc==RP_OK && diag.solver_status==RP_SOLVER_NOT_RUN &&
                        std::all_of(orient.begin(),orient.end(),[](double a){return std::isnan(a);}),
                        "supervisor takeover has no applied kernel angles");
        }
    }
    if (ok) std::puts("Front-rotated kernel tests passed.");
    return ok ? 0 : 1;
}
