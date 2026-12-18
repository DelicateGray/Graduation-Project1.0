#include "conflict_amplitude.hpp"
#include "predictive_barrier.hpp"
#include "reference_line.hpp"
#include "safety_stage.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>

namespace {
using namespace rp_core;

struct Fixture {
    rp_config cfg{};
    rp_observation obs{};
    ConflictAmplitudeOptions options{};
    PredictionPositions p2{};
    PredictionSlotMask snapshot_valid{};
    ConflictDiagnostics diag{};
    double snapshot_time = 0.0;

    Fixture() {
        rp_default_config(&cfg);
        cfg.veh.length = 4.0;
        cfg.veh.width = 2.0;
        cfg.planner_mode = RP_PLANNER_LANE;
        cfg.prediction_mode = RP_PRED_EXTERNAL;
        obs.ego.vx = 10.0;
    }
    rp_status run() {
        return forecast_conflict_amplitudes(cfg, options, obs, p2, snapshot_time, snapshot_valid, diag);
    }
    void actor(int slot, double x, double y, double vx, double vy) {
        obs.agents[slot] = {1, x, y, std::atan2(vy, vx), vx, vy, 4.0, 2.0};
        snapshot_valid[slot] = true;
        for (int j = 0; j < cfg.plan.N; ++j) {
            const double t = snapshot_time + (j + 1) * cfg.plan.dt - obs.t;
            const int k = 2 * (j * RP_PREDICTION_AGENTS + slot);
            p2[k] = x + vx * t;
            p2[k + 1] = y + vy * t;
        }
    }
};

bool near(double a, double b) { return std::abs(a - b) < 1e-8; }
bool check(bool ok, const char *name) {
    if (!ok) std::fprintf(stderr, "Conflict amplitude check failed: %s\n", name);
    return ok;
}

bool check_cutin_stage_amplitudes() {
    Fixture f;
    ReferenceLine road;
    rp_refline centerline{};
    road.init(centerline);
    constexpr int nodes = 3, stride = kCutinRadiusNP;
    double params[nodes*stride]{};
    const double x[] = {0., 1., 2.}, y[] = {0., .1, 0.}, yaw[] = {0., 0., 0.};
    // The first actor starts alongside and slightly aft. The other two
    // vehicles are physically close but have parallel and departing paths.
    const double offsets[][nodes] = {{2.75, 2.40, 2.30}, {-2.1, -2.1, -2.1}, {2.1, 2.4, 2.7}};
    for (int i = 0; i < 3; ++i) {
        f.actor(i, -1., offsets[i][0], 10., 0.);
        for (int k = 0; k < nodes; ++k) {
            double *p = params + k*stride + 4*i;
            p[0] = k == 2 ? 15. : x[k] - 1.;
            p[1] = offsets[i][k];
            p[2] = .2;
            p[3] = .8;
        }
    }
    for (int k = 0; k < nodes; ++k)
        std::fill_n(params + k*stride + kCutinRadiusOffset, RP_PREDICTION_AGENTS, 10.);
    params[stride+2] = 1.3;
    const bool success = apply_cutin_stage_amplitudes(f.cfg, f.obs, road, x, y, yaw,
                                                       nodes, stride, params, &f.diag, .40) == RP_OK;
    bool ok = check(success && near(params[2], .5) && near(params[stride+2], 1.3) &&
                    near(params[2*stride+2], .2) && f.diag[0].cutin_near_nodes == 2,
                    "cut-in amplifies only close stages and preserves a stronger baseline");
    ok &= check(near(params[kCutinRadiusOffset], .20) && near(params[stride+kCutinRadiusOffset], .40) &&
                near(params[2*stride+kCutinRadiusOffset], 0.),
                "cut-in radius interpolates at 0.75 m, peaks even with a stronger baseline, and clears after separation");
    for (int k = 0; k < nodes; ++k) {
        const double *deltas = params + k*stride + kCutinRadiusOffset;
        ok &= check(std::all_of(deltas + 1, deltas + RP_PREDICTION_AGENTS, [](double v){return v == 0.;}),
                    "parallel, departing and invalid actors retain their base radii");
        ok &= check(near(params[k*stride+6], .2) && near(params[k*stride+10], .2) &&
                    f.diag[1].cutin_near_nodes == 0 && f.diag[2].cutin_near_nodes == 0,
                    "parallel actor despite ego steering and laterally departing actor stay at baseline");
    }
    params[stride+2] = .2;
    ok &= check(apply_cutin_stage_amplitudes(f.cfg, f.obs, road, x, y, yaw, nodes, stride, params) == RP_OK &&
                near(params[stride+2], 1.) && near(params[stride+3], .8) &&
                near(params[stride], 0.) && near(params[stride+1], 2.4) && near(params[stride+kCutinRadiusOffset], 0.),
                "full near-miss weight and base radius after disabling expansion");
    double legacy[nodes*kCutinRadiusOffset]{};
    ok &= check(apply_cutin_stage_amplitudes(f.cfg, f.obs, road, x, y, yaw,
                                            nodes, kCutinRadiusOffset, legacy, nullptr, .40) == RP_ERR_NOT_IMPLEMENTED,
                "per-actor expansion requires a compatible parameter layout");
    return ok;
}
bool check_cutin_orientation() {
    Fixture f;
    ReferenceLine road;
    rp_refline straight{};
    road.init(straight);
    constexpr int stride = kCutinRadiusNP, nodes = 4;
    double params[nodes*stride]{}, x[nodes]{}, zero[nodes]{};
    CutinTailState tail;
    auto frame = [&](double vy) {
        f.obs.t += f.cfg.mpc.Ts;
        f.obs.ego.x = 10. * f.obs.t;
        f.actor(0, f.obs.ego.x - .1, 2.2, 10., vy);
        std::fill_n(params, nodes*stride, 0.);
        for (int k = 0; k < nodes; ++k) {
            x[k] = f.obs.ego.x + 10.*k*f.cfg.mpc.Ts;
            params[k*stride] = x[k] - .1;
            params[k*stride+1] = 2.2 + vy*k*f.cfg.mpc.Ts;
        }
        params[2*stride+2] = 1.6;
        const CutinPathView path{x, zero, zero};
        return apply_cutin_stage_amplitudes(f.cfg, f.obs, road, x, zero, zero, nodes, stride,
                                            params, &f.diag, .6, &tail, path) == RP_OK;
    };
    bool ok = check(frame(-2.) && near(params[kCutinYawOffset], 0.) && near(params[2], 1.),
                    "a new slot has no inherited orientation");
    const double angle = std::atan2(-2., 10.);
    ok &= check(frame(-2.) && near(params[kCutinYawOffset], angle) &&
                near(params[stride+kCutinYawOffset], angle) && near(params[2], kLaneCutinPeakAmplitude) &&
                near(params[2*stride+2], 1.6) && near(params[kCutinRadiusOffset], .6),
                "a recognized cut-in keeps the tangent abeam without altering radius or reducing amplitude");
    ok &= check(frame(0.) && near(params[kCutinYawOffset], 0.) && near(params[2], 1.),
                "the extra weight fades when the actor straightens");
    f.cfg.planner_mode = RP_PLANNER_MCTS;
    ok &= check(frame(-2.) && near(params[kCutinYawOffset], 0.) && near(params[2], 1.),
                "the joint planner retains its cut-in policy");
    return ok;
}

bool check_ego_encroachment() {
    Fixture f;
    ReferenceLine road;
    rp_refline straight{};
    road.init(straight);
    constexpr int stride=kCutinRadiusNP, n=4;
    double p[n*stride]{}, x[n]{}, zero[n]{};
    bool ok = true;
    for (double side : {-1.,1.}) {
        f.actor(0,0.,side*3.5,10.,0.);
        const double y[n] = {0.,side*1.5,side*1.5,side*1.5};
        auto frame = [&](const CutinPathView &path, double dx) {
            std::fill_n(p, n*stride, 0.);
            for (int k=0; k<n; ++k) {
                x[k]=k*10.*f.cfg.mpc.Ts;
                p[k*stride]=x[k]+dx;
                p[k*stride+1]=side*3.5;
            }
            p[2*stride+2]=1.4;
            return apply_cutin_stage_amplitudes(f.cfg,f.obs,road,x,zero,zero,n,stride,p,&f.diag,
                                                  .6,nullptr,path)==RP_OK;
        };
        f.cfg.planner_mode=RP_PLANNER_MCTS;
        ok &= check(frame({x,y,zero},0.) && near(p[stride+2],1.) && near(p[2*stride+2],1.4) &&
                    near(p[stride+kCutinRadiusOffset],0.) && f.diag[0].parallel_amplified_nodes==1 &&
                    !f.diag[0].cutin_near_nodes,"parallel threat remains distinct from a cut-in");
        ok &= check(frame({},0.) && near(p[stride+2],0.) && !f.diag[0].parallel_amplified_nodes,
                    "a parallel car alone must not trigger protection");
        ok &= check(frame({x,y,zero},10.) && near(p[stride+2],0.),"longitudinally clear pass");
        f.cfg.planner_mode=RP_PLANNER_LANE;
        ok &= check(frame({x,y,zero},0.) && near(p[stride+2],0.),"lane-only control unchanged");
    }
    return ok;
}

bool check_cutin_tail() {
    Fixture f;
    ReferenceLine road;
    rp_refline centerline{};
    road.init(centerline);
    CutinTailState tail;
    constexpr int nodes = 3, stride = kCutinRadiusNP;
    double params[nodes*stride]{}, x[nodes]{};
    const double zero[nodes]{}, steering[] = {0., .45, -.50};
    const CutinPathView close{x, steering, zero}, clear{x, zero, zero};
    // The reference misses a near pass after the cut-in actor straightens.
    // Slot 1 has the same parallel forecast, but has never been admitted.
    auto frame = [&](bool inward, const CutinPathView &path, double jump = 0.) {
        f.obs.t += f.cfg.mpc.Ts;
        f.obs.ego.x = f.obs.t * 10. + jump;
        for (int i = 0; i < 2; ++i) {
            f.actor(i, f.obs.ego.x, 3., 10., 0.);
            for (int k = 0; k < nodes; ++k) {
                x[k] = f.obs.ego.x + k*f.cfg.mpc.Ts*10.;
                double *p = params + k*stride + 4*i;
                p[0] = x[k];
                p[1] = 3. - (i == 0 && inward ? k*.15 : 0.);
                p[2] = .2;
            }
        }
        params[stride+2] = 1.3;
        return apply_cutin_stage_amplitudes(f.cfg, f.obs, road, x, zero, zero, nodes, stride,
                                           params, &f.diag, .6, &tail, path) == RP_OK;
    };
    bool ok = check(frame(true, {}) && tail.recognized[0].valid && !tail.recognized[1].valid,
                    "initial recognition requires forecast inward travel");
    ok &= check(frame(false, close) && f.diag[0].cutin_tail_nodes == 1 &&
                near(params[stride+kCutinRadiusOffset], .6) && near(params[stride+2], 1.3) &&
                near(params[kCutinRadiusOffset], 0.) && near(params[2*stride+kCutinRadiusOffset], 0.) &&
                near(params[stride+kCutinRadiusOffset+1], 0.),
                "recognized actor retains the kernel only at the executable near-pass stage");
    ok &= check(frame(false, clear) && near(params[stride+kCutinRadiusOffset], 0.) &&
                frame(false, close) && near(params[stride+kCutinRadiusOffset], .6),
                "one clear forecast clears weights immediately and permits renewed protection");
    ok &= check(frame(false, clear) && frame(false, clear) && !tail.recognized[0].valid &&
                frame(false, close) && near(params[stride+kCutinRadiusOffset], 0.),
                "two consecutive clear forecasts retire the cut-in identity");
    ok &= check(frame(true, close) && frame(false, close, 5.) && !tail.recognized[0].valid &&
                f.diag[0].cutin_tail_nodes == 0, "a reassigned slot cannot inherit cut-in protection");
    ok &= check(frame(true, close) && frame(false, {}) && f.diag[0].cutin_tail_nodes == 0 &&
                near(params[stride+kCutinRadiusOffset], 0.), "no executable path uses the original reference rule");
    return ok;
}
} // namespace

int main() {
    bool ok = check_cutin_stage_amplitudes();
    ok &= check_cutin_orientation();
    ok &= check_ego_encroachment();
    ok &= check_cutin_tail();
    Fixture f;
    f.obs.t = 0.025;
    f.obs.ego.x = 0.25;
    f.actor(0, 4.26, 0.0, 10.0, 0.0);    // Co-moving, 1 cm longitudinal clearance.
    f.actor(1, 20.0, 0.0, 0.0, 0.0);     // Absolute contact t=1.6; 1.575 s from now.
    f.actor(2, 12.0, 0.0, 5.0, 3.0);     // Exits the lane before longitudinal overlap.
    f.actor(3, 0.25, 2.8, 10.0, -1.0);   // Equal longitudinal speed, lateral incursion.
    f.actor(4, 0.25, -3.5, 10.0, 0.0);   // Occupied fifth slot, separate lane.
    ok &= check(f.run() == RP_OK, "aligned snapshot");
    ok &= check(f.diag[0].valid && std::isinf(f.diag[0].ttc) && near(f.diag[0].amplitude, f.cfg.ctl.a_base),
                "half-step parallel vehicle retains clearance");
    ok &= check(near(f.diag[1].ttc, 1.575) && near(f.diag[1].conflict, 1.0 - 1.575 / 4),
                "TTC to first bumper contact measured from current time");
    ok &= check(std::isinf(f.diag[2].ttc), "cut-out outside occupied corridor at contact");
    ok &= check(f.diag[3].ttc > 0.4 && f.diag[3].ttc < 0.9, "lateral cut-in with zero longitudinal closing");
    ok &= check(f.diag[4].valid && f.diag[4].conflict == 0.0, "adjacent fifth slot");

    Fixture preview;
    preview.obs.t = .025;
    preview.obs.ego.x = .25;
    preview.actor(1,20.1,0.,2.,0.);
    preview.actor(2,42.,3.6,2.,0.);
    preview.actor(4,.25,-3.5,10.,0.);
    const double x[] = {.25,.25 + 10.*preview.cfg.mpc.Ts}, zero[] = {0.,0.}, speed[] = {10.,10.};
    double params[2*kPreviewNP]{};
    ok &= check(fill_preview_witnesses(preview.cfg, preview.obs, preview.p2, preview.snapshot_time,
                                       preview.snapshot_valid, x, zero, zero, speed, 2, params) == RP_OK,
                "stage-aligned preview planes");
    for (int k = 0; k < 2; ++k) {
        const double *p = params + k*kPreviewNP;
        const double *lead = p+kFirstWitness+kWitnessSize;
        const double *parallel = p+kFirstWitness+4*kWitnessSize;
        ok &= check(p[kFirstWitness-1] == 1. && p[kFirstWitness] == 0. && p[kFirstWitness+1] == 0.,
                    "mode and absent obstacle plane");
        ok &= check(near(lead[0],-1.) && near(lead[1],0.) && near(lead[2],20.1+2.*1.975) &&
                    near(lead[4],2.) && near(lead[6],2.) && near(lead[7],1.975-k*preview.cfg.mpc.Ts),
                    "tightest approaching face before overlap, half-step age and moving actor");
        const double *slow_parallel = p+kFirstWitness+2*kWitnessSize;
        ok &= check(near(slow_parallel[0],0.) && near(slow_parallel[1],-1.),
                    "parallel slower traffic remains separated on a lateral face");
        ok &= check(near(parallel[0],0.) && near(parallel[1],1.) && near(parallel[6],1.),
                    "fifth-slot separation uses lateral face on parallel traffic");
    }

    Fixture origin;
    origin.obs.ego.x = -14.0;
    origin.actor(4, 0.0, 0.0, 0.0, 0.0);
    ok &= check(origin.run() == RP_OK && near(origin.diag[4].ttc, 1.0), "stationary fifth slot at origin");
    origin.obs.ego.x = -4.0;
    ok &= check(origin.run() == RP_OK && origin.diag[4].ttc == 0.0 && origin.diag[4].conflict == 1.0,
                "touching physical bumpers");
    origin.obs.ego.x = -3.9;
    ok &= check(origin.run() == RP_OK && origin.diag[4].ttc == 0.0, "already overlapping");
    origin.obs.agents[4].valid = 0;
    ok &= check(origin.run() == RP_OK && !origin.diag[4].valid && origin.diag[4].amplitude == 0.0,
                "empty slots have no amplitude");

    Fixture new_slot;
    new_slot.obs.t = .025;
    new_slot.actor(0, 20.0, 0.0, 0.0, 0.0);
    new_slot.snapshot_valid[0] = false;
    new_slot.p2.fill(std::numeric_limits<double>::quiet_NaN());
    ok &= check(new_slot.run() == RP_OK && near(new_slot.diag[0].ttc, 1.6), "new slot ignores stale cache");
    new_slot.snapshot_valid[0] = true;
    ok &= check(new_slot.run() == RP_ERR_DIVERGED && !new_slot.diag[0].valid, "nonfinite cached point rejected");

    Fixture margin;
    margin.actor(0, 0.0, 2.3, 10.0, 0.0);
    ok &= check(margin.run() == RP_OK && std::isinf(margin.diag[0].ttc), "physical width clearance");
    margin.options.d_enter = 2.5;
    ok &= check(margin.run() == RP_OK && margin.diag[0].ttc == 0.0, "explicit lateral margin");
    margin.options.t_ref = 0.0;
    ok &= check(margin.run() == RP_ERR_ARG, "invalid normalization time");

    // Verify the opt-in survives rp_reset and reaches stage zero of the real
    // controller, including a stationary vehicle whose entire P1 is (0,0).
    Fixture integration;
    integration.obs.ego.x = -14.;
    integration.actor(0, 0., 0., 0., 0.);
    rp_planner *raw = nullptr;
    if (!check(rp_create(&integration.cfg, &raw) == RP_OK && raw, "create planner")) return 1;
    std::unique_ptr<rp_planner, decltype(&rp_destroy)> planner(raw, rp_destroy);
    ok &= check(!last_conflict_amplitudes(*raw)[0].valid, "default instance diagnostics inactive");
    ok &= check(configure_conflict_amplitude(raw, integration.options) == RP_OK && rp_reset(raw) == RP_OK,
                "configure and reset");
    enable_barrier_activity(raw);
    rp_plan_output plan{};
    rp_ctrl_output ctrl{};
    rp_diag diag{};
    const rp_status result = rp_step(raw, &integration.obs, &plan, &ctrl, &diag);
    const auto &slot = last_conflict_amplitudes(*raw)[0];
    if (diag.solver_status == 0 && (integration.cfg.controller_mask & RP_CTRL_CBF))
        ok &= check(last_barrier_activity(*raw).valid && last_barrier_activity(*raw).min_slot == 0 &&
                    std::isfinite(last_barrier_activity(*raw).max_lower_dual), "summed barrier has solve evidence");
    ok &= check(result == RP_OK && slot.valid && near(slot.ttc, 1.0) &&
                near(diag.ctl_p0[2], integration.cfg.ctl.a_base + integration.options.gain * .75),
                "valid origin target supplied to MPC");

    // A bad waypoint after the MPC horizon is still an invalid P2.
    // The healthy ego state can run the independent brake without using it.
    auto &bad = integration.obs.pred[0];
    bad.valid = 1;
    bad.n = 61;
    bad.dt = .05;
    bad.x[58] = std::numeric_limits<double>::quiet_NaN();
    integration.obs.t = .05;
    const auto failed = rp_step(raw, &integration.obs, &plan, &ctrl, &diag);
    rp_control_state state{};
    rp_get_last_control_state(raw, &state);
    ok &= check(!last_barrier_activity(*raw).valid && std::isnan(last_barrier_activity(*raw).max_binding_dual),
                "failed frame cannot reuse prior barrier activity");
    ok &= check(failed == RP_ERR_DIVERGED && diag.solver_status == RP_SOLVER_NOT_RUN &&
                diag.solve_time_ms == 0. && diag.t_ctrl_ms > 0. && std::isnan(diag.rnorm_max) &&
                std::isnan(diag.slack) && !last_conflict_amplitudes(*raw)[0].valid,
                "invalid forecast has no solver, risk, slack or conflict samples");
    if (safety_stage() >= 3) {
        ok &= check(state.source == RP_CONTROL_FAULT_STOP && state.fault == RP_ERR_DIVERGED &&
                    ctrl.n == 5 && ctrl.u[1] < 0. &&
                    std::all_of(ctrl.u, ctrl.u + ctrl.n, [](double v) { return std::isfinite(v); }),
                    "invalid forecast commands a finite independent brake");
        integration.obs.t = .10;
        bad = {};
        const auto latched = rp_step(raw, &integration.obs, &plan, &ctrl, &diag);
        rp_get_last_control_state(raw, &state);
        ok &= check(latched == RP_ERR_DIVERGED && state.source == RP_CONTROL_FAULT_STOP &&
                    ctrl.n == 5 && diag.solver_status == RP_SOLVER_NOT_RUN && std::isnan(diag.slack) &&
                    last_conflict_amplitudes(*raw)[0].valid, "fault remains latched on healthy prediction");
    } else {
        ok &= check(ctrl.n == 0 && state.fault == RP_ERR_DIVERGED, "diagnostic stage rejects invalid input");
    }
    integration.obs.t = 0.;
    bad = {};
    ok &= check(rp_reset(raw) == RP_OK && rp_step(raw, &integration.obs, &plan, &ctrl, &diag) == RP_OK &&
                last_conflict_amplitudes(*raw)[0].valid, "reset clears fault and preserves selected amplitude");
    if (ok) std::puts("Conflict amplitude tests passed.");
    return ok ? 0 : 1;
}
