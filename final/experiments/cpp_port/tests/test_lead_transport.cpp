#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

extern "C" {
#include "acados_solver_cbf_mpc_model.h"
#include "cbf_mpc_model_constraints/cbf_mpc_model_constraints.h"
}

#if CBF_MPC_MODEL_NP == 40
#include "lead_transport.hpp"

namespace {
struct Sample {
    double x[11] = {10., .3, 0., 9.};
    double p[40]{};
    double speed[5]{};

    explicit Sample(int lead) {
        for (int i = 0; i < 5; ++i) p[4*i + 3] = 3.;
        p[21] = .25;
        p[22] = .2;
        p[23] = .2;
        p[25] = 1.;
        p[27] = 2.345;
        p[28] = .925;
        p[34] = 2.2;
        p[4*lead] = 22.;
        p[4*lead + 2] = 1.7;
        p[4*lead + 3] = 3.2;
        speed[lead] = x[3];
    }
};

bool close(double actual, double expected, const char *what, double tol = 1.e-8) {
    if (std::abs(actual - expected) <= tol) return true;
    std::fprintf(stderr, "%s: got %.14g, expected %.14g\n", what, actual, expected);
    return false;
}

// Direct generated calls, independent of the controller's transport hook.
struct RiskRow { double value, dx, dy; };
bool generated(const Sample &s, bool initial, RiskRow &result) {
    const double u[5]{};
    const double *args[] = {s.x, u, nullptr, s.p};
    double h[12]{}, hj[12]{}, jac[16*12]{};
    double *out[] = {h}, *out_jac[] = {hj, jac, nullptr};
    const auto fun = initial ? cbf_mpc_model_constr_h_0_fun : cbf_mpc_model_constr_h_fun;
    const auto fun_jac = initial ? cbf_mpc_model_constr_h_0_fun_jac_uxt_zt
                                 : cbf_mpc_model_constr_h_fun_jac_uxt_zt;
    const auto *sp = initial ? cbf_mpc_model_constr_h_0_fun_jac_uxt_zt_sparsity_out(1)
                             : cbf_mpc_model_constr_h_fun_jac_uxt_zt_sparsity_out(1);
    // The transposed [u;x] Jacobian stores the five entries of column 2 at 8..12.
    if (sp[0] != 16 || sp[1] != 12 || sp[4] != 8 || sp[5] != 13) return false;
    for (int j = 0; j < 5; ++j)
        if (sp[2+13+8+j] != 5+j) return false;
    if (fun(args, out, nullptr, nullptr, nullptr) ||
        fun_jac(args, out_jac, nullptr, nullptr, nullptr) ||
        !close(h[2], hj[2], "generated risk residual", 1.e-11)) return false;
    result = {h[2], jac[8], jac[9]};
    return true;
}

bool equal_speed(bool initial) {
    Sample s(0);
    const auto correction = rp_core::lead_transport(s.x, s.p, s.speed);
    RiskRow moving{}, stationary{};
    if (!generated(s, initial, moving)) return false;
    s.x[3] = 0.;
    if (!generated(s, initial, stationary)) return false;
    return correction.value > 0. &&
           close(moving.value + correction.value, stationary.value, "equal-speed residual", 1.e-10) &&
           close(moving.dx + correction.dx, stationary.dx, "equal-speed dx", 1.e-10) &&
           close(moving.dy + correction.dy, stationary.dy, "equal-speed dy", 1.e-10);
}

bool mixed_kernels(bool initial) {
    constexpr int lead = 3;
    Sample s(lead);
    s.p[35 + lead] = .25;
    // A rotated neighbour contributes to the normalization and its derivatives.
    s.p[16] = 6.;
    s.p[17] = .55;
    s.p[18] = .8;
    s.p[19] = 2.4;
    s.p[29 + 4] = .24;
    s.p[35 + 4] = .4;
    const auto c = rp_core::lead_transport(s.x, s.p, s.speed);
    // At zero ego speed and unit gamma the generated row equals the barrier.
    // Move only the lead to obtain its explicit time derivative and mixed partials.
    Sample before = s, after = s;
    before.x[3] = after.x[3] = 0.;
    before.p[21] = after.p[21] = 1.;
    constexpr double dt = 1.e-4;
    before.p[4*lead] -= dt * s.speed[lead];
    after.p[4*lead] += dt * s.speed[lead];
    RiskRow lo{}, hi{};
    if (!generated(before, initial, lo) || !generated(after, initial, hi)) return false;
    if (!close(c.value, (hi.value-lo.value)/(2.*dt), "moving-center derivative") ||
        !close(c.dx, (hi.dx-lo.dx)/(2.*dt), "moving-center mixed dx") ||
        !close(c.dy, (hi.dy-lo.dy)/(2.*dt), "moving-center mixed dy")) return false;
    for (int j = 0; j < 2; ++j) {
        constexpr double eps = 1.e-5;
        before = after = s;
        before.x[j] -= eps;
        after.x[j] += eps;
        const double a = rp_core::lead_transport(before.x, s.p, s.speed).value;
        const double b = rp_core::lead_transport(after.x, s.p, s.speed).value;
        if (!close(j ? c.dy : c.dx, (b-a)/(2.*eps), "spatial finite difference")) return false;
    }
    return true;
}

bool zero(const Sample &s, const char *what) {
    const auto c = rp_core::lead_transport(s.x, s.p, s.speed);
    return close(c.value, 0., what, 1.e-13) && close(c.dx, 0., what, 1.e-13) &&
           close(c.dy, 0., what, 1.e-13);
}

// Bind only the first and last nonterminal stage of a synthetic capsule.
// This exercises the actual wrappers without creating or solving an OCP.
bool scope_bindings() {
    constexpr int n = CBF_MPC_MODEL_N;
    cbf_mpc_model_solver_capsule cap{};
    external_function_param_casadi fun[n-1]{}, jac[n-1]{};
    cap.nl_constr_h_fun = fun;
    cap.nl_constr_h_fun_jac = jac;
    external_function_param_casadi *f[] = {
        &cap.nl_constr_h_0_fun, &cap.nl_constr_h_0_fun_jac, &fun[n-2], &jac[n-2]
    };
    const auto original = std::array<decltype(fun[0].casadi_fun), 4>{
        cbf_mpc_model_constr_h_0_fun, cbf_mpc_model_constr_h_0_fun_jac_uxt_zt,
        cbf_mpc_model_constr_h_fun, cbf_mpc_model_constr_h_fun_jac_uxt_zt
    };
    Sample samples[] = {Sample(0), Sample(3)};
    samples[1].speed[3] = 4.;
    double params[40*n]{}, *args[4][4]{};
    rp_core::LeadMotion motion{};
    for (int j = 0; j < 4; ++j) {
        auto &s = samples[j/2];
        const int k = j < 2 ? 0 : n-1;
        std::copy_n(s.p, 40, params+40*k);
        std::copy_n(s.speed, 5, motion[k].data());
        args[j][3] = s.p;
        f[j]->args = args[j];
        f[j]->casadi_fun = original[j];
    }
    {
        rp_core::LeadTransportScope scope(&cap, params, motion);
        if (fun[0].casadi_fun || jac[0].casadi_fun) return false;
        for (int j = 0; j < 4; ++j) {
            const auto &s = samples[j/2];
            const auto term = rp_core::lead_transport(s.x, s.p, s.speed);
            const double u[5]{};
            const double *a[] = {s.x, u, nullptr, f[j]->args[3]};
            double h[12]{}, g[50]{}, h_ref[12]{}, g_ref[50]{};
            double *out[] = {h, g, nullptr}, *ref[] = {h_ref, g_ref, nullptr};
            if (a[3] == s.p || !std::equal(s.p, s.p+40, a[3])) return false;
            if (original[j](a, ref, nullptr, nullptr, nullptr) ||
                f[j]->casadi_fun(a, out, nullptr, nullptr, nullptr)) return false;
            h_ref[2] += term.value;
            if (j % 2) {
                g_ref[8] += term.dx;
                g_ref[9] += term.dy;
            }
            if (!std::equal(h, h+12, h_ref) || !std::equal(g, g+50, g_ref)) return false;
        }
    }
    for (int j = 0; j < 4; ++j)
        if (f[j]->args[3] != samples[j/2].p || f[j]->casadi_fun != original[j]) return false;
    return true;
}
} // namespace
#endif

int main() {
#if CBF_MPC_MODEL_NP == 40
    for (bool initial : {true, false}) {
        if (!equal_speed(initial)) return 1;
        if (!mixed_kernels(initial)) return 2;
    }
    Sample s(0);
    s.speed[0] = 0.;
    if (!zero(s, "stationary lead")) return 3;
    s.speed[0] = 9.;
    s.x[1] = s.p[34];
    if (!zero(s, "support boundary")) return 4;
    s.x[1] += .1;
    if (!zero(s, "outside support")) return 5;
    s.x[1] = .3;
    s.p[2] = 0.;
    if (!zero(s, "zero amplitude")) return 6;
    s.p[2] = 1.e6;
    if (!zero(s, "saturated total risk")) return 7;
    if (!scope_bindings()) return 8;
    using rp_core::lead_translation_weight;
    if (!close(lead_translation_weight(.02, -.05), 1., "full transport") ||
        !close(lead_translation_weight(-.06, .02), .896, "first endpoint") ||
        !close(lead_translation_weight(.03, .075), .5, "midpoint") ||
        !close(lead_translation_weight(-.08, -.09), .104, "second endpoint") ||
        !close(lead_translation_weight(.10, 0.), 0., "drift cutoff") ||
        !close(lead_translation_weight(0., NAN), 0., "invalid forecast")) return 9;
    std::puts("NP40 lead translation, normalization and risk Jacobian checks passed.");
#endif
    return 0;
}
