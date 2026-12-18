#pragma once

#include <algorithm>
#include <array>
#include <cmath>

extern "C" {
#include "acados_solver_cbf_mpc_model.h"
#include "cbf_mpc_model_constraints/cbf_mpc_model_constraints.h"
}

namespace rp_core {

// A noisy far prediction must not turn off the transport term near the
// measured state. Each velocity belongs to one pair of adjacent knots.
inline double lead_translation_weight(double lateral0, double lateral1) {
    if (!std::isfinite(lateral0) || !std::isfinite(lateral1)) return 0.;
    const double drift = std::max(std::abs(lateral0), std::abs(lateral1));
    constexpr double full_m = .05, zero_m = .10;
    if (drift <= full_m) return 1.;
    if (drift >= zero_m) return 0.;
    const double z = (zero_m - drift) / (zero_m - full_m);
    return z*z*(3. - 2.*z);
}

struct LeadTransport {
    double value = 0., dx = 0., dy = 0.;
};

// NP40: the compact kernel centre translates along the straight road.
// Freeze the node's yaw, amplitude and radii just as in its spatial gradient.
// h = threshold - R/(1+R). Other actors contribute to the same denominator.
inline LeadTransport lead_transport(const double *x, const double *p, const double *speed) {
    double sum = 0., gx = 0., gy = 0.;
    double drift = 0., tx = 0., ty = 0.;
    for (int i = 0; i < 5; ++i) {
        const double *a = p + 4*i;
        if (a[2] == 0.) continue;
        const double radius = p[34] + p[35+i];
        const double c = std::cos(p[29+i]), s = std::sin(p[29+i]);
        const double rx = x[0] - a[0], ry = x[1] - a[1];
        const double u = c*rx + s*ry, v = -s*rx + c*ry;
        if (std::abs(v) >= radius) continue;
        const double inv_l2 = 1. / (25. * a[3] * a[3]);
        const double inv_r2 = 1. / (radius * radius);
        const double b = 1. - v*v*inv_r2;
        const double w = a[2] * std::exp(-.5*u*u*inv_l2);
        const double risk = w*b*b*b;
        const double gu = -risk*u*inv_l2;
        const double gv = -6.*w*b*b*v*inv_r2;
        sum += risk;
        gx += c*gu - s*gv;
        gy += s*gu + c*gv;
        if (!speed[i]) continue;
        const double huu = (u*u*inv_l2 - 1.) * risk*inv_l2;
        const double huv = -u*inv_l2*gv;
        const double hvv = -6.*w*b*inv_r2*(1. - 5.*v*v*inv_r2);
        drift += speed[i]*(c*gu - s*gv);
        tx += speed[i]*(c*c*huu - 2.*s*c*huv + s*s*hvv);
        ty += speed[i]*(s*c*(huu-hvv) + (c*c-s*s)*huv);
    }
    if (sum <= 0. || sum >= 1.e4) return {};
    const double d = 1. / (1. + sum);
    return {drift*d*d, (tx - 2.*drift*gx*d)*d*d, (ty - 2.*drift*gy*d)*d*d};
}

using LeadSpeeds = std::array<double, 5>;
using LeadMotion = std::array<LeadSpeeds, CBF_MPC_MODEL_N>;

#if CBF_MPC_MODEL_NP == 40
// CasADi stores the transposed constraint Jacobian in compressed columns.
// Refuse a re-export with a different layout rather than updating other rows.
inline bool lead_transport_layout_valid() {
    static_assert(CBF_MPC_MODEL_NX == 11 && CBF_MPC_MODEL_NU == 5 && CBF_MPC_MODEL_NH == 12,
                  "Unexpected NP40 constraint layout");
    for (const int *sp : {cbf_mpc_model_constr_h_0_fun_jac_uxt_zt_sparsity_out(1),
                          cbf_mpc_model_constr_h_fun_jac_uxt_zt_sparsity_out(1)}) {
        if (!sp || sp[0] != 16 || sp[1] != 12 || sp[4] != 8 || sp[5] < 10) return false;
        const int *rows = sp + 3 + sp[1];
        if (rows[8] != 5 || rows[9] != 6) return false;
    }
    return true;
}

// The generated function sees exactly its original parameter prefix. During
// a solve only, the two constraint callbacks share a private copy followed
// by the five centre speeds. No input of the cost or dynamics is repurposed.
class LeadTransportScope {
    using External = external_function_param_casadi;
    using Callback = decltype(External::casadi_fun);
    struct Binding {
        External *fn;
        Callback original;
        double *params;
    };
    std::array<Binding, 2*CBF_MPC_MODEL_N> saved_;
    double data_[CBF_MPC_MODEL_N][45];
    int count_ = 0;
    template<bool Initial, bool Jacobian>
    static int evaluate(const double **a, double **out, int *iw, double *w, void *mem) {
        auto original = Jacobian
            ? (Initial ? cbf_mpc_model_constr_h_0_fun_jac_uxt_zt : cbf_mpc_model_constr_h_fun_jac_uxt_zt)
            : (Initial ? cbf_mpc_model_constr_h_0_fun : cbf_mpc_model_constr_h_fun);
        const int status = original(a, out, iw, w, mem);
        if (status) return status;
        const auto term = lead_transport(a[0], a[3], a[3] + 40);
        if (out[0]) out[0][2] += term.value;
        if (Jacobian && out[1]) {
            // In the exported CSC layout, X and Y start risk column 2.
            out[1][8] += term.dx;
            out[1][9] += term.dy;
        }
        return 0;
    }
    void bind(External &f, Callback fn, int k) {
        saved_[count_++] = {&f, f.casadi_fun, f.args[3]};
        f.args[3] = data_[k];
        f.casadi_fun = fn;
    }
public:
    LeadTransportScope(cbf_mpc_model_solver_capsule *cap, const double *params, const LeadMotion &motion) {
        for (int k = 0; k < CBF_MPC_MODEL_N; ++k) {
            if (motion[k] == LeadSpeeds{}) continue;
            std::copy_n(params + 40*k, 40, data_[k]);
            std::copy_n(motion[k].data(), 5, data_[k]+40);
            if (k == 0) {
                bind(cap->nl_constr_h_0_fun, evaluate<true,false>, k);
                bind(cap->nl_constr_h_0_fun_jac, evaluate<true,true>, k);
            } else {
                bind(cap->nl_constr_h_fun[k-1], evaluate<false,false>, k);
                bind(cap->nl_constr_h_fun_jac[k-1], evaluate<false,true>, k);
            }
        }
    }
    ~LeadTransportScope() {
        for (int i = 0; i < count_; ++i) {
            const auto &b = saved_[i];
            b.fn->args[3] = b.params;
            b.fn->casadi_fun = b.original;
        }
    }
    LeadTransportScope(const LeadTransportScope &) = delete;
    LeadTransportScope &operator=(const LeadTransportScope &) = delete;
};
#endif
} // namespace rp_core
