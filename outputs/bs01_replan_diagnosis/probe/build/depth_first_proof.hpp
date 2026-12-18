#pragma once

#include "bounded_search.hpp"

namespace rp_core {

// Complete a finite-tree certificate using the same edge model and legal actions as Phase A.
// A prefix bounds all its descendants because no feasible discounted edge adds positive return.
template <typename Edge>
void depth_first_proof(BoundedSearchResult& result, const double initial[4], int previous_action,
                       const int* legal, int count, int horizon, long long edge_budget, double gamma,
                       Edge&& edge) {
    if (edge_budget <= 0 || result.sequence_proven || result.infeasible || result.numeric_error) return;

    double best = result.lower;
    std::vector<int> path(horizon), best_path;
    std::vector<std::array<double, 4>> states(horizon), best_states;
    std::vector<double> discount(horizon, 1.0);
    for (int d = 1; d < horizon; ++d) discount[d] = discount[d - 1] * gamma;
    bool exhausted = false;

    auto visit = [&](auto&& self, const double* current, int prev, int depth, double prefix) -> void {
        if (prefix <= best) return; // equal-value sequences leave the incumbent witness untouched
        if (depth == horizon) {
            best = prefix;
            best_path = path;
            best_states = states;
            return;
        }
        for (int k = 0; k < count; ++k) {
            if (prefix <= best) return; // a previous sibling may have reached this upper bound
            if (result.proof_edges == edge_budget) {
                exhausted = true; // a necessary edge was left untested
                return;
            }
            const int a = legal[k];
            std::array<double, 4> next{};
            bool failed = false;
            const double reward = edge(current, a, prev, depth + 1, next.data(), failed);
            ++result.proof_edges;
            const double child_prefix = prefix + discount[depth] * reward;
            if (!bounded_detail::valid_transition(next, failed, child_prefix, reward)) {
                result.numeric_error = true;
                return;
            }
            if (failed) continue;
            path[depth] = a;
            states[depth] = next;
            self(self, next.data(), a, depth + 1, child_prefix);
            if (exhausted || result.numeric_error) return;
        }
    };
    visit(visit, initial, previous_action, 0, 0.0);
    if (result.numeric_error) {
        result.first_action_proven = false;
        return;
    }

    if (best > result.lower) {
        result.proof_improved = true;
        result.lower = best;
        result.actions.swap(best_path);
        result.states.swap(best_states);
        result.root_lower[result.actions.front()] = best;
        result.audit_witness[result.actions.front()]=result.actions;
        result.discovery_depth = horizon;
    }
    result.proof_complete = !exhausted;
    if (result.proof_complete) {
        result.upper = result.lower;
        result.infeasible = result.actions.empty();
        result.sequence_proven = !result.infeasible;
        // A global certificate also tightens every admissible first-action upper bound.
        for (int k = 0; k < count; ++k) {
            const int a = legal[k];
            result.root_upper[a] = std::min(result.root_upper[a], result.upper);
        }
    }
    // On interruption, all Phase A upper bounds still hold. An improved witness can
    // also establish the optimality of its first action without certifying its full sequence.
    result.first_action_proven = !result.actions.empty();
    for (int k = 0; k < count && result.first_action_proven; ++k) {
        const int a = legal[k];
        if (a != result.actions.front() && result.root_upper[a] > result.lower)
            result.first_action_proven = false;
    }
}

} // namespace rp_core
