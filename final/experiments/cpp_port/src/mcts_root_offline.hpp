#pragma once
#include "mcts_state.hpp"

// Compiled only into evaluate_mcts_root. The real-time library never runs beam search.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

namespace rp_core {

inline bool mcts_offline_frame_selected(double t) {
    const char *requested = std::getenv("RP_MCTS_OFFLINE_TIMES");
    if (!requested || !*requested) return true;
    while (*requested) {
        char *end = nullptr;
        const double selected = std::strtod(requested, &end);
        if (end == requested) return false;
        if (std::fabs(t - selected) < 1e-6) return true;
        requested = end;
        while (*requested == ',' || *requested == ' ') ++requested;
    }
    return false;
}

// All values below are discounted from the same root. Only complete,
// collision-free, in-road paths are feasible witnesses.
template <typename Edge>
void evaluate_mcts_roots_offline(double t, int lane, int last_action, bool locked,
                                 int horizon, const int *legal, int n_legal,
                                 const MctsState& initial, double gamma,
                                 const std::vector<int>& chosen, double decision_value,
                                 bool proven_infeasible, double y_end,
                                 Edge &&edge) {
    if (!mcts_offline_frame_selected(t) || horizon < 1 || n_legal < 1) return;
    const double neg_inf = -std::numeric_limits<double>::infinity();
    const auto now = std::chrono::steady_clock::now;
    const auto start = now();
    struct Prefix {
        MctsState state{};
        double value = 0;
        int prev = -1;
    };
    Prefix root;
    root.state = initial;
    root.prev = last_action;
    std::vector<double> discount(horizon + 1, 1.0);
    for (int d = 2; d <= horizon; ++d) discount[d] = discount[d - 1] * gamma;
    auto extend = [&](const Prefix &p, int a, int d, Prefix &child) {
        bool term = false;
        child.prev = a;
        const double r = edge(p.state, a, p.prev, d, child.state, term);
        child.value = p.value + discount[d] * r;
        return !term;
    };

    auto replay_value = [&](const std::vector<int>& actions) {
        if (static_cast<int>(actions.size()) != horizon) return neg_inf;
        Prefix current = root;
        for (int d = 1; d <= horizon; ++d) {
            const int a = actions[d - 1];
            Prefix child;
            if (std::find(legal, legal + n_legal, a) == legal + n_legal ||
                !extend(current, a, d, child)) return neg_inf;
            current = child;
        }
        return current.value;
    };
    const double decision_replay = replay_value(chosen);

    constexpr size_t width = 50;
    double beam_value = neg_inf;
    int beam_action = -1;
    for (int i = 0; i < n_legal; ++i) {
        Prefix first;
        if (!extend(root, legal[i], 1, first)) continue;
        std::vector<Prefix> current{first}, next;
        next.reserve(width * static_cast<size_t>(n_legal));
        for (int d = 2; d <= horizon && !current.empty(); ++d) {
            next.clear();
            for (const Prefix &p : current) {
                for (int k = 0; k < n_legal; ++k) {
                    Prefix child;
                    if (extend(p, legal[k], d, child)) next.push_back(child);
                }
            }
            std::stable_sort(next.begin(), next.end(), [](const Prefix &a, const Prefix &b) {
                return a.value > b.value;
            });
            if (next.size() > width) next.resize(width);
            current.swap(next);
        }
        if (!current.empty() && current.front().value > beam_value) {
            beam_value = current.front().value;
            beam_action = legal[i];
        }
    }
    const auto beam_done = now();

    // Independent exhaustive DFS with sound branch-and-bound cuts: future
    // rewards are nonpositive in the admitted planner configuration. A beam
    // witness is a valid incumbent even when beam search discarded an optimum.
    double exact = beam_value;
    int exact_action = beam_action;
    long long dfs_edges = 0;
    auto dfs = [&](auto &&self, const Prefix &p, int depth, int first) -> void {
        if (p.value <= exact) return;
        if (depth == horizon) {
            exact = p.value;
            exact_action = first;
            return;
        }
        for (int i = 0; i < n_legal; ++i) {
            Prefix child;
            ++dfs_edges;
            if (extend(p, legal[i], depth + 1, child))
                self(self, child, depth + 1, depth == 0 ? legal[i] : first);
        }
    };
    dfs(dfs, root, 0, -1);
    const double beam_ms = std::chrono::duration<double, std::milli>(beam_done - start).count();
    const double dfs_ms = std::chrono::duration<double, std::milli>(now() - beam_done).count();
    std::fprintf(stderr,
        "[OFFLINE_ROOT] version=4 t=%.3f lane=%d last=%d locked=%d H=%d "
        "sample_action=%d sample_n=%d sample_J=%.17g sample_y_end=%.12g "
        "replay_ok=%d replay_J=%.17g proven_infeasible=%d "
        "beam_action=%d beam_J=%.17g exact_action=%d exact_J=%.17g "
        "dfs_edges=%lld beam_ms=%.3f dfs_ms=%.3f\n",
        t, lane, last_action, locked ? 1 : 0, horizon, chosen.empty() ? -1 : chosen.front(),
        static_cast<int>(chosen.size()), decision_value, y_end, std::isfinite(decision_replay) ? 1 : 0, decision_replay,
        proven_infeasible ? 1 : 0, beam_action, beam_value, exact_action, exact,
        dfs_edges, beam_ms, dfs_ms);
}

} // namespace rp_core
