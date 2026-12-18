#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace rp_core {

// All bounds are discounted returns measured from the root (including the
// prefix). An unknown suffix can contribute at most zero. The caller enforces
// nonpositive feasible edge rewards, finite inputs and a nonnegative discount.
struct BoundedSearchResult {
    static constexpr double missing = -std::numeric_limits<double>::infinity();
    double lower = missing;
    double upper = 0.0;
    bool infeasible = false;
    bool numeric_error = false;
    bool first_action_proven = false;
    bool sequence_proven = false;
    int nodes = 0;
    int iterations = 0;
    int frozen = 0;
    int discovery_depth = 0; // number of edges chosen by search before the rollout
    long long proof_edges = 0; // additional edge evaluations; excluded from the Phase A node count
    bool proof_complete = false;
    bool proof_improved = false;
    std::array<double, 9> root_lower{}, root_upper{};
    std::array<int, 9> root_visits{}, root_failures{};
    // Diagnostic only: the discounted return at the first violated edge.
    std::array<double, 9> worst_failed_return{};
    std::array<std::vector<int>,9> audit_witness;
    std::vector<int> actions;
    std::vector<std::array<double, 4>> states;
};

namespace bounded_detail {
inline bool valid_transition(const std::array<double, 4>& state, bool failed, double prefix, double reward) {
    return std::all_of(state.begin(), state.end(), [](double x) { return std::isfinite(x); })
           && (failed || (std::isfinite(prefix) && reward <= 0.0));
}

struct Node {
    std::array<double, 4> state{};
    std::array<int, 9> child;
    int parent = -1, action = -1, depth = 0, visits = 0;
    int best_leaf = -1, discovery_depth = 0;
    double prefix = 0.0, upper = 0.0, lower = BoundedSearchResult::missing;

    Node() { child.fill(-1); }
};
} // namespace bounded_detail

// Each iteration chooses one untested edge, then evaluates a constant-action
// suffix. Materialize that suffix so every switch away from it remains open
// for future selection, while the precise edge that failed is never retried.
template <typename Edge>
BoundedSearchResult bounded_search(const double initial[4], int previous_action,
                                   const int* legal, int count, int horizon,
                                   int budget, double gamma, Edge&& edge) {
    using bounded_detail::Node;
    constexpr double missing = BoundedSearchResult::missing;
    BoundedSearchResult result;
    result.root_lower.fill(missing);
    result.root_upper.fill(missing);
    result.worst_failed_return.fill(std::numeric_limits<double>::infinity());
    // Compatibility: zero budget only evaluates the constant root baselines.
    const int limit = budget > 0 ? budget : count;
    std::vector<Node> tree(1);
    tree.reserve(1 + static_cast<size_t>(std::min(limit, 1024)) * horizon);
    std::copy_n(initial, 4, tree[0].state.begin());
    tree[0].action = previous_action;
    std::vector<double> discount(horizon, 1.0);
    for (int d = 1; d < horizon; ++d) discount[d] = discount[d - 1] * gamma;

    auto expand = [&](int parent, int action) {
        Node child;
        child.parent = parent;
        child.action = action;
        child.depth = tree[parent].depth + 1;
        bool failed = false;
        const double reward = edge(tree[parent].state.data(), action, tree[parent].action,
                                   child.depth, child.state.data(), failed);
        const int id = static_cast<int>(tree.size());
        child.prefix = tree[parent].prefix + discount[child.depth - 1] * reward;
        if (!bounded_detail::valid_transition(child.state, failed, child.prefix, reward)) {
            result.numeric_error = true;
            result.nodes = id;
            return -1;
        }
        child.upper = child.prefix;
        if (failed) {
            child.upper = missing;
            ++result.frozen;
        } else if (child.depth == horizon) {
            child.lower = child.prefix;
            child.best_leaf = id;
        }
        tree[parent].child[action] = id;
        tree.push_back(child);
        return id;
    };

    auto refresh = [&](int id) {
        auto& n = tree[id];
        n.upper = missing;
        n.lower = missing;
        n.best_leaf = -1;
        for (int k = 0; k < count; ++k) {
            const int child = n.child[legal[k]];
            if (child < 0) {
                n.upper = std::max(n.upper, n.prefix);
            } else {
                const auto& c = tree[child];
                n.upper = std::max(n.upper, c.upper);
                if (c.lower > n.lower) {
                    n.lower = c.lower;
                    n.best_leaf = c.best_leaf;
                }
            }
        }
    };

    for (int it = 0; it < limit; ++it) {
        int id = 0;
        int action = -1;
        if (it < count) {
            // Give each legal first action one complete baseline before ranking.
            action = legal[it];
        } else {
            if (tree[0].upper <= tree[0].lower) break;
            for (;;) {
                const auto& n = tree[id];
                double best_upper = missing;
                int fewest = std::numeric_limits<int>::max();
                action = -1;
                for (int k = 0; k < count; ++k) {
                    const int a = legal[k], c = n.child[a];
                    const double upper = c < 0 ? n.prefix : tree[c].upper;
                    if (upper <= tree[0].lower || (c >= 0 && upper <= tree[c].lower)) continue;
                    const int visits = c < 0 ? 0 : tree[c].visits;
                    if (upper > best_upper || (upper == best_upper && visits < fewest)) {
                        best_upper = upper;
                        fewest = visits;
                        action = a;
                    }
                }
                if (action < 0 || n.child[action] < 0) break;
                id = n.child[action];
            }
        }
        if (action < 0) break;
        const int discovery = tree[id].depth + 1;
        id = expand(id, action);
        while (id >= 0 && tree[id].upper != missing && tree[id].depth < horizon)
            id = expand(id, action);
        if (id < 0) return result;
        tree[id].discovery_depth = discovery;
        ++tree[id].visits;
        int first = tree[id].action;
        for (int p = tree[id].parent; p >= 0; p = tree[p].parent) {
            if (tree[p].depth == 1) first = tree[p].action;
            ++tree[p].visits;
            refresh(p);
        }
        if (tree[id].upper == missing) {
            ++result.root_failures[first];
            result.worst_failed_return[first] = std::min(result.worst_failed_return[first], tree[id].prefix);
        }
        ++result.iterations;
    }

    result.nodes = static_cast<int>(tree.size());
    result.upper = tree[0].upper;
    result.lower = tree[0].lower;
    result.infeasible = result.upper == missing;
    for (int k = 0; k < count; ++k) {
        const int a = legal[k], c = tree[0].child[a];
        result.root_upper[a] = c < 0 ? 0.0 : tree[c].upper;
        if (c >= 0) {
            result.root_lower[a] = tree[c].lower;
            if (tree[c].best_leaf >= 0) {
                result.audit_witness[a].resize(horizon);
                int id=tree[c].best_leaf;
                for(int d=horizon-1;d>=0;--d) {
                    result.audit_witness[a][d]=tree[id].action;
                    id=tree[id].parent;
                }
            }
            result.root_visits[a] = tree[c].visits;
        }
    }
    if (tree[0].best_leaf >= 0) {
        result.sequence_proven = result.upper <= result.lower;
        result.actions.resize(horizon);
        result.states.resize(horizon);
        int id = tree[0].best_leaf;
        result.discovery_depth = tree[id].discovery_depth;
        for (int d = horizon - 1; d >= 0; --d) {
            result.actions[d] = tree[id].action;
            result.states[d] = tree[id].state;
            id = tree[id].parent;
        }
        result.first_action_proven = true;
        for (int k = 0; k < count; ++k) {
            const int a = legal[k];
            if (a != result.actions.front() && result.root_upper[a] > result.lower)
                result.first_action_proven = false;
        }
    }
    return result;
}
} // namespace rp_core
