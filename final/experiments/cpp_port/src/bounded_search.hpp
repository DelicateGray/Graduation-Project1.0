#pragma once
#include "mcts_state.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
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
    std::array<double, 9> root_mean{};
    std::array<int, 9> root_visits{}, root_failures{};
    // Diagnostic only: the discounted return at the first violated edge.
    std::array<double, 9> worst_failed_return{};
    // Best complete witness for bound pruning and the optional DFS certificate.
    std::vector<int> actions;
    std::vector<MctsState> states;
    // The UCT decision can differ from the maximum-return witness.
    struct Recommendation {
        std::vector<int> actions;
        std::vector<MctsState> states;
        double value = missing;
    } recommendation;
};

namespace bounded_detail {
inline bool valid_transition(const MctsState& state, bool failed, double prefix, double reward) {
    return std::isfinite(state.off_center_distance) &&
           std::all_of(state.pose.begin(), state.pose.end(), [](double x) { return std::isfinite(x); })
           && std::isfinite(prefix) && std::isfinite(reward) && (failed || reward <= 0.0);
}

struct Node {
    MctsState state{};
    std::array<int, 9> child;
    int parent = -1, action = -1, depth = 0, visits = 0, samples = 0;
    int best_leaf = -1, discovery_depth = 0;
    bool failed = false;
    unsigned allowed = 0;
    double reward = 0.0, mean = 0.0;
    double prefix = 0.0, upper = 0.0, lower = BoundedSearchResult::missing;

    Node() { child.fill(-1); }
    bool permits(int a) const { return (allowed & (1u << a)) != 0; }
};

struct AllActionsAllowed {
    bool operator()(const MctsState&, int) const { return true; }
};

// A closed branch may contain the best path, so equality remains admissible
// for output. A strictly dominated sibling cannot return as a recommendation.
inline int recommended_child(const std::vector<Node>& tree, int id, const int* legal, int count) {
    const auto eligible = [&](int c) {
        return c >= 0 && tree[c].visits > 0 && tree[c].best_leaf >= 0 &&
               tree[c].upper >= tree[id].lower;
    };
    double highest = BoundedSearchResult::missing;
    for (int k = 0; k < count; ++k) {
        const int c = tree[id].child[legal[k]];
        if (eligible(c)) highest = std::max(highest, tree[c].mean);
    }
    int best = -1;
    for (int k = 0; k < count; ++k) {
        const int c = tree[id].child[legal[k]];
        if (eligible(c) && tree[c].mean >= highest - 1e-9 &&
            (best < 0 || tree[c].visits > tree[best].visits))
            best = c;
    }
    return best;
}

template <typename TreeNode>
inline void copy_path(const std::vector<TreeNode>& tree, int leaf, std::vector<int>& actions,
                      std::vector<MctsState>& states) {
    actions.resize(tree[leaf].depth);
    states.resize(tree[leaf].depth);
    for (int id = leaf; tree[id].parent >= 0; id = tree[id].parent) {
        const int i = tree[id].depth - 1;
        actions[i] = tree[id].action;
        states[i] = tree[id].state;
    }
}
} // namespace bounded_detail

// Expand one UCT child per iteration. Cache the constant-action rollout too:
// its exact failed edge stays frozen, but its cached edges do not get UCT visits.
template <typename Edge, typename Allowed = bounded_detail::AllActionsAllowed>
BoundedSearchResult bounded_search(const MctsState& initial, int previous_action,
                                   const int* legal, int count, int horizon,
                                   int budget, double gamma, double c_uct, double uct_scale,
                                   std::mt19937& rng, Edge&& edge, Allowed allowed = {}) {
    using bounded_detail::Node;
    constexpr double missing = BoundedSearchResult::missing;
    BoundedSearchResult result;
    result.root_lower.fill(missing);
    result.root_upper.fill(missing);
    result.worst_failed_return.fill(std::numeric_limits<double>::infinity());
    // Exclude known illegal transitions before UCT samples an action. They
    // contribute neither an artificial collision penalty nor a visit.
    auto set_allowed = [&](Node& node) {
        int available = 0;
        for (int k = 0; k < count; ++k) {
            const int a = legal[k];
            if (allowed(node.state, a)) {
                node.allowed |= 1u << a;
                ++available;
            }
        }
        if (!available) node.upper = missing;
        return available;
    };
    const double scale = std::fabs(uct_scale) > 1e-12 ? uct_scale : 1.0;
    std::vector<Node> tree(1);
    tree[0].state = initial;
    tree[0].action = previous_action;
    const int root_count = set_allowed(tree[0]);
    // Zero budget compares only the constant-action root baselines.
    const int limit = budget > 0 ? budget : root_count;
    tree.reserve(1 + static_cast<size_t>(std::min(limit, 1024)) * horizon);
    std::vector<double> discount(horizon, 1.0);
    for (int d = 1; d < horizon; ++d) discount[d] = discount[d - 1] * gamma;

    auto evaluate = [&](int parent, int action) {
        const int cached = tree[parent].child[action];
        if (cached >= 0) return cached;
        Node child;
        child.parent = parent;
        child.action = action;
        child.depth = tree[parent].depth + 1;
        child.reward = edge(tree[parent].state, action, tree[parent].action,
                            child.depth, child.state, child.failed);
        const int id = static_cast<int>(tree.size());
        child.prefix = tree[parent].prefix + discount[child.depth - 1] * child.reward;
        if (!bounded_detail::valid_transition(child.state, child.failed, child.prefix, child.reward)) {
            result.numeric_error = true;
            result.nodes = id;
            return -1;
        }
        child.upper = child.prefix;
        if (child.failed) {
            child.upper = missing;
            ++result.frozen;
        } else if (child.depth == horizon) {
            child.lower = child.prefix;
            child.best_leaf = id;
        } else {
            set_allowed(child);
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
            if (!n.permits(legal[k])) continue;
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

    auto select_action = [&](int id, bool root_baseline) {
        const auto& node = tree[id];
        std::array<int, 9> unvisited{};
        int n_unvisited = 0, best = -1;
        double best_score = missing;
        const double log_visits = std::log(std::max(1, node.visits));
        for (int k = 0; k < count; ++k) {
            const int a = legal[k], c = node.child[a];
            if (!node.permits(a)) continue;
            const double upper = c < 0 ? node.prefix : tree[c].upper;
            if (!root_baseline && (upper <= tree[0].lower || (c >= 0 && upper <= tree[c].lower)))
                continue;
            if (c < 0 || !tree[c].visits) {
                unvisited[n_unvisited++] = a;
            } else if (!root_baseline) {
                const double score = tree[c].mean / scale + c_uct * std::sqrt(log_visits / tree[c].visits);
                if (best < 0 || score > best_score) {
                    best_score = score;
                    best = a;
                }
            }
        }
        if (!n_unvisited) return best;
        if (budget == 0) return unvisited[0];
        return unvisited[std::uniform_int_distribution<int>(0, n_unvisited - 1)(rng)];
    };

    for (int it = 0; it < limit; ++it) {
        if (it >= root_count && tree[0].upper <= tree[0].lower) break;
        int id = 0;
        do {
            const int a = select_action(id, id == 0 && it < root_count);
            if (a < 0) break;
            id = evaluate(id, a);
            if (id < 0) return result;
        } while (tree[id].visits > 0);
        if (id == 0) break;

        const int expanded = id;
        const int action = tree[id].action;
        double tail_return = 0.0, tail_discount = 1.0;
        while (!tree[id].failed && tree[id].depth < horizon && tree[id].permits(action)) {
            id = evaluate(id, action);
            if (id < 0) return result;
            tail_return += tail_discount * tree[id].reward;
            tail_discount *= gamma;
        }
        if (!tree[id].discovery_depth) tree[id].discovery_depth = tree[expanded].depth;
        for (int p = tree[id].parent; p >= 0; p = tree[p].parent) refresh(p);

        int first = action;
        // A partial rollout cut short by the action mask has no scored return.
        // It still counts as a tree visit and leaves alternative suffixes open.
        const bool scored = tree[id].failed || tree[id].depth == horizon;
        for (int p = expanded; p != 0; p = tree[p].parent) {
            auto& node = tree[p];
            ++node.visits;
            if (scored) {
                tail_return = node.reward + gamma * tail_return;
                node.mean += (tail_return - node.mean) / ++node.samples;
                if (!std::isfinite(node.mean)) {
                    result.numeric_error = true;
                    return result;
                }
            }
            first = node.action;
        }
        ++tree[0].visits;
        if (tree[id].failed) {
            ++result.root_failures[first];
            result.worst_failed_return[first] = std::min(result.worst_failed_return[first], tree[id].prefix);
        }
        ++result.iterations;
    }

    // Extract the original mean/visits policy. At the frontier greedily
    // complete by immediate reward, keeping a verified suffix if a greedy
    // choice runs into a dead end. New evaluations share the frozen-edge cache.
    if (tree[0].best_leaf >= 0) {
        int id = 0, fallback = tree[0].best_leaf;
        int policy_depth = 0;
        while (tree[id].depth < horizon) {
            if (tree[id].best_leaf >= 0) fallback = tree[id].best_leaf;
            int next = bounded_detail::recommended_child(tree, id, legal, count);
            if (next >= 0) policy_depth = tree[next].depth;
            if (next < 0 && budget > 0) {
                for (int k = 0; k < count; ++k) {
                    if (!tree[id].permits(legal[k])) continue;
                    int c = tree[id].child[legal[k]];
                    if (c < 0) {
                        if (tree[id].prefix <= tree[0].lower) continue;
                        c = evaluate(id, legal[k]);
                        if (c < 0) return result;
                        if (tree[c].depth == horizon) tree[c].discovery_depth = policy_depth;
                    }
                    if (tree[c].upper < tree[id].lower ||
                        (tree[c].best_leaf < 0 && tree[c].upper <= tree[0].lower)) continue;
                    if (next < 0 || tree[c].reward > tree[next].reward) next = c;
                }
                refresh(id);
            }
            if (next < 0) break;
            id = next;
        }
        const int leaf = tree[id].depth == horizon ? id : fallback;
        for (int p = tree[id].parent; p >= 0; p = tree[p].parent) refresh(p);
        bounded_detail::copy_path(tree, leaf, result.recommendation.actions, result.recommendation.states);
        result.recommendation.value = tree[leaf].prefix;
    }

    result.nodes = static_cast<int>(tree.size());
    result.upper = tree[0].upper;
    result.lower = tree[0].lower;
    result.infeasible = result.upper == missing;
    for (int k = 0; k < count; ++k) {
        const int a = legal[k], c = tree[0].child[a];
        if (!tree[0].permits(a)) continue;
        result.root_upper[a] = c < 0 ? 0.0 : tree[c].upper;
        if (c >= 0) {
            result.root_lower[a] = tree[c].lower;
            result.root_visits[a] = tree[c].visits;
            result.root_mean[a] = tree[c].mean;
        }
    }
    if (tree[0].best_leaf >= 0) {
        result.sequence_proven = result.upper <= result.lower;
        const int id = tree[0].best_leaf;
        result.discovery_depth = tree[id].discovery_depth;
        bounded_detail::copy_path(tree, id, result.actions, result.states);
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
