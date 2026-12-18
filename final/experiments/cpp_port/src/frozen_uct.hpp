#pragma once

#include "depth_first_proof.hpp"
#include "mcts_state.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace rp_core {

struct FrozenUctResult {
    std::vector<int> actions;
    std::vector<MctsState> states;
    double value = -std::numeric_limits<double>::infinity();
    int nodes = 0, iterations = 0, successful = 0, frozen = 0;
    bool numeric_error = false, infeasible = false;
    bool sequence_proven = false;
    long long proof_edges = 0;
    double witness_value = -std::numeric_limits<double>::infinity();
    double baseline_value = -std::numeric_limits<double>::infinity();
    std::array<int, 9> root_visits{}, root_samples{};
    std::array<double, 9> root_mean{};
};

namespace frozen_uct_detail {

struct Node {
    MctsState state{};
    std::array<int, 9> child;
    int parent = -1, action = -1, depth = 0;
    int visits = 0, samples = 0, witness = -1;
    double reward = 0., mean = 0.;
    // True for a failed incoming edge or a node whose every possible
    // continuation is known to fail. Only a model failure increments frozen.
    bool blocked = false;
    Node() { child.fill(-1); }
};

// Use all verified leaves (also those beyond the UCT expansion frontier) to
// seed the finite-tree certificate. Each feasible remaining reward is <= 0.
template <typename Edge>
void certify(FrozenUctResult& result, const std::vector<Node>& tree, int recommended,
             int baseline, const int* legal, int count, int horizon, double gamma, Edge& edge) {
    BoundedSearchResult proof;
    std::vector<double> prefix(tree.size(), 0.), discount(horizon, 1.);
    for (int d = 1; d < horizon; ++d) discount[d] = discount[d - 1] * gamma;
    int best = recommended;
    for (size_t i = 1; i < tree.size(); ++i) {
        const auto& n = tree[i];
        if (n.blocked) continue;
        prefix[i] = prefix[n.parent] + discount[n.depth - 1] * n.reward;
        if (!bounded_detail::valid_transition(n.state, false, prefix[i], n.reward)) {
            result.numeric_error = true;
            return;
        }
    }
    for (size_t i = 1; i < tree.size(); ++i) {
        if (!tree[i].blocked && tree[i].depth == horizon && (best < 0 || prefix[i] > prefix[best]))
            best = static_cast<int>(i);
    }
    if (baseline >= 0) result.baseline_value = prefix[baseline];
    if (best >= 0) {
        proof.lower = result.witness_value = prefix[best];
        bounded_detail::copy_path(tree, best, proof.actions, proof.states);
    }

    // Depth-first traversal visits every new prefix at most once. For known
    // prefixes reuse the UCT transition, including its frozen state. Only the
    // current stack is retained outside the UCT cache.
    std::vector<int> cached_at_depth(horizon + 1, -1);
    cached_at_depth[0] = 0;
    auto model = [&](const MctsState& state, int a, int prev, int depth, MctsState& next, bool& failed) {
        const int parent = cached_at_depth[depth - 1];
        const int child = parent < 0 ? -1 : tree[parent].child[a];
        cached_at_depth[depth] = child;
        if (child >= 0) {
            failed = tree[child].blocked;
            next = failed ? state : tree[child].state;
            return failed ? 0. : tree[child].reward;
        }
        const double reward = edge(state, a, prev, depth, next, failed);
        ++result.nodes;
        if (!failed) return reward;
        ++result.frozen;
        next = state;
        return 0.; // A rejected transition has no reward or successor in the proof.
    };
    depth_first_proof(proof, tree[0].state, tree[0].action, legal, count, horizon,
                      std::numeric_limits<long long>::max(), gamma, model);
    result.proof_edges = proof.proof_edges;
    result.numeric_error = proof.numeric_error;
    result.infeasible = proof.infeasible;
    result.sequence_proven = proof.sequence_proven;
    result.actions = std::move(proof.actions);
    result.states = std::move(proof.states);
    result.value = proof.lower;
}

} // namespace frozen_uct_detail

// Deterministic model transitions are cached per action prefix within this
// observation. visits counts UCT attempts; only successful full-horizon
// samples enter the mean. Rollout-only edges are still unexpanded by UCT.
template <typename Edge>
FrozenUctResult frozen_uct_search(const MctsState& initial, int previous_action,
                                  const int* legal, int count, int horizon, int budget,
                                  double gamma, double c_uct, double uct_scale,
                                  std::mt19937& rng, Edge&& edge, bool certify_output = false,
                                  int baseline_action = -1) {
    using frozen_uct_detail::Node;
    FrozenUctResult result;
    const int limit = budget == 0 ? count : budget;
    std::vector<Node> tree(1);
    tree.reserve(1 + static_cast<size_t>(std::min(limit, 1024)) * horizon);
    tree[0].state = initial;
    tree[0].action = previous_action;
    const double scale = std::fabs(uct_scale) > 1e-12 ? uct_scale : 1.;

    auto available = [&](int id, int action) {
        const int c = tree[id].child[action];
        return c < 0 || !tree[c].blocked;
    };

    auto evaluate = [&](int parent, int action) {
        const int cached = tree[parent].child[action];
        if (cached >= 0) return cached;
        Node node;
        node.parent = parent;
        node.action = action;
        node.depth = tree[parent].depth + 1;
        bool failed = false;
        node.reward = edge(tree[parent].state, action, tree[parent].action, node.depth,
                           node.state, failed);
        if (!failed && (!std::isfinite(node.reward) || !std::all_of(node.state.pose.begin(),
                node.state.pose.end(), [](double v) { return std::isfinite(v); }))) {
            result.numeric_error = true;
            return -1;
        }
        const int id = static_cast<int>(tree.size());
        node.blocked = failed;
        tree[parent].child[action] = id;
        tree.push_back(node);
        ++result.nodes;
        if (failed) {
            ++result.frozen;
            for (int p = parent; p >= 0; p = tree[p].parent) {
                bool open = false;
                for (int k = 0; k < count && !open; ++k) open = available(p, legal[k]);
                if (open) break;
                tree[p].blocked = true;
            }
        }
        return id;
    };
    result.nodes = 1;

    auto select_action = [&](int id) {
        std::array<int, 9> unvisited{};
        int n = 0, best = -1;
        double best_score = -std::numeric_limits<double>::infinity();
        const double log_n = std::log(std::max(1, tree[id].visits));
        for (int k = 0; k < count; ++k) {
            const int a = legal[k], c = tree[id].child[a];
            if (!available(id, a)) continue;
            if (c < 0 || tree[c].visits == 0) {
                unvisited[n++] = a;
            } else {
                const double score = tree[c].mean / scale + c_uct * std::sqrt(log_n / tree[c].visits);
                if (best < 0 || score > best_score) {
                    best = a;
                    best_score = score;
                }
            }
        }
        if (n == 0) return best;
        if (budget == 0) return unvisited[0];
        return unvisited[std::uniform_int_distribution<int>(0, n - 1)(rng)];
    };

    for (int it = 0; it < limit && !tree[0].blocked; ++it) {
        int id = 0;
        do {
            const int action = select_action(id);
            if (action < 0) break;
            id = evaluate(id, action);
            if (result.numeric_error) return result;
        } while (!tree[id].blocked && tree[id].depth < horizon && tree[id].visits > 0);
        if (id == 0) break;
        const int expanded = id;
        int repeat = tree[id].action;
        double tail = 0., discount = 1.;
        while (!tree[id].blocked && tree[id].depth < horizon) {
            // If this rollout edge was frozen in an earlier iteration, use
            // another live sibling. Never enter or count a known failed edge.
            if (!available(id, repeat)) repeat = select_action(id);
            id = evaluate(id, repeat);
            if (result.numeric_error) return result;
            if (tree[id].blocked) break;
            tail += discount * tree[id].reward;
            discount *= gamma;
        }

        const bool success = !tree[id].blocked && tree[id].depth == horizon;
        if (success) {
            ++result.successful;
            // Keep a checked continuation even beyond the UCT expansion
            // frontier, where output normally uses immediate-reward greed.
            for (int p = id; p >= 0 && tree[p].witness < 0; p = tree[p].parent)
                tree[p].witness = id;
        }
        for (int p = expanded; p != 0; p = tree[p].parent) {
            auto& child = tree[p];
            ++child.visits;
            if (success) {
                tail = child.reward + gamma * tail;
                ++child.samples;
                child.mean += (tail - child.mean) / child.samples;
                if (!std::isfinite(child.mean)) {
                    result.numeric_error = true;
                    return result;
                }
            }
        }
        ++tree[0].visits;
        ++result.iterations;
    }

    result.infeasible = tree[0].blocked;
    for (int k = 0; k < count; ++k) {
        const int a = legal[k], c = tree[0].child[a];
        if (c < 0) continue;
        result.root_visits[a] = tree[c].visits;
        result.root_samples[a] = tree[c].samples;
        result.root_mean[a] = tree[c].mean;
    }
    const bool prove = certify_output && budget > 0;
    if (tree[0].witness < 0 && (!prove || budget < count || result.infeasible)) return result;

    // Within the UCT tree, maximize the mean of completed samples, breaking
    // near-ties by visits in the original legal action order.
    auto recommended_child = [&](int id) {
        double best_mean = -std::numeric_limits<double>::infinity();
        for (int k = 0; k < count; ++k) {
            const int c = tree[id].child[legal[k]];
            if (c >= 0 && !tree[c].blocked && tree[c].samples > 0)
                best_mean = std::max(best_mean, tree[c].mean);
        }
        int best = -1;
        for (int k = 0; k < count; ++k) {
            const int c = tree[id].child[legal[k]];
            if (c >= 0 && !tree[c].blocked && tree[c].samples > 0 &&
                tree[c].mean >= best_mean - 1e-9 && (best < 0 || tree[c].visits > tree[best].visits))
                best = c;
        }
        return best;
    };

    int id = tree[0].witness < 0 ? -1 : 0, fallback = tree[0].witness;
    while (id >= 0 && tree[id].depth < horizon) {
        if (tree[id].witness >= 0) fallback = tree[id].witness;
        int next = recommended_child(id);
        // A zero budget requests constant root action baselines only.
        if (next < 0 && budget > 0) {
            for (int k = 0; k < count; ++k) {
                const int a = legal[k];
                if (!available(id, a)) continue;
                const int c = evaluate(id, a);
                if (result.numeric_error) return result;
                if (!tree[c].blocked && (next < 0 || tree[c].reward > tree[next].reward)) next = c;
            }
        }
        if (next < 0) {
            id = fallback;
            break;
        }
        id = next;
    }
    if (prove) {
        int baseline = -1;
        if (std::find(legal, legal + count, baseline_action) != legal + count) {
            baseline = 0;
            while (tree[baseline].depth < horizon && available(baseline, baseline_action)) {
                baseline = evaluate(baseline, baseline_action);
                if (result.numeric_error) return result;
                if (tree[baseline].blocked) break;
            }
            if (tree[baseline].blocked || tree[baseline].depth != horizon) baseline = -1;
        }
        frozen_uct_detail::certify(result, tree, id, baseline, legal, count, horizon, gamma, edge);
        return result;
    }
    bounded_detail::copy_path(tree, id, result.actions, result.states);
    result.value = 0.;
    for (int p = id; p != 0; p = tree[p].parent) {
        result.value = tree[p].reward + gamma * result.value;
    }
    result.numeric_error = !std::isfinite(result.value);
    return result;
}

} // namespace rp_core
