#pragma once
// Used only to reproduce the historical closed loop for offline comparisons.
#include "risk_planner_api.h"
#include "mcts_state.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <random>
#include <vector>

namespace rp_core {
template <typename Edge>
int replay_legacy_tree(const MctsState& initial, int previous, const int *legal_idx,
                       int n_legal, int H, const rp_mcts_params &C, std::mt19937 &rng,
                       Edge &&edge, std::vector<int> &actions,
                       std::vector<MctsState> &states) {
    constexpr int kNumActions = 9;
    constexpr int iterations = 150; // Recorded legacy runs.
    const double uct_scale = std::fabs(C.uct_scale) > 1e-12 ? C.uct_scale : 1.0;
    auto rollout = [&](MctsState state, int act, int depth) {
        double total = 0.0, discount = 1.0;
        for (int d = depth + 1; d <= H; ++d) {
            MctsState next{};
            bool terminal = false;
            total += discount * edge(state, act, act, d, next, terminal);
            if (terminal) break;
            state = next;
            discount *= C.gamma;
        }
        return total;
    };
    /* 节点内存池（下标 0 为根节点） */
    const int maxN = std::max(2, iterations + 2);
    struct Node {
        int par = -1;
        int dep = 0;
        int act = -1;
        MctsState st{};
        double R = 0.0;
        int N = 0;
        double V = 0.0;
        double Gmax = -1e300; /* Step 1 诊断：该节点所有访问中的最大回传值 */
        double Gmin = 1e300;  /* Step 1 诊断：最小回传值 */
        int ch[kNumActions]{-1, -1, -1, -1, -1, -1, -1, -1, -1};
        bool term = false;
    };
    std::vector<Node> tree(static_cast<size_t>(maxN));
    tree[0].dep = 0;
    tree[0].act = previous;
    tree[0].st = initial;
    int nn = 1;

    std::vector<int> path;
    path.reserve(static_cast<size_t>(H + 2));

    for (int it = 0; it < iterations; ++it) {
        int node = 0;
        path.clear();
        path.push_back(0);

        while (!tree[node].term && tree[node].dep < H) {
            int unexp[kNumActions];
            int n_unexp = 0;
            for (int k = 0; k < n_legal; ++k) {
                const int a = legal_idx[k];
                if (tree[node].ch[a] < 0) unexp[n_unexp++] = a;
            }
            if (n_unexp > 0) {
                std::uniform_int_distribution<int> uni(0, n_unexp - 1);
                const int a = unexp[uni(rng)];
                MctsState st_next{};
                bool term = false;
                const double R = edge(tree[node].st, a, tree[node].act, tree[node].dep + 1, st_next, term);
                const int child = nn++;
                tree[child].par = node;
                tree[child].dep = tree[node].dep + 1;
                tree[child].act = a;
                tree[child].st = st_next;
                tree[child].R = R;
                tree[child].term = term;
                tree[node].ch[a] = child;
                node = child;
                path.push_back(child);
                break;
            }
            double best_ucb = -1e300;
            int best_kid = -1;
            const double logN = std::log(static_cast<double>(std::max(tree[node].N, 1)));
            for (int k = 0; k < n_legal; ++k) {
                const int kid = tree[node].ch[legal_idx[k]];
                const double ucb = tree[kid].V / uct_scale +
                                   C.c_uct * std::sqrt(logN / static_cast<double>(std::max(tree[kid].N, 1)));
                if (ucb > best_ucb) {
                    best_ucb = ucb;
                    best_kid = kid;
                }
            }
            node = best_kid;
            path.push_back(node);
        }

        double G = 0.0;
        if (!tree[node].term && tree[node].dep < H) {
            G = rollout(tree[node].st, tree[node].act, tree[node].dep);
        }
        for (int p = static_cast<int>(path.size()) - 1; p >= 1; --p) {
            const int c = path[p];
            G = tree[c].R + C.gamma * G;
            tree[c].N += 1;
            tree[c].V += (G - tree[c].V) / static_cast<double>(tree[c].N);
            if (G > tree[c].Gmax) tree[c].Gmax = G;
            if (G < tree[c].Gmin) tree[c].Gmin = G;
        }
        tree[0].N += 1;
    }
    int node = 0;
    MctsState st = initial;
    int prev = previous;

    for (int dpt = 1; dpt <= H; ++dpt) {
        int kids[kNumActions];
        int n_kids = 0;
        if (node >= 0) {
            for (int k = 0; k < n_legal; ++k) {
                const int kid = tree[node].ch[legal_idx[k]];
                if (kid >= 0 && tree[kid].N > 0) kids[n_kids++] = kid;
            }
        }
        int chosen_a = legal_idx[0];
        if (n_kids == 0) {
            double best = -1e300;
            MctsState best_s{};
            for (int k = 0; k < n_legal; ++k) {
                const int a = legal_idx[k];
                MctsState s2{};
                bool dummy = false;
                const double R = edge(st, a, prev, dpt, s2, dummy);
                if (R > best) {
                    best = R;
                    chosen_a = a;
                    best_s = s2;
                }
            }
            st = best_s;
            node = -1;
        } else {
            double vmax = -1e300;
            for (int k = 0; k < n_kids; ++k) vmax = std::max(vmax, tree[kids[k]].V);
            int best_kid = kids[0];
            int best_n = -1;
            for (int k = 0; k < n_kids; ++k) {
                const int kid = kids[k];
                if (tree[kid].V >= vmax - 1e-9 && tree[kid].N > best_n) {
                    best_n = tree[kid].N;
                    best_kid = kid;
                }
            }
            node = best_kid;
            chosen_a = tree[node].act;
            st = tree[node].st;
        }
        actions.push_back(chosen_a);
        states.push_back(st);
        prev = chosen_a;
    }
    return nn;
}
} // namespace rp_core
