# HANDOFF — 为 bounded MCTS 增加“深度优先证明阶段”（Phase B DFS proof）

**2026-12-03 验收记录。** Stage 1 代码、诊断、预算边界与精确解单测已完成，CTest 共 10 项通过。当前代码的 28 帧基线有 24 份序列证书；启用 720 边后为 28 份。22.5 s 在当前基线已获证。六条闭环五条物理轨迹完全相同，CI-6 在 8.5 s 实际找到更优完整序列并更新。各场规划均值低于 10 ms，最高单次 15.651 ms，达到 50 ms 硬门槛，超过 15 ms 软目标。轨迹 CSV 中的 `solve_ms` 为墙钟测时，原始哈希与去除此列的哈希均已存档。详细数据和验收范围见[本轮报告](PROOF_PHASE_RESULTS.md)。下文为原始交接方案，历史示例按其原口径保留。

> 交接日期：2026-12-02 20:20（Asia/Shanghai）
> 交接人：lead（上一轮对话）
> 接手对象：下一个智能体（无本对话上下文；本文档自包含）
> 一句话任务：**在不改变现有 best-first 搜索的决策与默认行为的前提下，增加一个可选的、确定性的深度优先 branch-and-bound 证明阶段，把预算内没证完的 `budget` 帧（尤其 t=22.5 s）证成 `sequence_proven`，同时保持动作/轨迹/安全指标不变。**
> 代码根：`G:\risk\final\experiments\cpp_port\`
> 结果根：`G:\risk\final\experiments\results_cpp\root_eval\`
> 文档根：`G:\risk\final\experiments\docs\`

---

## 0. 接手前必读（当前工作区状态，非常重要）

1. **工作区正在被另一个工作流并发修改**。截至 2026-12-02 20:20：
   - `experiments/cpp_port/src/long_horizon_planner.cpp` 最后修改 **19:53**，已加入 `safety_stage.hpp`、OBB `rp_geometry::VehicleBox` 约束（`safety_stage() >= 1` 默认 3）、`target_v = x_in[3] + kLon[a]*dv_cmd`（不再恢复巡航车速）；
   - `mpc_controller.*`、`planner_core.cpp`、`brake_supervisor.hpp` 等也在 19:49–20:00 被改过；
   - `bounded_search.hpp` 仍是 2026-12-02 02:03 的版本（本任务主要参考它）。
2. **不要回退/覆盖上述改动**。本任务是对 `long_horizon_planner.cpp` 的**局部增量修改**；编辑前先 `Get-Item` 看 mtime，发现文件在本文档时间之后又变了，先 re-read 再 rebase。
3. **历史 28 帧 CSV（`bounded_offline_180/`）是 OBB/安全阶段改动之前的**（12-02 02:04）。本文里引用的 23/28、5 个 budget 帧、`dfs_edges=252…384` 只用于说明问题量级，**不能直接当验收基线**。必须先用当前代码重跑一次“proof 关闭”的基线。
4. 本任务**不改** MATLAB/Simulink 三个原始工程、不改 `c_generated_code`、不改 acados 安装、不改 CarSim 配置。所有新代码只在 `experiments/cpp_port/` 与 `experiments/docs/`。
5. 改任何既有文件前，先复制为 `*.bak_YYYYMMDD_HHMMSS`（本项目没有 git）。
6. 构建/运行外部进程在 workspace-write 沙箱下会报 named-pipe 拒绝；需要 `sandbox_permissions: "danger-full-access"` 并在 justification 里说明（参见 `experiments/docs/HANDOFF_MCTS_ROOT_EVAL.md` §6.1）。

---

## 1. 问题背景（为什么需要这个修改）

### 1.1 当前在线搜索是什么

`run_mcts` 调用 `bounded_search`（`experiments/cpp_port/src/bounded_search.hpp`）：

- **Phase A（覆盖）**：前 `|A|` 次迭代，每个合法首动作各做一条“恒定续段”（同一动作展开到第 H 层）。
- **Phase A（探索）**：之后每次从根往下，在当前节点选 `U_edge` 最大、且还能赢过全局下界 `L_root` 的边；若子节点已展开就下钻，若未展开就展开它，再沿同一动作补到 H 层。并列时取访问次数最少的。
- **节点三值**：`prefix`（路径精确回报）、`upper`（上界）、`lower`（最好可行见证）。
- **决策**：取 `best_leaf`（`L(root)` 对应的完整可行序列），输出其 `actions/states`。
- **停止**：`U(root) ≤ L(root)`（整条序列证明）、无 open 边、预算耗尽、或数值错误。

关键性质：**一个节点只要还有未展开动作，`U(n)` 就恒等于 `p(n)`**。因此：

- 要让 `U(n)` 降下来，必须把该节点的所有合法动作都展开一次；
- 由于 `p(child) ≤ p(n)`，浅层节点的 `U` 永远不低，搜索实际是**按层展开（近似 BFS）**；
- 当现任 `L` 很负（高代价场景）时，`p(n) ≤ L` 的前缀剪枝要到很深才生效，树很宽，预算容易用满。

### 1.2 现象与证据（历史数据，仅作动机）

28 帧离线快照（`bounded_offline_180/root_comparison.csv`，OBB 之前）：

| 帧 | 见证 `L` | 上界 `U` | gap | 在线迭代/节点/冻结 | 状态 | 离线精确 DFS 边数 |
|---|---:|---:|---:|---|---|---:|
| t=8.5 s | −37.0814 | −37.0814 | 0 | 81 / 254 / 26 | `sequence_proven` | 90 |
| t=21.0 s | −1.1795 | −1.1795 | 0 | 49 / 175 / 0 | `sequence_proven` | 54 |
| t=22.5 s | −129.2199 | −128.3675 | **0.8524** | **180 / 669 / 0** | **`budget`** | **252** |

5 个未证明帧及其离线 `dfs_edges`：

| case | t | sample_J | upper | dfs_edges |
|---|---:|---:|---:|---:|
| CH5_S1-dense_joint_run1 | 22.5 | −129.2199 | −128.3675 | 252 |
| CH5_CI-6_joint_run1 | 8.0 | −251.6609 | −229.8166 | 372 |
| CH5_CI-6_joint_run1 | 10.0 | −308.6707 | −281.9502 | 384 |
| CH5_CI-7_joint_run1 | 5.5 | −126.6411 | −121.5155 | 261 |
| CH5_CI-7_joint_run1 | 6.0 | −159.1002 | −148.5317 | 297 |

要点：

- `frozen=0`（t=22.5）→ gap 不是碰撞造成的，是“还有分支没展开”；
- 离线 DFS 用同样的 `p ≤ L` 剪枝，**252 条边**就证完；在线 669 个节点还没证完 → 差异在**顺序**（按层铺开 vs 一头扎到底），不在 bound 本身；
- 5 个未证明帧的 `dfs_edges` 全部 ≤ 384，说明**加一个几百条边的 DFS 证明阶段就足够**，不需要把 Phase A 迭代翻倍。

### 1.3 为什么“加访问次数上限”不是解法

如果给节点设访问上限，可能在“动作还没试完”时停止展开；它的 `U` 仍停在 `p(n)`，根 `U` 永远降不到 `L`，`sequence_proven` 变成不可达。**访问上限 = 用证书换速度**。本任务不改 Phase A 的顺序、不加 cap，只在 Phase A 之后加一个**独立的证明阶段**。

---

## 2. 目标与非目标

### 2.1 目标

1. 新增 Phase B：**深度优先 branch-and-bound（DFBnB）证明**，以 Phase A 的 `L` 为初始 incumbent，用同一个 `edge` 模型、同一 `legal` 集合、同一 H/γ，在独立的边数预算内：
   - 若完整搜完 → 证明 `L` 就是最优，置 `sequence_proven=true`、`upper=lower`；
   - 若找到更好的可行叶子 → 更新 `lower/actions/states`（仅在严格改进时）；
   - 若预算耗尽 → `proof_complete=false`，保留 Phase A 的 `upper`，状态仍 `budget`。
2. 默认行为不变：不设环境变量时，输出与当前完全一致（bit-level 动作/轨迹）。
3. 在新代码上重跑 28 帧，目标把“fresh baseline 中 `dfs_edges ≤ proof_edges` 的 `budget` 帧”全部证完；若当前代码的 fresh 结果仍有未证明帧，以 fresh 的 `dfs_edges` 为准。
4. 计划耗时满足：`plan_ms_mean < 10 ms`，`plan_ms_max < 50 ms`（硬门槛），目标 `max < 15 ms`。
5. 决策/闭环安全指标不退化。

### 2.2 非目标

- 不改 `U/L` 的定义、不改 Phase A 的选择规则、不改决策规则（仍用 `L` 的 `best_leaf`）。
- 不改离线 legacy mean/UCB 复现代码（`mcts_legacy_replay.hpp`）。
- 不加 per-node visit cap，不做 ε-最优（ε 是可选 Stage 3，见 §8）。
- 不追求“证明所有帧”；预算内证不完就诚实返回 `budget`。
- 不改 `rp_plan_output`、`rp_diag` 的公开结构（Stage 1）。
- 不动 `MCTS_risk-based-CBF`、`DP_risk-based-CBF`、`dp_risk_map_planning` 三个工程目录。

---

## 3. 方案总览

```
Phase A（保持不变）：bounded_search  →  L_A, U_A, actions_A, states_A, status_A
        │
        ├─ 若 U_A == L_A（已证明）或 infeasible 或 numeric_error → 跳过 Phase B
        │
Phase B（新增）: depth_first_proof(initial, last_action, legal, H, edge_budget, γ,
                                   incumbent=L_A, actions_A, states_A, edge)
        │
        ├─ complete=true  →  upper=lower, sequence_proven=true, first_action_proven=true
        │                    若 proof.lower > L_A + tol：替换 actions/states
        │                    若 proof.lower == L_A：保留 Phase A 的 actions（避免轨迹漂移）
        │                    若无可行叶子且 lower=-inf：infeasible=true
        ├─ complete=false →  若严格改进：替换 lower/actions/states；upper 保留 U_A；状态 budget
        └─ numeric_error  →  RP_ERR_DIVERGED
```

**为什么用独立的递归 DFS，而不是把 DFS 塞进 `bounded_search` 的树里：**

- 与离线 oracle（`mcts_root_offline.hpp` 的 `dfs`）语义一致，便于对照；
- 不需要在树里维护 DFS 的栈/refresh，改动局部、易回滚；
- Phase A 完全不动，A/B 对比干净；
- DFS 的证明是自包含的：它只依赖 `p ≤ L` 剪枝和 `edge`，不依赖 Phase A 的 `U`。

**代价**：Phase B 会重新评估一些 Phase A 已评估过的边（没有缓存）。以 `dfs_edges ≤ 400` 计，增量约 1–2 ms；可接受。

---

## 4. 详细实现

### 4.1 新增头文件 `experiments/cpp_port/src/depth_first_proof.hpp`

完整骨架（可直接用；注释用中文）：

```cpp
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace rp_core {

// Phase B：以 incumbent 为初始下界，深度优先枚举所有“前缀仍可能更优”的可行路径。
// 证明语义：完整返回（complete=true）⇒ 不存在优于 incumbent 的可行完整序列；
// 若期间找到更优叶子，lower/actions/states 同步更新。
struct DfsProofResult {
    static constexpr double missing = -std::numeric_limits<double>::infinity();
    bool complete = false;
    bool numeric_error = false;
    bool improved = false;
    double lower = missing;
    long long edges = 0;
    std::vector<int> actions;
    std::vector<std::array<double, 4>> states;
};

template <typename Edge>
DfsProofResult depth_first_proof(const double initial[4], int previous_action,
                                 const int* legal, int count, int horizon,
                                 long long edge_budget, double gamma,
                                 double incumbent,
                                 const std::vector<int>& incumbent_actions,
                                 const std::vector<std::array<double, 4>>& incumbent_states,
                                 Edge&& edge) {
    DfsProofResult result;
    result.lower = incumbent;
    result.actions = incumbent_actions;
    result.states = incumbent_states;
    if (edge_budget <= 0 || horizon < 1 || count < 1) return result;

    std::vector<double> discount(static_cast<size_t>(horizon), 1.0);
    for (int d = 1; d < horizon; ++d) discount[d] = discount[d - 1] * gamma;

    std::array<double, 4> root_state{};
    std::copy_n(initial, 4, root_state.begin());
    std::vector<int> path_actions;
    std::vector<std::array<double, 4>> path_states;
    path_actions.reserve(static_cast<size_t>(horizon));
    path_states.reserve(static_cast<size_t>(horizon));
    bool aborted = false;

    auto dfs = [&](auto&& self, const std::array<double, 4>& state, int prev,
                   int depth, double prefix) -> void {
        if (aborted) return;
        if (prefix <= result.lower) return;            // 不可能严格更优
        if (depth == horizon) {                         // 完整可行叶子：先记账，再谈预算
            result.lower = prefix;
            result.improved = true;
            result.actions = path_actions;
            result.states = path_states;
            return;
        }
        if (result.edges >= edge_budget) { aborted = true; return; }
        for (int k = 0; k < count && !aborted; ++k) {
            if (result.edges >= edge_budget) { aborted = true; return; }
            const int a = legal[k];
            std::array<double, 4> next{};
            bool failed = false;
            const double reward = edge(state.data(), a, prev, depth + 1, next.data(), failed);
            ++result.edges;
            if (failed) continue;
            const double child_prefix = prefix + discount[depth] * reward;
            bool finite_state = true;
            for (double value : next) {
                if (!std::isfinite(value)) { finite_state = false; break; }
            }
            if (!std::isfinite(child_prefix) || !finite_state || reward > 0.0) {
                result.numeric_error = true;
                aborted = true;
                return;
            }
            path_actions.push_back(a);
            path_states.push_back(next);
            self(self, next, a, depth + 1, child_prefix);
            path_actions.pop_back();
            path_states.pop_back();
        }
    };
    dfs(dfs, root_state, previous_action, 0, 0.0);
    result.complete = !aborted && !result.numeric_error;
    return result;
}

}  // namespace rp_core
```

实现细节/坑：

- **`discount[depth]` 的索引**：`depth` 是 0-based，父节点深度；第一条边用 `discount[0]=1`，第二条 `discount[1]=γ`，与 `bounded_search` 的 `discount[child.depth - 1]` 等价。
- **`prefix <= result.lower` 用 `<=`**：等于现任也不需要“改进”；证明“不存在严格更优”即可。
- **失败边**：`failed=true` 直接跳过，不参与 prefix；与 `bounded_search` 的 `frozen` 语义一致。
- **数值检查**：与 `bounded_search` 的 `expand` 对齐：非有限 `child_prefix`、非有限状态、或非失败边的 `reward > 0` → `numeric_error`，由 `run_mcts` 返回 `RP_ERR_DIVERGED`。
- **预算计数**：每调用一次 `edge` 计 1 条边（包括失败边）；内部节点在展开子边前检查 `edges >= edge_budget`，中止时 `complete=false`。**叶子判定放在预算检查之前**：最后一条边恰好到达叶子时先记账，避免 `dfs_edges == budget` 时漏掉可行叶子。如果最后一条边是搜索的最后一条且没有更多调用，`complete=true`（正确：确实搜完了）。
- **递归深度**：`horizon ≤ RP_MAX_ACTIONS (8)`，安全。
- **确定性**：不读 RNG；动作顺序用 `legal` 原序（与离线 DFS 一致）。
- **`edge` 的副作用**：`run_mcts` 的 `edge` 捕获 `replay_points`；Phase B 时它为 `nullptr`，无副作用。

### 4.2 在 `run_mcts` 中接入（`long_horizon_planner.cpp`）

当前函数在 300 行左右，`bounded_search` 调用在 473 行附近；**以你实际读到的为准**。结构：

```cpp
#include "depth_first_proof.hpp"   // 文件顶部，和 bounded_search.hpp 并列

// ...
BoundedSearchResult result;
#ifdef RP_MCTS_OFFLINE_EVAL
    if (!offline_sample_probe_) {
        nodes_out = replay_legacy_tree(...);
    } else
#endif
    {
        int budget = C.iterations;
#ifdef RP_MCTS_OFFLINE_EVAL
        if (const char *setting = std::getenv("RP_MCTS_OFFLINE_BUDGET")) { ... }
#endif
        result = bounded_search(...);
        nodes_out = result.nodes;
        if (result.numeric_error) return RP_ERR_DIVERGED;

        /* ---- Phase B：深度优先证明（可选，默认关闭） ---- */
        const double phase0_lower = result.lower;
        const double phase0_upper = result.upper;
        bool proof_ran = false;
        double proof_ms = 0.0;
        if (mcts_proof_enabled() && !result.infeasible && !result.sequence_proven) {
            const long long proof_budget = mcts_proof_edge_budget(C.iterations);
            if (proof_budget > 0) {
                const auto tp0 = std::chrono::steady_clock::now();
                DfsProofResult proof = depth_first_proof(
                    ego_sd_xy, ctx.last_action, legal_idx, n_legal, H, proof_budget,
                    C.gamma, result.lower, result.actions, result.states, edge);
                proof_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - tp0).count();
                proof_ran = true;
                if (proof.numeric_error) return RP_ERR_DIVERGED;

                // 值比较用严格 >，不要用容差：若 proof.lower 比 incumbent 大哪怕
                // 1e-14 而选择不替换，后面把 upper 设成 incumbent 就会“虚低”，
                // 破坏证书的 soundness。同值（严格相等）才保留 Phase A 的 actions。
                if (proof.complete) {
                    if (proof.lower > result.lower) {
                        result.lower = proof.lower;
                        result.actions = proof.actions;
                        result.states = proof.states;
                    }
                    result.upper = result.lower;
                    result.sequence_proven = true;
                    result.first_action_proven = !result.actions.empty();
                    result.infeasible = result.actions.empty();
                } else if (proof.lower > result.lower) {
                    result.lower = proof.lower;
                    result.actions = proof.actions;
                    result.states = proof.states;
                }
                result.proof_edges = proof.edges;
                result.proof_complete = proof.complete;
                result.proof_improved = proof.improved;
            }
        }

        const bool feasible = !result.actions.empty();
        const int best_action = feasible ? result.actions.front() : -1;
        if (trace_samples) {
            const char *status = result.infeasible ? "infeasible" :
                result.sequence_proven ? "sequence_proven" :
                result.first_action_proven ? "first_action_proven" : "budget";
            const double gap = feasible ? result.upper - result.lower
                                        : std::numeric_limits<double>::infinity();
            std::fprintf(stderr, "[BOUNDS] t=%.3f status=%s best=%d lower=%.12g upper=%.12g "
                         "gap=%.12g iterations=%d budget=%d nodes=%d frozen=%d discovery_depth=%d "
                         "proof_edges=%lld proof_complete=%d proof_improved=%d\n",
                         dbg_t_, status, best_action, result.lower, result.upper, gap,
                         result.iterations, budget, nodes_out, result.frozen,
                         result.discovery_depth, result.proof_edges,
                         result.proof_complete ? 1 : 0, result.proof_improved ? 1 : 0);
            for (int k = 0; k < n_legal; ++k) { /* 原有 per-action 行保持不变 */ }
            if (proof_ran) {
                std::fprintf(stderr, "[PROOF] t=%.3f phase0_lower=%.12g phase0_upper=%.12g "
                             "lower=%.12g upper=%.12g complete=%d improved=%d edges=%lld ms=%.3f\n",
                             dbg_t_, phase0_lower, phase0_upper, result.lower, result.upper,
                             result.proof_complete ? 1 : 0, result.proof_improved ? 1 : 0,
                             result.proof_edges, proof_ms);
            }
        }
#ifdef RP_MCTS_OFFLINE_EVAL
        double sampled_x = 0.0, sampled_y = 0.0, heading = 0.0, kappa = 0.0;
        if (feasible) ref_->sd2xy(result.states.back()[0], result.states.back()[1],
                                  sampled_x, sampled_y, heading, kappa);
        evaluate_mcts_roots_offline(..., result.lower, result.upper, result.infeasible, sampled_y, edge);
#endif
        if (!feasible) return result.infeasible ? RP_ERR_PLAN_INFEASIBLE : RP_ERR_PLAN_BUDGET;
    }
```

注意：

- **插入位置在 `bounded_search` 之后、`[BOUNDS]` 之前**，这样 `[BOUNDS]`/`[OFFLINE_ROOT]` 反映最终 `status/lower/upper`；离线脚本 `evaluate_mcts_root.py` 从 `[BOUNDS]` 读 `status`，从 `[OFFLINE_ROOT]` 读 `sample_J/upper`，否则 t=22.5 仍会被记成 `budget`。
- `feasible`/`best_action` 的定义要**移到 Phase B 之后**。
- `evaluate_mcts_roots_offline(...)` 要用最终 `result.*`。
- `nodes_out` 仍只统计 Phase A 节点数；**不要**把 `proof_edges` 加进 `nodes_out`，否则历史指标口径变了。proof 的边数只进 `[PROOF]`/`[BOUNDS]` 日志和 `result.proof_edges`。
- `result.proof_edges/proof_complete/proof_improved` 需要在 `BoundedSearchResult` 里新增三个字段（见 §4.4）。
- Phase A 已 `sequence_proven` 时跳过 Phase B；`infeasible` 时跳过；`numeric_error` 已经返回。
- Phase A 无见证（`actions` 空、`lower=-inf`、`infeasible=false`）时，Phase B 的 `incumbent=-inf`，DFS 会尝试找可行叶子；若完整搜完仍无叶子 → `infeasible=true`；若找到 → 正常输出。这是额外收益。

### 4.3 结果合并规则（关键：避免轨迹漂移）

| Phase B 结果 | `lower` | `upper` | `actions/states` | `sequence_proven` | 说明 |
|---|---|---|---|---|---|---|
| `complete` 且 `proof.lower > L_A`（严格） | `proof.lower` | `proof.lower` | 用 proof 的 | true | 找到更好见证并证明 |
| `complete` 且 `proof.lower == L_A`（严格相等） | `L_A` | `L_A` | **保留 Phase A 的** | true | 证明现任最优；不要因“同值不同序列”改轨迹 |
| `complete` 且无可行叶子（`lower=-inf`） | `-inf` | `-inf` | 空 | false | `infeasible=true` |
| `!complete` 且严格改进 | `proof.lower` | `U_A`（Phase A） | 用 proof 的 | false | 状态仍 `budget` |
| `!complete` 且未改进 | `L_A` | `U_A` | 保留 | false | 无变化 |
| `numeric_error` | — | — | — | — | 返回 `RP_ERR_DIVERGED` |

**值比较用严格 `>`，不要用容差**：如果 `proof.lower` 比 incumbent 大 1e-14 却选择“不替换”，随后把 `upper` 设成 incumbent，就会把上界设到真实最优值以下，破坏证书的 soundness。只有严格相等才保留 Phase A 的 actions。若某帧因为 1e-14 级浮点差异替换了动作、导致轨迹变化，记录下来并与用户确认；这是“严格改进”与“轨迹不动”之间的取舍，不能靠把 `upper` 调低来掩盖。

**为什么同值要保留 Phase A 的序列**：同一最优值可能有多个动作序列；DFS 的遍历顺序可能与 Phase A 不同。若直接替换，虽然值相同，`out.plan` 会变，闭环轨迹/MPC 参考会漂移，破坏“默认行为不变”的验收。

### 4.4 Phase A 结果结构新增字段

在 `bounded_search.hpp` 的 `BoundedSearchResult` 末尾加：

```cpp
    long long proof_edges = 0;   // Phase B 边评估数；0 = 未运行
    bool proof_complete = false; // Phase B 是否完整搜完
    bool proof_improved = false; // Phase B 是否找到严格更优叶子
```

这些字段不进入 `rp_plan_output`，只用于日志/诊断；不影响 Phase A。

### 4.5 开关与预算：Stage 1 用环境变量（推荐先做）

**Stage 1 不修改 ABI**，用环境变量控制，默认关闭：

- `RP_MCTS_PROOF=1`：启用 Phase B；未设置/0 = 关闭。
- `RP_MCTS_PROOF_EDGES=<N>`：Phase B 的边评估预算；未设置 = 自动 `4 * iterations`（默认 720）；`0` = 不运行；非法值 = 自动。

在 `long_horizon_planner.cpp` 的匿名命名空间加：

```cpp
bool mcts_proof_enabled() {
    static const bool enabled = [] {
        const char *value = std::getenv("RP_MCTS_PROOF");
        return value && *value && std::strtol(value, nullptr, 10) != 0;
    }();
    return enabled;
}

long long mcts_proof_edge_budget(int iterations) {
    if (const char *value = std::getenv("RP_MCTS_PROOF_EDGES")) {
        if (*value) {
            char *end = nullptr;
            const long long parsed = std::strtoll(value, &end, 10);
            if (end != value && *end == '\0' && parsed >= 0) return parsed;
        }
    }
    return 4LL * static_cast<long long>(std::max(iterations, 0));
}
```

`mcts_proof_enabled()` 静态缓存（与 `mcts_trace_enabled()` 一致）：同一进程内改环境变量不生效；离线脚本每个 case 一个进程，没问题。

**为什么先走环境变量**：

- 零 ABI 风险；现有 CTest、Python DLL、Simulink S-Function、历史结果全部不受影响；
- 离线脚本已经用 `os.environ.copy()` 继承环境变量，`RP_MCTS_PROOF=1` 可直接透传；
- 验收通过后再决定是否进 `rp_mcts_params` 默认配置。

### 4.6 Stage 2（可选）：进入配置 + ABI 101

验收通过、用户确认要“默认可用”后再做：

1. `include/risk_planner_api.h`：`RP_ABI_VERSION` 100 → **101**；`rp_mcts_params` 末尾（`use_lane` 之后）加：
   ```c
   int proof_mode;    /* 0 = off（默认），1 = Phase B DFS 证明 */
   int proof_edges;   /* Phase B 边预算；0 = auto = 4*iterations */
   ```
2. `python/risk_planner.py`：`RP_ABI_VERSION = 101`；`RpMctsParams._fields_` 末尾按顺序加 `("proof_mode", ctypes.c_int), ("proof_edges", ctypes.c_int)`。
3. `planner_core.cpp::rp_default_config`：`cfg->mcts.proof_mode = 0; cfg->mcts.proof_edges = 0;`。
4. `long_horizon_planner.cpp`：`proof_on = C.proof_mode != 0 || mcts_proof_enabled();`，预算 `C.proof_edges > 0 ? C.proof_edges : mcts_proof_edge_budget(C.iterations)`；环境变量仍可覆盖（实验方便）。
5. 重新编译 DLL、`rp_sim_runner`、`evaluate_mcts_root`；跑 `test_ch5_python_dll.py`；确认 `rp_build_info`/ABI 输出。
6. 在 `MCTS_ROOT_BEST_RESULTS.md`/API 文档记录 ABI 101 与两字段。

**Stage 2 的兼容性**：`rp_config` 结构体变大，所有按旧头文件编译的消费者（DLL/Python/Simulink S-Function/外部批处理）都必须重编译；不能只换 DLL。若用户不想动 ABI，就停在 Stage 1。

---

## 5. 测试

### 5.1 单元测试：新增 `tests/test_depth_first_proof.cpp`

不链接 acados，只 include `../src/depth_first_proof.hpp`。建议用例：

1. **唯一安全路径**：H=3、3 个动作，只有 `CK→CL→CR` 可行；incumbent=`-inf`；预算 10000 → `complete=true`、`lower==精确值`、`actions=={1,4,7}`、`states` 回放一致。
2. **预算不足**：`edge_budget=1` → `complete=false`、`edges==1`、`lower==-inf`（或 incumbent）、不崩溃。
3. **全部失败**：所有边 `failed=true`；incumbent=`-inf`；预算 10000 → `complete=true`、`lower==-inf`、`actions` 空（可判 infeasible）。
4. **数值错误**：某条非失败边返回 `+1.0` → `numeric_error=true`、`complete=false`。
5. **incumbent 已最优**：incumbent=最优值；`complete=true`、`improved=false`、`actions` 保持传入的 incumbent 序列。
6. **随机小树 vs 枚举**：H=3/4、随机奖励（非正）、随机失败；枚举精确最优；对多组预算（1..充足）断言：
   - `complete` 时 `proof.lower == optimal`；
   - 未完成时 `proof.lower <= optimal`；
   - `proof.actions` 回放的总回报 == `proof.lower`（若 actions 非空）；
   - `edges <= budget`。
7. **与 `bounded_search` 组合**：先用 `bounded_search` 小预算得到一个 incumbent（可能未证），再 `depth_first_proof`；断言最终 `lower` 不低于 `bounded_search.lower`，且 complete 时等于枚举最优。

`CMakeLists.txt` 加：

```cmake
add_executable(test_depth_first_proof tests/test_depth_first_proof.cpp)
target_include_directories(test_depth_first_proof PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(WIN32 AND MINGW)
    target_link_options(test_depth_first_proof PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME depth_first_proof COMMAND test_depth_first_proof)
```

（放在 `test_bounded_search` 的 `add_test` 附近；确认 CTest 数从 9 → 10。）

### 5.2 离线 28 帧：先重跑基线，再开 proof

> 历史 `bounded_offline_180/` 是 OBB 之前的，**不要直接对比**。先在新代码上跑“proof 关闭”的 fresh baseline。

构建（在 `experiments/out/build/vscode`，已存在 `evaluate_mcts_root.exe`）：

```powershell
$env:PATH = "C:\ProgramData\MATLAB\SupportPackages\R2020b\3P.instrset\mingw_w64.instrset\bin;C:\Program Files\CMake\bin;" + $env:PATH
cmake --build "G:\risk\final\experiments\out\build\vscode" -j 4
ctest --test-dir "G:\risk\final\experiments\out\build\vscode" --output-on-failure
cmake --build "G:\risk\final\experiments\out\build\vscode" --target evaluate_mcts_root -j 4
```

Fresh baseline（proof 关，180 预算）：

```powershell
Remove-Item Env:RP_MCTS_PROOF -ErrorAction SilentlyContinue
Remove-Item Env:RP_MCTS_PROOF_EDGES -ErrorAction SilentlyContinue
python "G:\risk\final\experiments\cpp_port\scripts\evaluate_mcts_root.py" `
  --out "G:\risk\final\experiments\results_cpp\root_eval\proof_baseline_20261202"
```

Proof on：

```powershell
$env:RP_MCTS_PROOF = "1"
$env:RP_MCTS_PROOF_EDGES = "720"
python "G:\risk\final\experiments\cpp_port\scripts\evaluate_mcts_root.py" `
  --out "G:\risk\final\experiments\results_cpp\root_eval\proof_on_720_20261202"
```

对比两边的 `summary.json`：

| 指标 | 期望 |
|---|---|
| `frames` | 28 |
| `online_sequence_certificates` | proof on ≥ baseline；目标 28/28 |
| `verified_optimal_samples` | 28（两边一致） |
| `first_action_matches` | 28 |
| `missed_feasible_paths` | 0 |
| `frames_proven_infeasible` | 0 |
| `verification_errors` | `[]` |
| `legacy_trajectory_parity` | 全部 `identical: true`（proof 不改 legacy 闭环） |

再看 `root_comparison.csv` 里 baseline 中所有 `status=budget` 的帧：proof on 后应为 `sequence_proven`，且 `upper == sample_J == exact_J`；`proof_edges`/`proof_complete` 从 `[PROOF]` 行 grep（脚本不解析该行）。

**判断“够不够”的方法**：在 fresh baseline 的 `root_comparison.csv` 里找 `status=budget` 且 `dfs_edges ≤ RP_MCTS_PROOF_EDGES` 的帧；这些帧 proof on 后必须变成 `sequence_proven`。若有帧 `dfs_edges` 大于预算，说明预算不够，扫 `{400, 600, 720, 1000}` 找最小可行值；若某帧即使预算很大也证不完，记录 `proof_edges`/`[PROOF]`，单独分析（可能是 incumbent 不同或 DFS 顺序差异）。

**轨迹一致性**：proof 关闭/开启各跑一次 `evaluate_mcts_root`，比较 `case_dir/traj/*.csv`；若 `actions` 未被替换（同值保留），文件应逐字节一致。用 `Get-FileHash` 对比。

> ⚠️ **离线脚本的 `legacy_trajectory_parity` 可能已经坏了，不要误判成 proof 回归**：
> 该脚本把当前 `legacy` 回放轨迹与 `results_cpp/root_eval/baseline_ch5/` 的旧基线逐行比较。当前 `edge` 在 19:53 被改成 OBB/`safety_stage` 且 `target_v` 不再恢复巡航车速，旧基线是 OBB 之前、旧奖励口径生成的，**即使不开 proof，parity 也可能失败**。
> 正确的 A/B 是：同一份当前代码，`RP_MCTS_PROOF` 关 vs 开，比较 `traj/*.csv` 哈希与 `metrics_*.csv`；不要用旧 `baseline_ch5` 的 parity 卡本任务。如果用户要求恢复旧 parity，需要另一个工作流提供与新 `edge` 匹配的基线，这不是本任务的范围。

### 5.3 闭环回归

至少跑 6 条（覆盖 CH5 S1-dense、CI-6、CI-7、S5-mixed、CH3 MCTS、CH4）：

```
CH5_S1-dense_joint_run1
CH5_CI-6_joint_run1
CH5_CI-7_joint_run1
CH5_S5-mixed_joint_run2
CH3_S1-dense_MCTS_run1
CH4_CI-6_full_run1
```

命令模板（见 `HANDOFF_MCTS_ROOT_EVAL.md` §6.2）：

```powershell
$od = "G:\risk\final\experiments\results_cpp\root_eval\proof_closed_loop"
New-Item -ItemType Directory -Force -Path $od | Out-Null
$env:RP_MCTS_PROOF = "1"
$env:RP_MCTS_PROOF_EDGES = "720"
& "G:\risk\final\experiments\out\build\vscode\rp_sim_runner.exe" `
  --suite ch5 --case CH5_S1-dense_joint_run1 --plant bicycle --out $od
```

关闭 proof 再跑一遍到另一个目录，比较 `metrics_<suite>_bicycle.csv` 的：`collision`、`collision_obb`、`offroad`、`min_gap_m`、`min_ttc_s`、`h_min`、`end_y`、`lane_changes`、`plan_ms_mean`、`plan_ms_max`、`success`。期望：

- 动作未被替换 → 轨迹/全部指标逐位一致；
- 若动作被替换（某帧 Phase A 的 L 不是最优）→ 指标可能改善，但**不允许新增碰撞/越界**；记录差异并单独审查。

全量 63 条回归（`results_cpp/root_eval/final_ch3/4/5` 口径）在离线 28 帧 + 6 条子集通过后，由用户/集成负责人决定是否跑；若跑，复用 `compare_final.py` 的字段与阈值（`HANDOFF_MCTS_ROOT_EVAL.md` §5）。

### 5.4 Python DLL / ABI（仅 Stage 2）

```powershell
python "G:\risk\final\experiments\cpp_port\tests\test_ch5_python_dll.py" `
  "G:\risk\final\experiments\out\build\vscode\risk_planner.dll"
```

期望：`ABI: 101`；全部断言通过；`plan.actions` 的 CK 常序列测试仍为 `[1]*6`。

---

## 6. 验收标准（硬/软）

| ID | 标准 | 级别 |
|---|---|---|
| A1 | 代码可编译；`ctest` 全绿（含新 `depth_first_proof`） | 硬 |
| A2 | 不设 `RP_MCTS_PROOF` 时，28 帧结果与 fresh baseline 完全一致（动作/`lower`/`upper`/status） | 硬 |
| A3 | `RP_MCTS_PROOF=1`、`RP_MCTS_PROOF_EDGES` 足够时，fresh baseline 中 `dfs_edges ≤ 预算` 的 `budget` 帧全部变 `sequence_proven`；目标 28/28 | 硬 |
| A4 | `verified_optimal_samples=28`、`first_action_matches=28`、`missed_feasible_paths=0`、`verification_errors=[]` | 硬 |
| A5 | proof 关闭/开启的 `traj/*.csv` 哈希一致（同值保留 actions）；若旧 `baseline_ch5` 的 legacy parity 因 OBB/奖励口径改动已失效，单独记录，不算本任务失败 | 硬 |
| A6 | 决策/轨迹不变；`[PROOF]` 的 `edges`/`complete`/`ms` 可查；`proof_edges` 不混入 `nodes` | 硬 |
| A7 | `plan_ms_mean < 10 ms`，`plan_ms_max < 50 ms`（目标 < 15 ms） | 硬/软 |
| A8 | 6 条闭环子集无新增碰撞/越界；安全指标不退化 | 硬 |
| A9 | 文档更新：`MCTS_ROOT_BEST_RESULTS.md` 新增“Phase B 证明阶段”一节 + 本 HANDOFF 的完成状态 | 硬 |
| A10 | `RP_MCTS_PROOF_EDGES` 扫描表（400/600/720/1000）与最终默认值建议 | 软 |

---

## 7. 风险、边界与回滚

### 7.1 风险

1. **并发修改冲突**：`long_horizon_planner.cpp` 正在被另一工作流改（OBB/安全阶段）。每次编辑前查 mtime；若冲突，先备份、再人工 rebase，不要强推。
2. **证明语义错误**：DFS 若漏掉“非失败边 `reward > 0`/非有限状态”的检查，可能把不可行路径当成可行，错误证明。必须与 `bounded_search::expand` 的检查逐条对齐；单测覆盖。
3. **轨迹漂移**：DFS 找到同值不同序列；若直接替换 actions，闭环会变。合并规则必须“同值保留 Phase A 的 actions”。
4. **预算/耗时**：`proof_edges=720` 时最坏约 +1–2 ms；若某些场景 `edge` 很贵（风险图查询/OBB），实测可能更高；用 `[PROOF] ms=` 与 `plan_ms_max` 双确认。
5. **离线脚本口径**：`evaluate_mcts_root.py` 从 `[BOUNDS]` 读 status；Phase B 必须在 `[BOUNDS]` 之前完成。若顺序放错，CSV 仍显示 `budget`，会误判“没生效”。
6. **历史数据不可比**：OBB/`target_v` 改动改变了 28 帧的 `L/U/dfs_edges`；必须用 fresh baseline，不能用 23/28 或 252–384 直接验收。
7. **`proof_edges` 与 Phase A 的成本口径**：Phase A 的 `nodes` 含 suffix 节点；Phase B 的 `edges` 是边评估数。不要混算，也不要把 `proof_edges` 加到 `nodes_out`。

### 7.2 回滚

- Stage 1：不设 `RP_MCTS_PROOF` 即完全回到现状；代码层面删除 `#include "depth_first_proof.hpp"`、Phase B 块与两个 helper 即可。
- 保留 `*.bak_YYYYMMDD_HHMMSS`；若并发工作流已改同一文件，回滚时只回滚本任务的 diff，不要整文件覆盖。

---

## 8. 可选后续（不在本次范围）

1. **ε-最优**：`U - L ≤ ε`（绝对或相对）时报告 `epsilon_proven`；t=22.5 的 0.85/129 ≈ 0.66%，取 1% 可提前收工。需要新增结果字段/状态字符串，不能复用 `sequence_proven` 的“精确”含义。
2. **混合顺序**：Phase B 之后若仍未证完，可把 DFS 的遍历顺序改为“按 Phase A 的 `U` 排序”（需缓存 edge 或复用树节点），进一步减少边数。
3. **热启动**：复用上一帧的树/见证；当前每 0.5 s 重建，跨帧复用需要新的状态接口，暂不做。
4. **收紧上界**：利用动力学/速度约束给剩余阶段一个正的下界（而不是 0），从根上减少竞争前缀；需要领域假设，风险较高。

---

## 9. 交付物

1. 代码 diff：
   - 新增 `src/depth_first_proof.hpp`；
   - `src/long_horizon_planner.cpp`：include + Phase B 块 + 两个 env helper；
   - `src/bounded_search.hpp`：`BoundedSearchResult` 三个字段；
   - `tests/test_depth_first_proof.cpp` + `CMakeLists.txt`；
   - （Stage 2 才）`include/risk_planner_api.h`、`python/risk_planner.py`、`planner_core.cpp`。
2. 结果：
   - `experiments/results_cpp/root_eval/proof_baseline_20261202/`（proof 关）；
   - `.../proof_on_720_20261202/`（proof 开）；
   - `.../proof_closed_loop/`（6 条子集，关/开两组）；
   - 一个简短的 `PROOF_PHASE_RESULTS.md`：before/after 表（certificates、`proof_edges`、`proof_ms`、`plan_ms`、决策/轨迹一致性）。
3. 文档：更新 `experiments/docs/MCTS_ROOT_BEST_RESULTS.md`（新章节：Phase B 的算法、公式、证据、验收）；本文档的完成状态勾选。
4. 汇报格式（给用户）：
   - 改了什么（文件/函数/开关）；
   - fresh baseline vs proof on 的证书数与 t=22.5 的数字；
   - `plan_ms` mean/max；
   - 6 条闭环子集的碰撞/越界/间距/TTC/`h_min` 是否不变；
   - 产物路径；
   - 下一步（是否进 Stage 2 / 是否跑全量 63）。

---

## 10. 不要做的事

1. 不要给 Phase A 加 per-node visit cap，不要引入 UCB/随机数，不要改 `bounded_search` 的选择顺序（本任务只加 Phase B）。
2. 不要用“同值不同序列”的 DFS 结果替换 Phase A 的 actions（轨迹会漂移）。
3. 不要跳过 `prefix <= lower` 剪枝、`failed` 跳过、`reward > 0`/非有限检查；否则证明不 sound。
4. 不要把 `proof_edges` 加到 `nodes_out`/`plan_nodes`，不要改 `[OFFLINE_ROOT]` 的列（Stage 1）。
5. 不要动 `MCTS_risk-based-CBF`/`DP_risk-based-CBF`/`dp_risk_map_planning`、`c_generated_code`、acados 安装、CarSim 配置。
6. 不要覆盖并发工作流在 19:49–20:00 对 OBB/`safety_stage`/MPC 的改动；冲突时先停下来问用户。
7. 不要拿 OBB 之前的 23/28、5 帧、252–384 直接当验收；必须 fresh baseline。

---

## 附录 A：关键代码位置（2026-12-02 20:20，可能漂移）

| 内容 | 路径 | 备注 |
|---|---|---|
| Phase A 搜索 | `experiments/cpp_port/src/bounded_search.hpp` | `BoundedSearchResult`、`Node`、`expand`、`refresh`、`bounded_search` |
| 在线入口 | `experiments/cpp_port/src/long_horizon_planner.cpp` | `LongHorizonPlanner::run_mcts`（约 300 行起）；`bounded_search` 调用约 473 行；`[BOUNDS]` 约 478 行 |
| `edge` 奖励 | 同上 | 约 367–453 行；Phase B 直接复用 |
| 合法动作 | 同上 | 约 323–332 行；lane/锁道过滤 |
| 离线 DFS 参考 | `experiments/cpp_port/src/mcts_root_offline.hpp` | `dfs` 的 `p.value <= exact` 剪枝与本文档语义一致 |
| 离线评估入口 | `experiments/cpp_port/scripts/evaluate_mcts_root.py` | `[BOUNDS]`/`[OFFLINE_ROOT]` 解析 |
| 离线构建目标 | `experiments/cpp_port/CMakeLists.txt` | `evaluate_mcts_root`（EXCLUDE_FROM_ALL） |
| 构建目录 | `experiments/out/build/vscode` | 已有 `evaluate_mcts_root.exe`、`rp_sim_runner.exe` |
| 结果目录 | `experiments/results_cpp/root_eval/` | `bounded_offline_180/` 为历史基线 |
| 当前在线诊断 | `[BOUNDS]` + `RP_MCTS_TRACE=1` | 5 个未证明帧见 §1.2 |

## 附录 B：术语

- `prefix p(n)`：根到 n 的折扣回报（路径精确值）。
- `U(n)/L(n)`：n 子树的上界/已证实下界（均从根起算）。
- `frozen`：碰撞/越界导致的失败边计数（Phase A）。
- `dfs_edges`：离线精确 DFS 的边评估数（oracle）。
- `proof_edges`：Phase B 的边评估数（新增）。
- `sequence_proven`：`U(root) ≤ L(root)`，整条序列最优证书。
- `first_action_proven`：其他根动作的 `U_a ≤ L(root)`，仅首动作最优。
- `budget`：预算耗尽仍未证明；决策仍用最好见证。
- `infeasible`：树内/DFS 已证明无可行完整序列（`U(root) = -inf`）。

## 附录 C：给接手智能体的第一句话

> 先读 `experiments/docs/HANDOFF_MCTS_PROOF_PHASE.md` 全文；再读当前 `experiments/cpp_port/src/bounded_search.hpp` 与 `long_horizon_planner.cpp` 的 `run_mcts`（注意 19:53 的 OBB/`safety_stage` 改动，不要回退）。按 §5.2 先用当前代码跑 proof 关闭的 fresh baseline，再按 §4 加 Phase B，按 §6 验收。任何与本文冲突的现场数字，以 fresh baseline 为准；遇到并发修改冲突，停下来问用户。
