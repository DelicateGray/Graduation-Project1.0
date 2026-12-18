# HANDOFF — MCTS 根节点价值估计修正（均值 → 最优续段）

> 2026-12-01 执行更新。用户确认本轮采用各首动作的最佳已采样完整序列保存与直接输出，并批准 CK、CL、CR 恢复期望巡航速度。已完成构建、4 项 CTest、28 个旧快照的离线对照及 63 条 Bicycle 闭环回归。实际实现、数值结果和用户确认保留的安全未通过项见 [MCTS_ROOT_BEST_RESULTS.md](G:/risk/final/experiments/docs/MCTS_ROOT_BEST_RESULTS.md)。

> 交接日期：2026-11-30　交接人：lead
> 接手对象：下一个智能体（无本对话上下文，按本文档可直接执行）
> 一句话任务：**把 MCTS 的“根节点按子节点平均回报选动作”改为“按每个首动作的最优续段回报选动作”，先做树贪心版，再升级为 per-root beam；离线用宽 beam 量化 regret。**
> 前置状态：Step 1 诊断已完成并**逐项验证**了现场数字（−53 / −197 / −3132 / −1593），证据在本文 §2。

---

## 0. TL;DR

1. **问题已确诊**：根节点用子节点**均值**比较首动作；`CK` 分支只被访问 2 次，其中一次是“先直行再加速右转撞车”的续段（−3132），把 CK 的均值拉到 **−1592.8**；而左变道（CL）均值 −612.2，于是选了左变道。t=21 s 同理（CK 均值 −463.4 vs CR −235.9）。
2. **正确值应是“最优续段”**：t=8.5 时 CK 的最优续段是 **−53.2**，CL 是 **−197.3**；t=21 时 CK 是 **−2.8**，CR 是 **−174.1**。按 max 选，这两次多余变道都会消失。
3. **不要只做 max 备份**：CK 的最好续段只被采到 1 次（N=2），换工况就可能采不到。正确做法是 **A（根节点重估）+ 每个首动作一条确定性续段（per-root beam）**；宽 beam 只做离线 oracle。
4. Step 1 已加好**环境变量开关** `RP_MCTS_TRACE=1` 的观测日志（Node 的 `Gmax/Gmin`），**不改决策**；本文 §6 有复现命令。

---

## 1. 背景：问题是什么

滚动时域规划的首动作价值应为：

```
J(a1) = max_{a2..aH} Σ γ^{k-1} R(s_k, a_k)
```

当前实现（`long_horizon_planner.cpp` 的 `run_mcts`）：

- 每个节点 `V` 是所有访问样本的**平均**；
- 根节点按 `V` 选动作；
- 每条搜索边是确定性的，但**续段是采样出来的**（rollout 默认延续当前动作，非法时随机）；
- 于是 `V(CK)` 混入了 `CK→加速右转→撞 a3` 这种任何理性策略都不会选的续段。

`edge()` 里 `−3132` 的来源：`CK` 之后接 `AR`（右换道+加速），撞上右道 a3，碰撞惩罚 −8000 × γ^k，叠加车道/速度项后约 −3132。

---

## 2. Step 1 已验证：现场数字逐项对上

### 2.1 诊断实现（已提交，保留）

`cpp_port/src/long_horizon_planner.cpp`：
- `Node` 增加 `double Gmax / Gmin`（备份时记录每个节点所有访问的最大/最小回传值）；
- 加 `mcts_trace_enabled()`（读环境变量 `RP_MCTS_TRACE`，只读一次）；
- 搜索结束后打印每个根子节点：`a / N / mean / max / min`；
- 规划结束后打印 `chosen / y_end / nodes`；
- **不参与任何决策**；不设环境变量时行为与之前完全一致。

`cpp_port/src/long_horizon_planner.hpp`：新增诊断成员 `double dbg_t_`。

### 2.2 t=8.5 s（回中后第一次左变道）

```
[MCTS] t=8.500 lane=0 last=1 H=6 legal=9
  a=1 N=2   mean=-1592.818 max=-53.236   min=-3132.399   ← CK（保持中道）
  a=4 N=130 mean=-612.153  max=-197.314  min=-3180.043   ← CL（左变道）
  ...
[MCTS] t=8.500 chosen=4 y_end=3.582
```

| 现场说法 | 代码实测 | 字段 |
|---|---|---|
| 连续中道 −53 | **−53.236** | `a=1 max` |
| 持续左道 −197 | **−197.314** | `a=4 max` |
| 先直行再加速右 −3132 | **−3132.399** | `a=1 min` |
| 直行被拉到 −1593 | **−1592.818** | `a=1 mean`（= (−53.236 + −3132.399)/2） |

### 2.3 t=21 s（回中后右变道）

```
[MCTS] t=21.000 lane=0 last=1 H=6 legal=9
  a=1 N=4   mean=-463.386 max=-2.797   min=-648.862   ← CK
  a=7 N=137 mean=-235.906 max=-174.120 min=-739.624   ← CR（右变道）
[MCTS] t=21.000 chosen=7 y_end=-3.582
```

| 现场说法 | 代码实测 | 字段 |
|---|---|---|
| 连续中道 −2.8 | **−2.797** | `a=1 max` |
| 持续右道 −174 | **−174.120** | `a=7 max` |
| 直行被拉到 −463 | **−463.386** | `a=1 mean`（4 个样本里 3 个坏样本） |

### 2.4 两个放大现象（很重要）

1. **访问次数极度倾斜**：t=8.5 的 150 次迭代里 `a=4` 占 130 次、`a=1` 只有 2 次；t=21 的 `a=7` 占 137 次、`a=1` 只有 4 次。非优势动作的均值只有 1–4 个样本，**没有统计意义**。
2. **UCB 负反馈**：CK 均值被坏样本拉低 → UCB 不再访问 CK → 均值永远坏。**加迭代次数救不了**（已在 1000 次迭代下验证结果不变）。

### 2.5 “按 max 选”的预演

| t | 当前（mean） | 按 max 应选 | 备注 |
|---|---|---|---|
| 8.5 | a=4 (CL) −612 | **a=1 (CK) −53.2** | 左变道被抑制 |
| 21.0 | a=7 (CR) −236 | **a=1 (CK) −2.8** | 右变道被抑制 |
| 22.5 | a=7 (CR) −199 | **a=1 (CK) −130.7**（CR −134.9） | 已开始右移也会被拉回 |
| 13.0 | a=7 (CR) −215.8 | a=7 −180.6（CK −181.4） | 这是“从左道回中”的合法动作，应保留 |

---

## 3. 修改方向（定稿）

**做 A + per-root beam；C 只做离线 oracle。不要 C-only。**

| 方案 | 是否采用 | 理由 |
|---|---|---|
| A：根节点按最优续段重估 | ✅ 主线 | 直接消除均值污染；保留 MCTS 叙事 |
| per-root beam（w=5）作为续段评估器 | ✅ 主线 | 不依赖树的采样（CK 最好续段只被采到 1 次） |
| C：全宽 beam 作为离线 oracle（w=50） | ✅ 仅离线 | 量化 regret，论文证据 |
| C-only：beam 取代 MCTS 决策 | ❌ 不采用 | 会在“先换道后避险”的场景把唯一安全序列剪掉，且推翻 Ch3 的 MCTS 叙事 |

**关键设计**：A 是“接口”（怎么比首动作），beam 是“续段评估器”。把 beam 限制在每个首动作内部，就既不会剪掉整个首动作，也不依赖树采样。

---

## 4. 具体实现设计

### 4.1 新增配置项（`include/risk_planner_api.h` 的 `rp_mcts_params` 末尾）

```c
    int root_eval_mode;   /* 0 = 现状（按 mean，默认，保持兼容）
                             1 = 树贪心续段
                             2 = per-root beam 续段（推荐） */
    int root_beam_width;  /* mode=2 时的 beam 宽度，建议 5（3~8 可调） */
```

- 默认 `0`，保证旧结果可复现；实验里显式设 `2`。
- 同步更新 `python/risk_planner.py` 的 `RpMctsParams._fields_`（顺序必须一致）。
- 结构体布局会变，DLL / Python / 测试必须一起重编译。

### 4.2 实现位置

全部放在 `LongHorizonPlanner::run_mcts` 内（`edge` 是捕获了风险场/动作集的 lambda，必须复用）：

1. 搜索循环（现有 UCB 树）**保持不变**；
2. 搜索结束后，若 `root_eval_mode != 0`，执行根节点重估；
3. 用重估得到的最优动作序列生成 `out.actions` 与 `cp_x/cp_y/cp_yaw/cp_v`（**不要再用树策略 walk 生成轨迹**）；
4. 仍走现有的 Bezier / linear 整形代码。

### 4.3 伪代码

```cpp
struct SeqResult {
    int a1 = -1;
    double J = -1e300;
    int acts[RP_MAX_ACTIONS]{};   // 6 个阶段动作
    double st[RP_MAX_HORIZON][4]{}; // 各阶段末状态（Frenet s,d,yaw,v），用于生成轨迹
    int n = 0;
};

auto eval_sequence = [&](int a1, SeqResult &out) {
    // 第 1 段
    double st0[4] = {ego_sd_xy[0], ego_sd_xy[1], ego_sd_xy[2], ego_sd_xy[3]};
    double st1[4]; bool term0 = false;
    const double R0 = edge(st0, a1, ctx.last_action, 1, st1, term0);
    if (term0) { out.J = R0; out.n = 1; out.acts[0] = a1; copy(st1, out.st[0]); return; }

    if (C.root_eval_mode == 1) {
        // 树贪心：沿 tree[0].ch[a1] 往下，每层取 mean 最高的已访问子节点；
        // 若子节点缺失或未访问，用 edge 在合法动作里取即时回报最大者。
        ...
    } else {
        // per-root beam：宽度 w，阶段 2..H
        struct B { double st[4]; double G; int prev; int acts[6]; int n; };
        B cur[8], nxt[72];
        // 初始化 cur[0] = {st1, R0, a1, [a1], 1}
        for (int k = 2; k <= H; ++k) {
            int m = 0;
            for (each b in cur)
                for (each legal a) {
                    double sn[4]; bool term = false;
                    double R = edge(b.st, a, b.prev, k, sn, term);
                    double G = b.G + pow(gamma, k-1) * R;
                    nxt[m++] = {sn, G, a, b.acts + a, b.n+1};
                    if (term) { /* 终端候选也保留，参与比较 */ }
                }
            sort nxt by G desc; keep top w into cur;
        }
        // out = cur[0] 的序列
    }
};

// 对每个合法首动作评估
SeqResult best;
for (k in legal_idx) { SeqResult r; eval_sequence(k, r); if (r.J > best.J) best = r; }

// 用 best 填 out.actions 与 cp_*
```

注意：
- `edge` 内部用 `ctx.root_lane` 计算 `d_tgt`，与现状一致；本步**不要**改动作语义（相对车道的改动留到 Step 5）。
- `H = 6`、`*_MAX_ACTIONS = 8`，数组容量足够。
- beam 里每个候选要带 `prev`（上一动作）以正确计算舒适性代价。
- 终端候选（碰撞/越界）保留并按 G 排序，不要提前丢掉。
- `gamma` 的指数：与现有 backup 的 `G = R + γG_next` 等价，用 `pow(C.gamma, k-1)`。
- 重估过程**不使用 RNG**，保证确定性。

### 4.4 轨迹生成的一致性

现在 `out.plan` 来自树策略 walk（`tree[node].st`）。改成用 `best.st[]` 的 7 个控制点（起点 + 6 个阶段末状态）走同一套 Bezier/linear 整形。否则会出现“首动作换了、轨迹还是旧的”这种不一致。

### 4.5 诊断输出（保留 Step 1 的开关，新增一行）

```cpp
if (mcts_trace_enabled()) {
    std::fprintf(stderr, "[ROOTEVAL] t=%.3f mode=%d w=%d best=%d J=%.3f second=%d J2=%.3f\n", ...);
}
```

---

## 5. 分步实施计划与验收

### Step 2a（最小改动，先验证假设）：树贪心续段

- `root_eval_mode=1`；
- 成本约 +54 次 edge（+6%）；
- 验收三个快照：
  - t=8.5 → `chosen=1`（CK），`y_end≈0`；
  - t=21.0 → `chosen=1`；
  - t=13.0 → 仍 `chosen=7`（合法回中）。
- 如果 t=8.5/21 已修好，说明方向正确；但**不要就此收工**，因为 CK 的最好续段是“运气采到的”。

### Step 2b（主线）：per-root beam（w=5）

- `root_eval_mode=2, root_beam_width=5`；
- 成本约 9×5×5×9 ≈ 2025 次 edge（约 2.2× 现状）；
- 验收同上，并加：
  - 规划耗时 `plan_ms` 均值 < 10 ms、最大 < 50 ms；
  - `RP_MCTS_TRACE` 里 `[ROOTEVAL]` 的 `J` 与 `[MCTS]` 的 `max` 接近（说明重估覆盖了树的最好样本）。

### Step 3：宽度与稳定性

- 扫 `w ∈ {3, 5, 8, 10}`，记录规划耗时与三个快照的选择；
- 选一个“行为稳定 + 耗时 < 10 ms”的宽度（建议 5）。

### Step 4：离线 oracle 与 regret

- 实现一个**不接入实时回路**的宽 beam（w=50）函数，输入为记录的状态（可从 `RP_MCTS_TRACE` 的帧重建，或直接复用 `eval_sequence` 的接口）；
- 对 20–30 个关键帧（含 t=8.5、13、21、22.5 和 CI-6/CI-7 的切入帧）计算：
  `regret = J_beam50 − J_method`；
- 验收：regret 的中位数 < 5%，最大值 < 10%；否则加宽 beam 或把 C 作为 fallback。

### Step 5（配套，非根治）

- `w_lane` 0.5 → 5（诊断显示 5 就能压住平局）；
- 动作目标改**绝对车道**，或换道完成前冻结目标（解决 `root_lane` 翻转导致的“回中变左移”）；
- 舒适性在**发起换道**时收费，而不是“动作变化”时收费；
- 车道判定滞回 0.7·LW → 0.5·LW。

### 全量回归（每一步都跑）

```powershell
ctest --test-dir G:\risk\final\experiments\out\build\vscode --output-on-failure   # 4/4，port_parity 55 PASS
```

行为验收：

| 场景 | 指标 | 期望 |
|---|---|---|
| CH5 S1-dense（3 seeds） | 末端 \|y\|、lane_changes、dx | \|y\|≤0.3、lane_changes ≤ DP+1、dx 不低于改前 |
| CH3 S1-dense MCTS | 回到中道 | 末端 \|y\|≤0.3 |
| CH5/CH4 CI-6、CI-7 | collision、min_gap、min_ttc、h_min | 不劣于改前 |
| 全场景 | plan_ms mean/max | <10 / <50 ms |

---

## 6. 复现 Step 1 与运行命令

### 6.1 构建（沙箱必须提权）

```powershell
$env:PATH = "C:\ProgramData\MATLAB\SupportPackages\R2020b\3P.instrset\mingw_w64.instrset\bin;C:\Program Files\CMake\bin;" + $env:PATH
cmake --build "G:\risk\final\experiments\out\build\vscode" -j 4
```

> 本会话 workspace-write 下**无法启动任何外部进程**（g++/cmake/exe 都会报 `\\.\pipe\LOCAL\dotnet_... denied`）。每次 build/run 都要在工具调用里加 `sandbox_permissions: "danger-full-access"` + 中文 justification。

### 6.2 采集根节点日志

```powershell
$od = "G:\risk\final\experiments\results_cpp\mcts_trace"
New-Item -ItemType Directory -Force -Path $od | Out-Null
$env:RP_MCTS_TRACE = "1"
& "G:\risk\final\experiments\out\build\vscode\rp_sim_runner.exe" `
  --suite ch5 --case CH5_S1-dense_joint_run1 --plant bicycle --out $od `
  1> "$od\stdout.log" 2> "$od\trace.log"
```

- 必须**先建目录再重定向**，否则 PowerShell 会在 exe 创建目录前就失败（已踩过）。
- 期望在 `trace.log` 里看到 `[MCTS] t=8.500 ... a=1 N=2 mean=-1592.818 ...` 和 `[MCTS] t=21.000 ...`。
- 批量跑时**不要**设 `RP_MCTS_TRACE`（日志量大、影响计时）。

### 6.3 快速单帧验证（可选）

`experiments/_diag/diag_mcts_root.cpp` 是一个只调用 `rp_*` 接口的独立诊断程序（不参与算法），可复现 6.0–8.5 s 的动作选择；编译命令见该目录 `build.log`。它现在没有 `[MCTS]` 内部值，只用于行为对比，可保留或删除。

---

## 7. 已知坑与不要做的事

1. **不要只把备份改成 max 就结束**：CK 的最优续段只被采到 1 次（N=2），换工况可能采不到；必须有确定性续段。
2. **不要用 C-only**：beam 的累计回报剪枝会在第 2–3 层剪掉“先换道、后避险”的序列（换道即时代价为负），CI-6/CI-7 这类场景会失效。
3. **不要动 `edge()` 的奖励结构**（本步只改“怎么选首动作”，隔离变量）；`w_lane` 等配套放到 Step 5。
4. **轨迹必须来自重估序列**：否则首动作与 `out.plan` 不一致，MPC 会跟旧轨迹。
5. **beam 里每个候选要带 `prev` 动作**，否则舒适性算错。
6. **终端候选（碰撞/越界）要保留参与排序**，不要提前丢。
7. **重估必须确定性**（无 RNG），否则又引入采样噪声。
8. **注意耗时**：w=10 时约 4000 次 edge，可能超过 50 ms；先测再定。
9. **结构体布局会变**（新增两个字段）：DLL、Python ctypes、`test_ch5_python_dll` 必须一起重建。
10. **不要动**：`c_generated_code`、acados 安装、三个原始工程目录、CarSim 配置。
11. **没有 git**：大改前把 `long_horizon_planner.cpp/.hpp` 备份为 `*.bak_20261130`。
12. **保留 Step 1 的 `RP_MCTS_TRACE`**：后续每一步验收都要用它对照 `mean/max/min`。

---

## 8. 文件索引

| 路径 | 说明 |
|---|---|
| `cpp_port/src/long_horizon_planner.cpp` | `run_mcts`（搜索/备份/根选择/轨迹生成）；Step 1 诊断已加 |
| `cpp_port/src/long_horizon_planner.hpp` | `dbg_t_`；新增配置项无需改这里 |
| `cpp_port/src/planner_core.cpp` | `rp_default_config` 里加 `root_eval_mode=0, root_beam_width=5` |
| `cpp_port/include/risk_planner_api.h` | `rp_mcts_params` 末尾新增两个字段 |
| `cpp_port/python/risk_planner.py` | `RpMctsParams` 同步字段 |
| `cpp_port/tests/test_port_parity.cpp` | 现有 MCTS 断言（`ymax>1.5`）、R1 回中测试；改后需重跑 |
| `experiments/results_cpp/mcts_trace/trace.log` | Step 1 实测日志（t=8.5、t=21 证据） |
| `experiments/_diag/diag_mcts_root.cpp` | 只读诊断程序（可删） |
| `experiments/docs/HANDOFF_R1_CH5.md` | 上一阶段交接（R1 + Ch5 工况集） |

---

## 9. 交接自检清单（5 分钟）

- [ ] `cmake --build .../out/build/vscode -j4` 退出码 0
- [ ] `ctest ...` 4/4，`port_parity` 55 PASS
- [ ] 设 `RP_MCTS_TRACE=1` 跑 `CH5_S1-dense_joint_run1`，`trace.log` 里能复现 `a=1 N=2 mean=-1592.818 max=-53.236 min=-3132.399`
- [ ] 确认 t=8.5 `chosen=4`、t=21 `chosen=7`（复现问题）
- [ ] 备份 `long_horizon_planner.cpp/.hpp`
- [ ] 按 §4 加配置项 → Step 2a（树贪心）→ 三帧验收 → Step 2b（beam）

---

## 10. 给接手智能体的沟通约定

- 全程中文；术语可中英混用（MCTS/CK/CL/CR/beam/regret）。
- 每完成一步报告：**改了什么 + 三帧/全量实测数字 + 产物路径 + 下一步**。
- 三帧验收是硬门槛：t=8.5 选 1、t=21 选 1、t=13 选 7；不通过不要进入调参。
- 如果 Step 2b 在某个场景让安全性变差（CI-6/CI-7 碰撞增加），**优先保安全**，把该场景加进回归集并降 beam 宽度，不要为了“少换道”牺牲碰撞率。
- 论文表述可直接用：
  > 滚动时域下首动作的价值应为其后最优续段的回报；MCTS 的均值备份估计的是探索策略的期望回报，适用于随机/对抗环境，不适用于确定性单智能体规划。本文采用根节点最优续段重估（per-root beam），并以宽 beam 作为离线近似最优基线量化 regret；DP 的 Bellman 最优备份天然不受该问题影响。
