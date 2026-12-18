# Git 提交核验与论文工程版本管理

2026-12-18，本次检查只读取原仓库，未改写原提交，未修改原仓库的远程配置、全局配置、分支、索引或工作文件，也未向外发送工程。

## 1　本地提交成功，未发现远端

| 项目 | 核查结果 |
|---|---|
| 实际仓库 | `G:\risk\final\experiments`。`G:\risk` 与 `G:\risk\final` 不是该仓库根 |
| 所在分支 | `master` |
| HEAD | `e44646a312a24a228e400ab163d495c74c52e921` |
| 提交时间 | 2026-12-18 15:55:28 +08:00 |
| 标题 | `initial commit: final Graduation Project code version1.0` |
| 提交数与规模 | 初始提交 1 个，127,434 个路径，111,392,395 行插入。按目录树汇总展开文件约 23.121 GiB，重复内容按路径分别计数 |
| 完整性 | HEAD 解析为提交，`git fsck --connectivity-only --no-dangling` 通过。检查时已跟踪改动 0，未跟踪 0 |
| 远程 | `git remote -v` 无输出，引用只有 `refs/heads/master`，未发现 upstream 或远端跟踪分支 |
| 网页 | 当前没有可从此仓库确认的网页提交地址。若另外通过其他目录或网页上传过，需要用那个仓库的提交记录按完整散列核实 |
| 本地对象 | 检查初期 Git 报告约 5.15 GiB 松散对象，另有临时 pack。后台整理可能改变占用，不把对象占用当成网络传输量。没有手动清理 `.git` |

**原提交与论文交付版本有区别。** 原提交的目录树覆盖 `experiments`。第二章入选模型的实际目录 `G:\risk\MGS-Traj-HighD` 在仓库外，初始提交不能单独恢复该模型。提交内有候选补丁和试验记录，但原 `cpp_port` 仍是基础工程，入口、场景和修正控制器分散。独立的 `THESIS-1.0.0` 已集成这几部分。请勿把旧提交号标为本次新工程的 Git SHA。

## 2　为什么只选那四个文件夹仍然过大

| 原目录 | 路径数 | 展开大小 MiB | 对最终项目的处理 |
|---|---:|---:|---|
| `results_cpp` | 101,018 | 21,535.69 | 只带主表、参数、分析代码、必要消融与运行适配。不能整目录提交，也不能直接整目录忽略 |
| `out` | 24,535 | 1,931.54 | 排除编译目录、临时文件、node_modules 和中间导出物 |
| `MCTS_risk-based-CBF_exp` | 849 | 122.84 | 保留求解器生成 C/H、模型定义与相关代码。车辆模板随私有运行附件保存 |
| `outputs` | 165 | 49.42 | 舍弃历史输出，必要成品随附件 |
| `cpp_port` | 301 | 22.78 | 保留源码、头文件、测试、脚本及构建说明，不提交 build 产物 |
| `scenarios` | 3 | 3.18 | 选用必要的配置和分位数。排除原始交通数据压缩包 |
| `docs` | 42 | 2.80 | 留必要出处并补完整交接手册 |
| `scripts` | 55 | 0.77 | 保留共享入口及研究脚本，排除缓存 |
| `patch_ch34` | 47 | 0.15 | 保留历史补丁供核查，当前 C++ 定版不需再次套用旧补丁 |

仅 `results_cpp` 就占展开体积约 91%。其中 `results_cpp/mgs_online_1216/offline/highd_test.npz` 为 242,385,058 字节，约 231.16 MiB。GitHub 对普通 Git 的单文件上限为 100 MiB，直接推送包含这个对象的历史会遇到大文件限制。平台依据见 [GitHub 大文件说明](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)。没有先前上传记录时，保留旧本地仓库并另建精简仓库成本最低。仅在后续提交删除大文件，初始提交中仍保留该对象。`.gitignore` 只决定未跟踪文件是否参与新增，不移除已有历史。

## 3　交付和备份层次

1. `thesis_final_v1_git.zip` 是适合建立**独立私有源码仓库**的目录快照，不含 `.git`，具备复算十张表所需内容。源码树中的 `.gitignore` 按本版本文件清单限制已知目录的新增文件，并排除大文件类型。`.gitattributes` 保留源码字节，避免跨系统换行转换造成模型与版本校验失败。
2. `thesis_final_v1_runtime.zip` 是配套私有运行附件，含两阶段权重、车模参数模板、发布程序、归档图表和较大诊断输出。与源码包解压到同一上级目录即可组合。需确认模型和车辆输入使用权限后方可共享。
3. `evidence/CarSim180.zip` 为原始闭环档案，包含 180 次逐帧记录与 4 个对应的历史程序。单独备份，勿上传公开仓库。三层文件与散列详见 [清单](MANIFEST.json)。
4. `work/` 为本地再生目录，不计入版本。原始 highD、个人许可、第三方软件和安装库不用 Git 传递。审稿人如需验证，可以提供数据申请说明及获得授权后的重建步骤。公开前还应人工审查历史摘要、训练拆分信息、本地路径、生成代码许可和论文保密要求。

## 4　日后如需网页查看

原仓库可以在其目录里用下列只读命令再次核实。以下命令供在仓库所有者的正常用户会话中使用。

~~~powershell
Set-Location -LiteralPath 'G:\risk\final\experiments'
git log -1 --format="%H %ai %s"
git status --short --branch
git remote -v
git branch -avv
git fsck --connectivity-only --no-dangling
~~~

**推荐在全新目录解压精简包并建立新仓库。** 仅在确认目录内没有历史 `.git` 后运行下列步骤。原仓库仍作为完整备份保留。交付时没有代为提交或推送。

~~~powershell
Set-Location -LiteralPath 'G:\risk\thesis_final_v1'
python -B -X utf8 tools/verify.py --source
git init -b main
git add -- .
git diff --cached --stat
git diff --cached --name-only | Select-String '(^work/|^evidence/|node_modules|\.npz$|\.pt$|\.exe$|\.erd$|Run_all\.par$)'
~~~

最后一条期望不匹配任何文件。再人工检查待提交内容，确认只包含允许共享的文件后，可使用以下命令。使用实际空白私有仓库的地址替换占位符。**这些是将来发布的命令，本次没有执行。**

~~~powershell
git commit -m "Freeze thesis v1.0.0 with causal MGS and verified MPC"
git tag -a thesis-v1.0.0 -m "Thesis comparison, 180 paired-method runs"
git remote add origin <私有仓库的实际Git地址>
git push -u origin main
git push origin thesis-v1.0.0
git rev-parse HEAD
git ls-remote --heads origin main
~~~

核对最后两条返回的完整提交号是否一致。在有权限的网页会话中进入仓库提交列表即可查看。若是 GitHub，地址格式为 `https://github.com/<组织或账户>/<仓库>/commit/<新提交号>`。新仓库的提交号将不同于 `e44646a`。需要保留旧提交号时，应保留本地原仓库，不能同时删改初始目录树并维持原散列。

## 5　后续新增文件

交付版使用逐路径允许列表，防止重现把整个实验树加入 Git 的问题。给后续版本新增代码时运行 `git check-ignore -v 相对路径`，明确需要跟踪后增加对应允许规则，并以新版本登记变更。禁止用 `git add -f .` 粗暴绕过目录策略。个人修改交接稿、模型参数或源代码后校验出现差异是预期行为，须保留旧版再发布新的清单。

