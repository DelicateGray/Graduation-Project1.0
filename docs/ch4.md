[返回完整手册](../论文最终代码工程交接手册.md) · [工程首页](../README.md)

<a id="chapter4"></a>

## 第四章　固定车道参考下的风险感知预测控制与制动监督

本章回答两个问题。给定中间车道和目标速度，短时域控制器能否在突然切入时主动避让？遇到前车急刹时，哪些阶段依靠预测控制，哪些阶段由制动监督接管？

**本版的主要证据**取自 2026 年 12 月 18 日锁定的[三章逐次明细](../final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv)，筛选「第四章单独」。共 10 个场景、每场景 6 组，53/60 成功。CI-7 六组全部向右避让后回中，BR-02 六组都没有碰撞，但其中三组发生故障停车，S5-mixed 四组碰撞。下文的八方法实验属于早期独立验证，保留其版本和预测条件，单独成表。

### 4.1 运行边界与代码入口

| 比较对象 | 参考轨迹 | 近端控制 | 解释范围 |
|---|---|---|---|
| `ch3only` | 第三章风险 MCTS | 跟踪 MPC，掩码 1，基础安全监督，已修正求解设置 | 规划与跟踪基准 |
| `ch4only` | `RP_PLANNER_LANE`，编号 2，固定车道 | 跟踪 MPC 与核 v2 风险屏障，掩码 5，带增强监督 | 本章主方法 |
| `joint_k2` | 第三章风险 MCTS | 掩码同为 5，近端求解与监督还会读取规划意图 | 第五章联合方案 |

`ch4only` 的用例名虽以 `CH5_` 开头，运行中没有 UCT 搜索。程序每 0.5 s 更新规划接口，直道控制器每 25 ms 以当前实测位置重建未来节点，默认参考为 $X_k^r=X_0+v_d kT_s,\ Y_k^r=0,\ \psi_k^r=0,\ v_k^r=v_d$。限速监督随后可改变进度和目标速度。固定车道约束的是**参考**，车辆仍可偏离车道中心并跨线。道路两侧外边界才有车身四角硬约束。见[方法装配](../final/experiments/cpp_port/sim/scenarios/v2_scenarios.cpp#L420)、[核 v2 默认值](../final/experiments/cpp_port/sim/scenarios/v2_scenarios.cpp#L254)、[接口枚举](../final/experiments/cpp_port/include/risk_planner_api.h#L205)、[固定参考](../final/experiments/cpp_port/src/mpc_controller.cpp#L811)及[限速重定时](../final/experiments/cpp_port/src/mpc_controller.cpp#L873)。

**一帧的数据流**如下。

1. [主循环](../final/experiments/cpp_port/src/planner_core.cpp#L329)把观测和外部周车预测送进预测器。当前三章都采用冻结六维 MGS 和同一横向运动触发的纵向修正规则。历史未满 3 s 时用匀速外推。网络给出 5 s、5 Hz 的 25 个未来点，外部接口每 50 ms 更新一次。各方案独立闭环，自车状态分歧后观测和预测不保证相同。
2. 预测缓存 `P2` 含未来 0.05～3.05 s 共 61 点。冲突计算按快照年龄扣减相对时间，最多看到 3.0 s。`P1` 用快照首点和 `P2` 插值得到 0～1.25 s 的 51 个控制节点，节点 0 强制取本帧实测周车位置。新出现且没有快照的有效车在冲突分支按当前速度外推。这里的 P1、P2 是数组名，和冻结程序的版本名分开理解。见[时间对齐](../final/experiments/cpp_port/src/predictor.cpp#L258)、[冲突时域](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L93)、[控制参数](../final/experiments/cpp_port/src/mpc_controller.cpp#L490)。
3. [控制器入口](../final/experiments/cpp_port/src/mpc_controller.cpp#L648)计算基础冲突幅值和预测节点参数，筛选可补偿的前车，判断是否进入制动或故障停车。正常求解时先构造参考，再补充局部切入保护、道路法向和代价参考，最后执行 SQP-RTI。制动通道可以跳过求解，直接给 CarSim 转角和四轮扭矩。
4. [求解输出](../final/experiments/cpp_port/src/mpc_controller.cpp#L1191)取预测第 1 节点的执行器状态，恢复物理单位，并保留给下一帧。下次测量由 CarSim 返回。下述动力学用于 MPC 内部预测，CarSim 负责被控车辆的动态响应。

### 4.2 预测模型、代价与限制

#### 4.2.1 车辆与执行器

取世界坐标 $X,Y$、车身航向 $\psi$、车体系速度 $v_x,v_y$、横摆角速度 $r$，以及归一化执行器状态 $z=(z_\delta,z_{fl},z_{fr},z_{rl},z_{rr})$。共 11 个状态。5 个决策输入 $u=\dot z$ 是归一化变化率。每区间用即将施加的转角和扭矩计算力，索引 $j$ 按左前、右前、左后、右后排列。

$$
\delta^+=0.1(z_\delta+T_s u_\delta),\qquad
T_j^+=100(z_j+T_s u_j),\qquad F_{x,j}=T_j^+/R_e .
$$

$$
\alpha_f=\frac{v_y+l_f r}{v_x+0.1}-\delta^+,\qquad
\alpha_r=\frac{v_y-l_r r}{v_x+0.1},\qquad
F_{yf}=-2C_f\alpha_f,\qquad F_{yr}=-2C_r\alpha_r .
$$

$$
\begin{aligned}
\dot X&=v_x\cos\psi-v_y\sin\psi,&
\dot Y&=v_x\sin\psi+v_y\cos\psi,&\dot\psi&=r,\\
\dot v_x&=(\textstyle\sum_j F_{x,j}-F_{yf}\sin\delta^+)/m+v_y r,\\
\dot v_y&=(F_{yr}+F_{yf}\cos\delta^+)/m-v_x r,\\
\dot r&=(l_f F_{yf}-l_r F_{yr})/I_z,&\dot z&=u .
\end{aligned}
$$

实际生成器采用单步单级显式 Runge–Kutta，即 $x_{k+1}=x_k+T_s f(x_k,u_k)$。横摆力矩未单独加入左右轮扭矩差项。线性侧偏模型和分母中的 $+0.1$ 只适合解释当前预测器，接近静止时应专门检查线性化质量。见[模型第 35–66 行](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L35)、[生成步长](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L453)、[生成积分选项](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L971)。

| 参数 | 数值 | 实现位置 |
|---|---|---|
| 质量、横摆惯量 | 1,430 kg，2,059.2 kg·m² | [预测模型](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L36) |
| 质心至前、后轴的距离，车轮半径 | 1.05、1.61、0.325 m | [车辆参数](../final/experiments/cpp_port/src/planner_core.cpp#L249) |
| 前、后侧偏刚度系数 | 72,000、57,662 N/rad，轴力表达式另乘 2 | [轮胎力](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L49) |
| 自车长、宽，车道宽，道路半宽 | 4.69、1.85、3.50、5.25 m | [自车](../final/experiments/cpp_port/src/planner_core.cpp#L249)与[道路](../final/experiments/cpp_port/src/planner_core.cpp#L172) |
| 标准路面附着系数、期望速度 | 0.85，60 km/h，初始及周车速度按各场景读取 | [场景记录](../final/experiments/results_cpp/chapters_qp_1218/cases.json) |
| 控制周期、区间数、时域 | 0.025 s，50，1.25 s。共 51 个状态节点 | [实际生成代码](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L453) |

#### 4.2.2 优化目标

设 $e_k=(X-X^r,Y-Y^r,\psi-\psi^r,v_x-v^r)_k$，$d=n^\top(X,Y)^\top-b$ 是质心相对道路中心的法向距离，$B(d)=\operatorname{sgn}(d)\max(|d|-4,0)$。用 $\|a\|_W^2=a^\top W a$ 表示加权平方。按 acados 的非线性最小二乘及阶段缩放，目标可以写为

$$
\begin{aligned}
J={}&\sum_{k=0}^{49}T_s\left[\frac12\big(\|e_k\|_Q^2+
 \|u_k-u_k^r\|_R^2+60000 B(d_k)^2\big)+P(s_k^-,s_k^+)\right]\\
 &+\frac12\left(\|e_{50}\|_Q^2+60000 B(d_{50})^2\right),\\
Q={}&\operatorname{diag}(40,1200,40,40),\quad R=\operatorname{diag}(2500,50,50,50,50),\\
P={}&\sum_{j=1}^{6}\left(10^6s_j^-+10^5s_j^++500[(s_j^-)^2+(s_j^+)^2]\right),\quad s^\pm\ge0 .
\end{aligned}
$$

以上只列非零权重。通常 $u^r=0$，制动后低速跟车可能给定衰减的转角变化率参考。六组松弛对应合成风险行及五个备选椭圆行，实际由掩码选择有效侧。当前 NP40 把最小二乘末项给了道路舒适带，**没有另外加一项周车风险代价**。风险通过约束及其松弛惩罚影响解。核对[建模权重与松弛](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/exp_build_solver.m#L84)、[生成的阶段及终端权重](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L476)、[生成的松弛系数](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L595)、[关闭旧风险代价槽](../final/experiments/cpp_port/src/mpc_controller.cpp#L506)、[实际参考](../final/experiments/cpp_port/src/mpc_controller.cpp#L967)。

| 约束 | 当前实现 |
|---|---|
| 初始条件 | 实测位姿、速度、横摆角速度和上次实际执行器状态，节点 0 上下界相等 |
| 中间节点执行器箱约束 | $\lvert z_\delta\rvert\le7,\ \lvert z_j\rvert\le3.05$，物理量对应 0.70 rad、305 N·m |
| 控制率 | $\lvert u_\delta\rvert\le7,\ \lvert u_j\rvert\le5$，对应 0.70 rad/s、500 N·m/s |
| 阶段约束 0、1 行 | 前、后侧偏角绝对值不超过 0.12 rad |
| 第 2～7 行 | 第 2 行为合成风险 CBF，只保留下界 0，可软化。第 3～7 行为对照方法的五个椭圆约束，核 v2 屏蔽其上下界 |
| 第 8～11 行与终端四角 | 令 $e_\psi=(\cos\psi,\sin\psi)$，$f_\psi=(-\sin\psi,\cos\psi)$。四个符号组合的 $d\pm (L/2)n^\top e_\psi\pm (W/2)n^\top f_\psi$ 均在 $[-5.25,5.25]$ m。质心 ±4 m 为舒适带 |

行号采用 C++ 零起始编号。硬约束指优化问题内没有对应松弛，仍需对实际车辆轨迹检查越界。见[生成状态与输入界](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L753)、[角点构造](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L143)、[运行边界覆盖](../final/experiments/cpp_port/src/mpc_controller.cpp#L373)、[终端与阶段设置](../final/experiments/cpp_port/src/mpc_controller.cpp#L469)、[掩码](../final/experiments/cpp_port/src/mpc_controller.cpp#L116)。紧急制动执行器另有扭矩限制。

### 4.3 从周车轨迹构造风险屏障

#### 4.3.1 预测接触时间与冲突幅值

对每辆有效周车单独处理。自车按当前世界速度直线外推，航向固定。周车以当前坐标为起点，沿预测折线逐段平移，每段采用轨迹切线方向。代码用自车与周车各自的纵横两个轴，合计四轴做移动有向矩形相交检测。设某段归一化时间为 $\lambda\in[0,1]$，相对初始位移为 $\Delta p$，该段相对位移增量为 $\Delta s$。每个候选轴 $n$ 需满足

$$
\big|n^\top(\Delta p+\lambda\Delta s)\big|\le R_e(n)+R_i(n),\qquad
R_j(n)=\frac{L_j}{2}|n^\top e_{\psi_j}|+\frac{W_j}{2}|n^\top f_{\psi_j}|.
$$

这里 $R_j(n)$ 是车体在轴上的投影半径。对自车使用有效宽度 $\max(W_e,2d_{\rm enter}-W_i)$，$d_{\rm enter}=1.75$ m。四个时间区间交集的最早时刻即该段首次接触。搜索至 3 s，当前已重叠取 0，未接触取无穷大。记结果为 $\tau_i$，基础幅值为

$$
a_i^{\rm conflict}=a_0+g\max(0,1-\tau_i/T_{\rm ref}),\qquad
a_0=0,\quad g=1.5,\quad T_{\rm ref}=4\,\mathrm{s}.
$$

4 s 是幅值衰减尺度，实际接触搜索只进行到 3 s。目标刚进入搜索窗时，幅值可以从 0 变为接近 0.375。此处的预测接触时间和实验表中按纵向闭合速度计算的最低 TTC 含义不同。见[区间相交](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L23)、[接触与幅值](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L73)、[世界速度及预测年龄](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L289)。

#### 4.3.2 旋转紧支撑核与局部切入增强

每个节点存 40 个参数。0～19 依次放 5 辆车的 $(X_i,Y_i,a_i,\sigma_i)$，20～23 放旧代价槽、$\gamma$、风险阈值、椭圆系数，24～28 放道路法向、偏置与自车半长半宽，29～33 放周车核朝向，34 放共享半宽，35～39 放各车半径增量。无效槽的幅值为 0。该布局见[模型参数](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L7)、[局部半径偏移](../final/experiments/cpp_port/src/conflict_amplitude.hpp#L11)和[填充过程](../final/experiments/cpp_port/src/mpc_controller.cpp#L490)。

令第 $k$ 个节点的相对坐标在核坐标系中为 $(u_i,v_i)^\top=\operatorname{Rot}(-\phi_i)(X-X_i,Y-Y_i)^\top$。这里 $u_i$ 为纵向距离，和前述控制率向量分开使用。前方判断取周车与自车相对位置在自车航向上的投影大于 $10^{-9}$ m。前方车辆起始用实测航向，后续用有效预测切线，微小位移时延续上一角度。其他车辆初始使用世界轴方向，已识别切入的收尾阶段另有朝向连续处理。见[朝向计算](../final/experiments/cpp_port/src/kernel_orientation.hpp#L26)。

$$
\begin{aligned}
s_{i,k}&=\sum_{\ell=1}^{k}\|p_{i,\ell}-p_{i,\ell-1}\|_2,\qquad
\sigma_{i,k}=\max(0.05s_{i,k}+0.5,3.0)\,\mathrm m,\\
K_i&=a_{i,k}\exp\left(-\frac{u_i^2}{2(5\sigma_{i,k})^2}\right)
       \left[\max\left(0,1-\frac{v_i^2}{\rho_{i,k}^2}\right)\right]^3,\\
S&=\operatorname{clip}\Big(\sum_iK_i,0,10^4\Big),\qquad
R=\frac{S}{1+S},\qquad h=0.20-R .
\end{aligned}
$$

纵向标准差下限为 15 m。横向超过支撑半宽后该车贡献为零，三次幂保证边缘处一、二阶导数连续。$h\ge0$ 在有效区间等价于 $S\le0.25$。该条件不规定以米为单位的碰撞净距。见[核与归一化](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L68)和[节点累计路程](../final/experiments/cpp_port/src/mpc_controller.cpp#L539)。

**切入保护的顺序**会影响复现结果。

1. 先以道路法向位置判断目标在自车哪一侧。若横向中心差大于自车半宽，且预测窗内该目标向自车一侧行进至少 0.10 m，则判定存在切入趋势。相邻控制帧还核对目标尺寸和外推位置，长宽变化各小于 0.10 m，位置误差不超过 0.50 m。见[身份及趋势](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L151)。
2. 对每个节点计算车体净距 $d_g$，令 $q=\operatorname{clip}[(0.90-d_g)/0.30,0,1]$，近擦权重 $w(q)=q^2(3-2q)$。距离不超过 0.60 m 时取 1，达到 0.90 m 时归零。对仍有切入趋势者检查自车参考路径，对连续识别者再检查上一帧 MPC 的可执行路径，取两者最大值 $w_{i,k}$。失去连续有效解时清除收尾状态。见[几何与过渡](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L56)、[收尾记忆](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L237)、[连续有效解判定](../final/experiments/cpp_port/src/mpc_controller.cpp#L666)。
3. 当前共享半宽为 2.20 m，局部最大半宽为 2.80 m。按 $\rho_{i,k}=2.20+0.60w_{i,k}$ 与 $a_{i,k}=\max(a_i^{\rm conflict},A_{i,k}w_{i,k})$ 更新。常规 $A_{i,k}=1$。**固定车道直道模式**对已识别、近擦权重为正且启用扩核的目标，以 $\phi\leftarrow\phi+w_{i,k}\operatorname{wrap}(\psi_i-\phi)$ 连续过渡至该节点周车朝向，并令 $A_{i,k}=1+0.5\min(1,|\psi_i|/0.15)$。见[实际分支](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L247)。
4. 规划模式为 MCTS 时才可进入额外的平行车近擦增强和双车夹逼通道判断。固定车道模式另有上一步的航向增强。因此，第四章与联合即使都显示掩码 5，也不能把两者差值全部解释为是否调用 MCTS。参见[平行车分支](../final/experiments/cpp_port/src/conflict_amplitude.cpp#L195)、[通道判断](../final/experiments/cpp_port/src/brake_supervisor.hpp#L158)。

#### 4.3.3 梯度屏障和前车平移补偿

在每个局部线性化区间固定周车节点参数，CasADi 生成的基础屏障为 $b_0=-\nabla_{X,Y}R^\top v_w+\gamma h$，其中 $v_w=(\dot X,\dot Y)^\top,\ \gamma=0.25\,{\rm s}^{-1}$。若 $0<S<10^4$，则 $\nabla R=\sum_i\nabla K_i/(1+S)^2$。C++ 在符合条件的区间补上前车中心的纵向平移项

$$
b=b_0+\frac{\sum_i c_i\,\partial_X K_i}{(1+S)^2},\qquad b+s_2^-\ge0 .
$$

$s_2^-$ 指零起始的第 2 条非线性约束所配下侧松弛。令 $c_i$ 为加权后的前车核中心速度。核中心和自车一起前进时，补偿使梯度项更接近相对运动。程序还把补偿对 $X,Y$ 的偏导写入约束雅可比。在原始总风险为零或达到截断上限时，补偿项为零。见[符号模型](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L106)、[补偿值和导数](../final/experiments/cpp_port/src/lead_transport.hpp#L33)、[求解期间回调](../final/experiments/cpp_port/src/lead_transport.hpp#L99)。

- 仅对核 v2 直道、有效快照、位于前方、当前横向差小于半车道、$|v_{y,i}|\le0.05$ m/s、$|\psi_i|\le0.01$ rad 的目标筛选。该区间还须满足基础幅值为正且预测纵向速度为正。筛选发生在逐节点切入增强之前。[筛选和赋值](../final/experiments/cpp_port/src/mpc_controller.cpp#L711)
- 令 $D$ 为区间两端预测横向位置相对当前周车位置的最大绝对漂移，即 $\max(|Y_{i,k}-Y_i^{\rm obs}|,|Y_{i,k+1}-Y_i^{\rm obs}|)$。设 $q_c=\operatorname{clip}[(0.10-D)/0.05,0,1]$，$c_i=q_c^2(3-2q_c)(X_{i,k+1}-X_{i,k})/T_s$。5 cm 内完整补偿，10 cm 起关闭。见[平滑系数](../final/experiments/cpp_port/src/lead_transport.hpp#L16)。
- 这里只补偿选定目标的纵向平移。核角度、幅值、尺度和局部半径可能在下一节点更新，未完整求取 $\partial R/\partial t$。当前节点的 $b$ 对控制率没有直接项，主要依靠预测状态耦合及软约束。论文应写明相对阶、采样、单步 RTI 和执行器饱和这些限制，不宜据此声称连续时间安全集前向不变。

### 4.4 前车监督、外部制动与数值求解

#### 4.4.1 限速与接管

车体坐标下令 $d_\parallel,d_\perp$ 为目标中心相对位置，$c=|\cos(\psi_i-\psi)|,\ s=|\sin(\psi_i-\psi)|$。普通前车入口要求 $d_\parallel>0$，且 $|d_\perp|<(W_e+W_i c+L_i s)/2$。纵向投影净距为 $g=d_\parallel-(L_e+L_i c+W_i s)/2$。已跟踪目标还通过路径占用判断保持身份。前车速度取在自车航向上的非负投影，减速度由速度差分后按 $\Delta t/(\Delta t+0.05)$ 滤波并截到 0～10 m/s²。见[观测与身份](../final/experiments/cpp_port/src/brake_supervisor.hpp#L97)、[门限和制动判定](../final/experiments/cpp_port/src/brake_supervisor.hpp#L183)。

以 $D(v,a,t)=v t'-a(t')^2/2,\ t'=\min(t,v/a)$ 表示制动位移，减速度近零时用 $vt$。令延迟 $\tau_d=0.15$ s，自车非负纵向速度为 $v$，前车速度、估计减速度为 $v_i,\hat a_i$。程序估算两车的最大闭合量并加 2 m 基准余量

$$
G(a)=2+\max_{0\le t\le \tau_d+v/a}
\{v\min(t,\tau_d)+D(v,a,(t-\tau_d)_+)-D(v_i,\hat a_i,t)\}.
$$

[最大闭合量计算](../final/experiments/cpp_port/src/brake_supervisor.hpp#L347)检查延迟结束、自车停车、前车停车及可行的速度相等时刻。2 m 是监督器的预测余量，实测全车最小净距还可能由邻车决定。

| 条件或阶段 | 实际动作 |
|---|---|
| 仍有接近趋势 | 自车比前车快 0.05 m/s 以上，或前车估计减速度大于 0.3 m/s²，或前车低于 0.25 m/s 且自车速度大于 0.05 m/s |
| 一般限速 | 仍有接近趋势、间隙小于 $G(2)$ 且未进入紧急状态，用 16 次二分找满足余量的速度上限，再按弧长重定时参考。仍执行 MPC |
| 紧急制动 | 接近且间隙不大于 $G(4)$ 时可直接接管。保持至少 0.20 s，并结合 0.8 m 回差、持续闭合与跟车条件解除。见[判断及保持](../final/experiments/cpp_port/src/brake_supervisor.hpp#L191) |
| 制动后跟车 | 保持同一有效目标且仍占用路径时，用下式更新限速，升降率限制为 ±2 m/s²。低于 4 m/s 时可用 5 m 前视及 0.45 s 衰减的转向率参考 |
| 释放与故障 | 仅上一帧为前车制动或释放、未进入停车保持且本帧仍连续跟车时，按 $T=\min(0,\max(-180v_x,T_{\rm prev}+1500\Delta t))$ 逐轮卸载。$v_x\le0.1$ 或上次扭矩非负时直接归零，其他释放也直接归零。零扭矩释放帧仍跳过求解，下一帧才可能恢复 MPC。安全阶段 3 对最终求解失败或非有限输出锁存故障停车 |

在本章直道路段，跟车速度目标取

$$
v_{\rm tar}=\max\{0,v_{i,x}^+ +0.25(g_{\rm road}-2-0.8v_{i,x}^+)
  +1.5(v_{i,x}^+-v)-2.5\hat a_e\}.
$$

其中 $g_{\rm road}$ 是沿道路方向的车体投影间距，$\hat a_e$ 为时间常数 0.10 s 的滤波自车加速度。该式只在制动后连续跟踪时使用。完整条件见[跟车更新](../final/experiments/cpp_port/src/brake_supervisor.hpp#L163)、[低速转向参考](../final/experiments/cpp_port/src/mpc_controller.cpp#L967)。

**执行器与优先级。** 安全阶段 3 依次检查已锁存故障、规划应急及前车紧急状态。接管时选取就近车道中心并裁到道路容许范围，前视距离取 $\max(5,0.7v)$ m。每轮制动扭矩为 $\operatorname{clip}(-180v_x,-650,650)$ N·m。进入 $|v_x|\le0.10$ m/s 的保持状态后采用限幅 PI，系数 1,100 和 450，积分截到 ±1，输出限 ±305 N·m。转角限速 0.7 rad/s。外部紧急通道可以超出普通 MPC 的每轮 305 N·m 限制。见[控制仲裁](../final/experiments/cpp_port/src/mpc_controller.cpp#L752)、[接管转向](../final/experiments/cpp_port/src/mpc_controller.cpp#L612)、[制动执行器](../final/experiments/cpp_port/src/brake_supervisor.hpp#L373)、[最终故障保护](../final/experiments/cpp_port/src/mpc_controller.cpp#L1173)。

#### 4.4.2 求解设置与诊断口径

- [实际生成求解器](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L150)采用 SQP-RTI、部分凝聚 HPIPM、5 个凝聚区间、BALANCE 模式、每次 QP 至多 50 次迭代。[生成选项](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L997)优先于旧版说明中的默认值。历史预测距离屏障的 ROBUST 模式和 64 次重试预算不属于当前 NP40。
- 内层状态 1 表示达到迭代上限，2 表示步长过小。外层 SQP-RTI 可以在内层达到上限时仍返回 0。当前[严格验收](../final/experiments/cpp_port/src/mpc_controller.cpp#L1072)检查两层，首次失败时按条件用实测状态与执行器重建初值，同帧最多再求解一次。释放后刚完成重建的帧不重复重建。低速跟车可先重建再以原解为备选，普通前车限速且未进入跟车时仅首次调用将初始互补参数设为 0.1。[初值及重试](../final/experiments/cpp_port/src/mpc_controller.cpp#L1013)
- 新第三章仅对 NP40、风险 MCTS、纯跟踪掩码 1 启用[统一数值处理](../final/experiments/cpp_port/src/mpc_controller.cpp#L109)。它屏蔽第 2～7 行两侧，共 12 侧。第四章核 v2 仍启用第 2 行下界，其余 11 侧屏蔽。实际约束配置、制动后跟车和规划职责仍有差别。该补丁未替第四章增加新的控制策略。
- `solver_status=-100` 表示本帧跳过求解。一次求解失败但同帧重试成功，应该计入原生调用及重试，不能计为最终失败帧。`control_source` 的 0、1、2、3、4、5 依次为普通 MPC、前车限速、前车紧急制动、规划应急制动、故障停车和制动释放。复核时同时看 [逐次审计](../final/experiments/results_cpp/chapters_qp_1218/求解器逐次审计.csv)和[重试明细](../final/experiments/results_cpp/chapters_qp_1218/重试及外层异常.csv)。

### 4.5 当前六种子 CarSim 对照

#### 4.5.1 用例与复现

从交付工程根目录执行下列命令。前两条只核对配置，第三条实际运行单组。运行前按总说明确认 CarSim 2020 的授权、模型和 Python 环境。`--all` 会选择三章共 180 组。只跑本章时按下面的循环选取 60 组。每次复现写入新的 `work/replays/<批次>/<用例名>`，保留原表。

```powershell
python -B -X utf8 tools/run.py CI-7 1 ch4only
python -B -X utf8 tools/run.py BR-02 70689 ch4only
python -B -X utf8 tools/run.py BR-02 1 ch4only --simulate
```

```powershell
$scenes = 'CI-01','CO-01','LC-01','DN-01','BS-01','CH-01','CI-7','BR-02','S1-dense','S5-mixed'
foreach ($scene in $scenes) {
    foreach ($id in 1,2,3,70689,54101,23332) {
        python -B -X utf8 tools/run.py $scene $id ch4only --simulate
        if ($LASTEXITCODE -ne 0) { throw "复现中断，场景 $scene，编号 $id" }
    }
}
```

[复现入口](../tools/run.py#L53)以运行编号选择场景。实际随机种子随场景变化，不能把编号 1 当作所有场景共同的种子值。核对[用例参数](../final/experiments/results_cpp/chapters_qp_1218/cases.json)、[原始来源](../final/experiments/results_cpp/chapters_qp_1218/对照来源索引.csv)与 `verified.json`。固定 `input_profile=mgs_pipe_v1`、`scheduled_oracle=false`、`oracle_fill=false`、`safety_stage=3`、`planner_mode=2`、`controller_mask=5`、`lane_half_m=2.2` 和 `cutin_local_radius_m=2.8`。已发布的第四章 60 次均沿用经核验的六种子实测归档，主矩阵对第三章更新了数值处理。不要将复用记录重复计入样本量。

- 常规六场景分别为常规切入、前车切出、邻道后方快车、密集跟驰、双侧切入、连锁切入，各 30 s。
- CI-7 为 15 s。自车 60 km/h，左侧目标 40 km/h，初始纵向中心距 35.222222 m，触发中心距 13 m，换道持续 3.5 s，种子控制额外延迟。13 m 不是车体净距，切入车脚本没有同时安排纵向急刹。[切入场景构造](../final/experiments/cpp_port/sim/scenarios/scenario_engine.cpp#L138)
- BR-02 为 20 s。前车在约 2.638～2.983 s 开始按 5 m/s² 减速，目标速度 2 m/s。六组的前车初始状态、触发时刻分别读 `actors[0].speed_events` 等配置。
- S1-dense 为 25 s，S5-mixed 为 20 s。S1 的 6 份周车运动指纹相同，报告重复性时保留六次，不将其解释成六种独立交通形态。

#### 4.5.2 指标口径与主表

每组先对 25 ms 轨迹计算指标，再对每场景六组等权平均，包含失败组。最小净距取全时段所有有效周车与自车有向矩形之间距离的最小值，相交计 0。最低 TTC 只对前方、横向中心差小于两车半宽和再加 0.3 m、闭合速度超过 0.01 m/s 的目标计算，使用纵向车体间距非负部分除以闭合速度，上限 10 s。TET 累计任一目标 TTC 低于 2 s 的时间。TTC 为 10 s 可能代表没有符合条件的目标。 按实现计算闭合速度 $v_c=(v_x\cos\psi-v_y\sin\psi)-v_{x,i}\cos\psi_i$，分子为 $\max(0,\Delta X-(L_e+L_i)/2)$。TET 取区间左端。复算时保留周车项中的余弦，避免转向时与原表偏离。见[指标代码](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L156)。

成功要求无自车碰撞、未提前结束、无越界、无故障停车、实际求解帧数大于零且最终非零状态占实际求解帧的比例低于 5%。纵向加加速度取 $\dot v_x-v_y r$ 经三点移动平均后再差分的时间加权 RMS，横向加速度峰值取平滑后 $\dot v_y+v_x r$ 的绝对峰值。见[加速度计算](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L330)和[成功判据](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L422)。

以下均为第四章单独结果。成功、碰撞和故障停车按试验数统计。横移为自车中心最大绝对横移，纵向加加速度与横向加速度分别列出 RMS 与峰值。单位依次采用 m、s、s、km/h、m、m/s³ 和 m/s²。

| 场景 | 成功 | 碰撞 | 故障停车 | 净距 | TTC | TET | 均速 | 横移 | 加加速度 | 横向加速度 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CI-01 | 6/6 | 0 | 0 | 1.90586 | 1.884 | 0.104 | 55.823 | 0.788 | 3.548 | 2.909 |
| CO-01 | 6/6 | 0 | 0 | 1.61329 | 1.659 | 1.875 | 45.852 | 0.967 | 4.142 | 3.665 |
| LC-01 | 6/6 | 0 | 0 | 1.53025 | 1.599 | 0.279 | 50.005 | 0.954 | 3.914 | 3.099 |
| DN-01 | 6/6 | 0 | 0 | 0.97346 | 2.632 | 0.000 | 57.201 | 0.562 | 3.068 | 2.813 |
| BS-01 | 6/6 | 0 | 0 | 2.32684 | 1.757 | 0.196 | 54.753 | 0.787 | 3.602 | 2.982 |
| CH-01 | 6/6 | 0 | 0 | 2.25532 | 1.934 | 0.350 | 54.750 | 0.821 | 3.251 | 2.983 |
| CI-7 | 6/6 | 0 | 0 | 0.68528 | 10.000 | 0.000 | 58.348 | 3.253 | 0.568 | 4.685 |
| BR-02 | 3/6 | 0 | 3 | 1.63500 | 1.385 | 1.204 | 19.513 | 0.874 | 5.500 | 1.735 |
| S1-dense | 6/6 | 0 | 0 | 1.29950 | 1.274 | 2.050 | 27.573 | 1.323 | 4.459 | 4.434 |
| S5-mixed | 2/6 | 4 | 1 | 0.46027 | 0.399 | 1.108 | 43.407 | 1.120 | 4.004 | 3.334 |

数据来源为[三章逐次记录](../final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv)、[对照主表](../final/experiments/results_cpp/chapters_qp_1218/三章对照主表.csv)及[最近车体复算](../final/experiments/results_cpp/chapters_qp_1218/车体几何与最近目标.csv)。合计 53/60 成功，碰撞 4 组，故障停车 4 组，二者在 S5 的一组重合，越界和提前结束均为 0 组。全体平均最小净距 1.46851 m，最低 TTC 均值 2.45241 s，TET 均值 0.71667 s。异质场景合计仅作描述。


#### 4.5.3 重点工况的控制证据

**CI-7。** 六个实际种子依次为 6401、6402、6403、77089、60501、29732。最近车辆都是切入的 1 号车，最近时刻为 6.700～6.725 s。没有前车限速、前车紧急制动或规划应急帧，3,606 个控制帧均执行求解，21 次重试全部恢复。六条实驶路线均为中→右→中。平均最小净距 0.68528 m，最差 0.667958 m。联合为 0.59474 m，平均少 0.09054 m，约低 13.21%。第四章平均横向加速度峰值 4.685 m/s²，联合约 2.409 m/s²，说明较大的净距伴随较强横向响应。两组最低 TTC 均显示 10 s，横向错开会使目标退出纵向 TTC 门限，图中仍要标注最小车体净距和发生时刻。

**BR-02。** 六组全程最小净距均为 1.635 m，最近目标都为左侧 2 号车，出现在 4.425～4.850 s。三次故障停车都晚于这个时段。不能用这个净距代表跟随原前车的稳定间距。第四章累计前车紧急制动 621 帧，最低 TTC 平均 1.385 s，TET 平均 1.204 s。联合六组全部完成，最小净距均值 1.57296 m，较本章低 0.06204 m，最低 TTC 平均升至 2.009 s，TET 降至 0.329 s。应同时给出原前车和全车净距、制动时间及恢复后的速度。[车体与分车净距](../final/experiments/results_cpp/chapters_qp_1218/车体几何与最近目标.csv)

**S1-dense 与 S5-mixed。** S1 第四章保持中道，均速 27.57 km/h，联合完成换道超越后回中，均速 53.09 km/h。S5 四次首碰发生在编号 1、2、54101、23332，依次为 8.625、8.975、9.150、9.100 s。仅编号 1 在首碰前已有故障停车。其余三次需从局部避让及接管时序分析，不能将四次碰撞一概归为求解失败。当前版第四章记录中没有周车间相交，早期 S5 脚本中的周车重叠现象不能直接用于解释本批。

**常规六场景。** 第四章 36/36 成功，均出现过前车制动。联合相对第四章有 24/36 组最小净距降低、7/36 组最低 TTC 降低、7/36 组 TET 增加。LC-01 六组的三项变化均偏不利。联合相对新第三章的行为一致性判据采用另一基准，不能把它当成第四章的验收结果。见[逐种子变化](../final/experiments/results_cpp/chapters_qp_1218/常规联合相对三四章.csv)与[常规核验](../final/experiments/results_cpp/chapters_qp_1218/常规六场景与第三章求解核验.md)。

#### 4.5.4 求解、屏障和实时性核验

四个最终失败帧均进入控制来源 4。下表每项按「外层返回码 / HPIPM 原生码 / 内层迭代数」记，外层记录取严格验收改写之前的值。原始数值见[重试与外层异常](../final/experiments/results_cpp/chapters_qp_1218/重试及外层异常.csv)。

| 场景 | 运行编号 | 实际种子 | 故障时刻 s | 首次 | 同帧重试 |
|---|---:|---:|---:|---|---|
| BR-02 | 1 | 1683151942 | 9.450 | 0 / 1 / 50 | 0 / 1 / 50 |
| BR-02 | 2 | 1666374323 | 12.025 | 0 / 1 / 50 | 4 / 2 / 47 |
| BR-02 | 70689 | 510729305 | 12.825 | 4 / 2 / 44 | 0 / 1 / 50 |
| S5-mixed | 1 | 12161 | 8.050 | 0 / 1 / 50 | 0 / 1 / 50 |

[求解汇总](../final/experiments/results_cpp/chapters_qp_1218/规划与求解汇总.csv)包含 58,332 个实际求解帧和 67 次额外重试，原生调用共 58,399 次。其中 58,328 次原生成功、69 次触顶、2 次步长过小。严格处理后没有接受任何末次内层非零解。触顶只能说明用尽迭代预算，判断该帧的可行性还应检查原始约束和各项 KKT 残差。

三个诊断量需要分别解释。

1. `h_min`、`cbf_res_min` 来自各控制帧当前状态的节点 0 诊断，再按时间取最小值。制动接管帧也可能有诊断值。第四章 54/60 组出现负 $h$，合计 69.825 s。见[首节点诊断](../final/experiments/cpp_port/src/mpc_controller.cpp#L728)与[时间统计](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L238)。
2. `barrier_min_residual` 在有效求解后遍历 50 个非终端节点，对未加松弛的残差取最小值。58,328 个有效帧中，3,251 帧该值低于 $-10^{-6}$。CI-7 的节点 0 全程 $h$ 仍为正，但 3,606 帧中有 712 帧的时域最小残差低于阈值。位置裕度与导数条件、当前状态与预测轨迹分别解释。见[屏障活动量](../final/experiments/cpp_port/src/mpc_controller.cpp#L260)。
3. `slack_max` 汇总时域内各软约束侧的最大松弛。第四章最大为 2.5942，来自 S5-mixed 编号 23332。它既不是车体穿透距离，也不能直接替代同节点的残差。检查某个活动约束时应对应相同节点、相同下界、相同松弛及对偶量。

端到端记录中，62,460 帧有 3,053 帧超过 25 ms，39 帧超过 50 ms。54/60 组出现轮胎查表外推提示。本批数据来自多次运行，耗时仅描述现有环境和负载，不能给出硬实时保证。负裕度、软化约束、制动接管、轮胎模型适用域与 25 ms 采样间潜在接触都应列入论文局限。

### 4.6 早期独立实验与现版证据的关系

#### 4.6.1 2026 年 12 月 15 日的固定参考八方法实验

[历史实验说明](../final/experiments/results_cpp/ablation_carsim_1215/结果说明.md#L69)、[逐种子结果](../final/experiments/results_cpp/ablation_carsim_1215/逐种子结果.csv)、[按方法汇总](../final/experiments/results_cpp/ablation_carsim_1215/按方法汇总.csv)及[配置脚本](../final/experiments/results_cpp/ablation_carsim_1215/run.py#L37)记录了两场景 × 八方法 × 三种子的 48 次 CarSim 运行。另有 24 次跟踪与核 v2 的分级保护复验，阶段 3 复用原 48 次中的对应组。当天还有 72 次跨章对照，合计 144 次。两个主场景的固定参考核 v2 和当时跨章第四章独立重跑，六对非计时轨迹相同。

表内每格为成功次数及三次平均最小净距，单位 m，包含碰撞和故障。实验保护均取阶段 3，预测和控制版本以当日记录为准。

| 方法 | CI-7 | BR-02 | 主要差别 |
|---|---|---|---|
| 跟踪 MPC | 0/3，0.000 | 2/3，1.635 | 固定车道，基础保护 |
| 椭圆约束 | 0/3，0.000 | 3/3，1.635 | 离散椭圆约束 |
| 原始 CBF | 0/3，0.000 | 3/3，1.641 | 原始风险核 |
| 前方旋转核 | 3/3，0.320 | 3/3，1.641 | 旋转前方车辆风险核 |
| 冲突幅值 | 0/3，0.000 | 0/3，0.456 | 单独引入冲突幅值 |
| 预测车体屏障 | 3/3，1.780 | 2/3，0.252 | NP76，逐车距离型预测屏障 |
| 核 v2 固定 2.20 m | 0/3，0.000 | 3/3，1.420 | 保持共享半宽 |
| 核 v2 局部 2.80 m | 3/3，0.218 | 3/3，1.420 | 允许局部扩核并保留切入收尾 |

- [历史 CI-7 配置](../final/experiments/results_cpp/ablation_carsim_1215/runs/CI-7/1/full_k2/scenario.json)中 `prediction_mode=0` 表示外部输入，`scheduled_oracle=false`。当时运行器调用[场景外推](../final/experiments/cpp_port/sim/scenarios/scenario_engine.cpp#L550)，未到预定切入起点时清除预测副本的触发状态。[历史 BR-02 配置](../final/experiments/results_cpp/ablation_carsim_1215/runs/BR-02/1/full_k2/scenario.json)中 `scheduled_oracle=true`，使用已知周车脚本。两者均早于当前 MGS 在线主实验。只凭模式编号 0 无法判明预测来源。
- 旧对照的两档半宽同时改变局部半径与收尾机制。NP76 与 NP40 还存在屏障形式、初始化和求解设置差别。可用这些数据说明技术选择过程及失败类型，不支持把全部差异归给单一半径或某一个公式。旧预测屏障在 CI 的平均净距更大，BR 中却有一次碰撞。选型需兼看两类任务。
- [分级保护](../final/experiments/results_cpp/ablation_carsim_1215/结果说明.md#L105)中，阶段 1 含道路边界，阶段 2 加入制动监督与接管，阶段 3 加入故障锁停。CI-7 的旧核 v2 三个阶段均通过 3/3，净距约 0.218 m。BR-02 在阶段 1 下，跟踪和核 v2 均碰撞 3/3，阶段 2 均无碰撞。该结果支持急刹避碰对制动监督的依赖。阶段 2 发生求解异常仍可能符合运行成功指标，不能据此建议取消故障保护。
- 随后的[切入朝向及幅值优化](../final/experiments/results_cpp/ci_br_opt_1215/实验与诊断.md#L48)在原三个种子上把独立 CI-7 平均净距从 0.21829 m 提高到 0.45773 m，见[分阶段结果](../final/experiments/results_cpp/ci_br_opt_1215/means.csv)。本轮 0.68528 m 则对应六种子和在线预测。后两者同时改变了输入和样本构成，不宜计算为单一改动的增益。

#### 4.6.2 当前实现还能支持哪些归因

[四场景交叉试验](../final/experiments/results_cpp/mpc_fair_1218/第三章MPC公平性复验与CBF贡献分析.md#L11)在 MCTS 参考下，用相同数值策略组合开关风险下界和增强监督。D 为基础监督、屏障关闭，C 只开屏障，B 只开增强监督，J 两者都开。各组保留基础应急通道。该试验对应联合框架的组件归因，和上面的固定参考实验分开引用。

| 场景 | 保持增强监督，开启 CBF 后增加的成功次数 J−B | 保持 CBF，开启增强监督后增加的成功次数 J−C |
|---|---:|---:|
| CI-7 | 5 | 0 |
| BR-02 | 4 | 6 |
| S5-mixed | 0 | 2 |
| LC-01 | 0 | 0 |

[贡献分解](../final/experiments/results_cpp/mpc_fair_1218/CBF与监督贡献分解.csv)显示两种开关在不同场景有相互作用。例如 BR-02 四组需要两种功能一起启用，S5 四组单开任何一种即可通过。两个差值都是条件比较，不能按单组机械相加，也不能推广为固定参考的因果贡献比例。

**写作建议。** 本章先以固定参考展示 CI-7 横向避让与 BR-02 纵向监督的时序，再并列给出失败和数值诊断。历史八方法表注明日期、三种子、预测来源及保护阶段。现版若要宣称某个控制设计优于全部基线，应在同一六维 MGS、固定参考、相同安全阶段和统一数值策略下补齐各方法对照，并补普通邻车误触发、预测扰动及低附着试验。现有证据支持所列 CarSim 工况下的系统表现，尚未验证任意交通参与者行为下的安全性或实车泛化能力。
