function EXP = exp_default_config()
%EXP_DEFAULT_CONFIG 第三/四章实验统一配置（默认值）。
%   所有实验脚本只通过 EXP 结构体改参数；单次运行时由 exp_make_case 覆盖部分字段。
%   时域设置依据专利《基于双域风险映射的自动驾驶车辆安全规划与控制方法》实施例：
%     长时域：3 s 窗口，50 ms 采样，61 个节点；MCTS 每阶段 0.5 s，阶段内 10 个子步积分
%     短时域：MPC 控制周期 25 ms，50 个控制区间，51 个状态节点，覆盖 1.25 s
%   专利未给出数值的参数沿用 MCTS_risk-based-CBF 工程代码 / 中期报告表 4.1 的取值，
%   改动处在注释中以【改】标出，并在 LOCAL_AGENT 指令文档 §2 列表说明。

EXP = struct();

%% ---------- 运行标识 ----------
EXP.name        = 'DEBUG';           % 日志文件名（exp_make_case 按命名规范生成）
EXP.chapter     = 'CH4';
EXP.scenario_id = 'DEMO';
EXP.method      = 'full';
EXP.run_id      = 1;
EXP.seed        = 1;
EXP.stop_time   = 15;                % s
EXP.plot        = false;             % 批量时关闭 plot_road 绘图块
EXP.overwrite   = false;
EXP.mu          = 0.85;              % 仅作记录；实际附着系数在 CarSim 中设置
EXP.log_dir     = fullfile(fileparts(exp_project_root()), 'logs');
EXP.note        = '';

%% ---------- 时间结构（专利） ----------
EXP.plan.T        = 3.0;     % 长时域规划窗口 s
EXP.plan.dt       = 0.05;    % 长时域节点间隔 s  -> 61 节点
EXP.plan.N        = 61;
EXP.plan.period   = 0.5;     % 长时域重规划周期 s（Simulink 中 Rate Transition = 0.5）
EXP.plan.stage_T  = 0.5;     % MCTS 每条搜索边时长 s -> 6 层
EXP.plan.substeps = 10;      % 每条边的子步数（子步 50 ms）

EXP.mpc.Ts = 0.025;          % 【改】原 0.05
EXP.mpc.N  = 50;             % 50 区间 -> 1.25 s

EXP.pred.dt = 0.05;          % 预测输出（规划域）采样间隔
EXP.pred.N  = 61;            % 预测点数（不含当前点），覆盖 3.05 s

%% ---------- 模块选择 ----------
EXP.planner    = 'mcts';     % 'mcts' | 'dp' | 'lane'（车道保持参考，第四章用）
EXP.controller = 'full';     % 'full' | 'tracking' | 'risk_cost_only' | 'cbf_only' | 'ellipse' | 'full_ellipse'
EXP.prediction = 'lstm';     % 'lstm'(原占位) | 'cv'(含横向速度的匀速外推) | 'oracle'(场景真值) | 'net'(第五章接口)
EXP.noise = struct('type','none', ...   % 'none'|'iid'|'drift'|'delay'|'hold'
                   'pos_std',0, ...      % iid：位置白噪声标准差 m
                   'vel_std',0, ...      % drift：速度偏差标准差 m/s（误差随预测时长线性增长）
                   'delay',0,  ...       % delay：预测延迟 s（50 ms 的整数倍）
                   'hold',0);            % hold：预测刷新间隔 s（降采样，50 ms 的整数倍）

%% ---------- 道路与车辆 ----------
EXP.road.lane_w    = 3.5;
EXP.road.n_lanes   = 3;          % 车道中心 y = -3.5 / 0 / +3.5
EXP.road.half_w    = 5.25;       % 道路半宽（3 车道）
EXP.v_des          = 60/3.6;     % 【改】场景期望速度统一 60 km/h（原 MCTS 18 m/s，MPC 16 m/s）
EXP.ref_lane_y     = 0;          % 'lane' 参考模式的车道中心
EXP.veh.lf = 1.05; EXP.veh.lr = 1.61;   % 【改】与 cbf_mpc_model 一致（原规划器 Lf/Lr 互换且 L=1.6）
% 车辆外廓（用于离线最小间距/碰撞复核；PreScan CollisionDetection 为主判据）
EXP.dims.ego = [4.69 1.85];                         % Tesla Model 3 [L W]
EXP.dims.obs = [5.27 1.95; 5.09 1.88; 4.69 1.90];   % Audi A8 / Lexus LS / Volvo XC60

%% ---------- 规划域风险带（专利式(8)-(12)） ----------
EXP.prisk.q         = 5e-4;   % 弧长调制系数 m^-2（同中期报告）
EXP.prisk.b         = 0.05;   % 基础扩散系数
EXP.prisk.c         = 0.5;    % 基准宽度 m
EXP.prisk.a_base    = 0.10;   % 【新增】基础幅值（专利要求 >0，使静止车/预测末端风险为正）
EXP.prisk.sigma_min = 0.5;    % 【新增】最小空间尺度 m
EXP.prisk.normalize = 'none'; % 专利式(12)为直接叠加；'max' = 中期报告的逐帧最大值归一（消融用）
EXP.prisk.x_range   = [-10 120]; EXP.prisk.nx = 150;
EXP.prisk.y_range   = [-10 10];  EXP.prisk.ny = 60;

%% ---------- MCTS（专利式(13)-(18)） ----------
EXP.mcts.iterations   = 150;
EXP.mcts.c_uct        = 2;       % 探索系数（沿用代码）
EXP.mcts.uct_scale    = 1;       % 回报尺度：UCT 中使用 V/uct_scale；=1 与原代码一致（见方法推敲文档）
EXP.mcts.gamma        = 0.7;     % 折扣因子
EXP.mcts.w_risk       = 200;     % 风险回报权重（每个子步采样点；专利式(14)未显式写权重）
EXP.mcts.w_speed      = 30;      % 【改】效率奖励 -30(v-v_des)^2（专利；原代码 40）
EXP.mcts.collision    = -8000;   % 碰撞/越界惩罚
EXP.mcts.comfort      = [-300 -30 -250];  % 纵横同时切换 / 仅纵向 / 仅横向
EXP.mcts.col_s        = 5.0;     % 【改】碰撞判定：道路坐标椭圆半轴 m（原圆半径 2 m 过小）
EXP.mcts.col_d        = 2.0;
EXP.mcts.preview      = 15;      % 纯跟踪预瞄距离 m
EXP.mcts.kp           = 0.4;     % 比例速度增益 s^-1（专利）
EXP.mcts.dv_cmd       = 5;       % 加/减速动作的局部目标速度增量 m/s（专利）
EXP.mcts.a_lim        = [-4 3];  % 加速度执行边界 m/s^2
EXP.mcts.delta_max    = 0.5;     % 转角限幅 rad
EXP.mcts.v_max        = 33;
EXP.mcts.use_risk     = true;    % 消融：false = 去风险回报
EXP.mcts.use_comfort  = true;    % 消融：false = 去动作连续性回报
EXP.mcts.shaping      = 'bezier';% 'bezier'(专利) | 'linear'(去参考整形，粗轨迹线性插值)
EXP.mcts.lc_cooldown  = 4;       % 换道后禁止再次换道的规划周期数（原代码 4 次×0.5 s）

%% ---------- DP 基线（中期报告第三章方法，改为 3 s@50 ms 输出） ----------
EXP.dp.l_set        = [-3.5 0 3.5];
EXP.dp.w_risk       = 200;
EXP.dp.w_lat        = 0.5;
EXP.dp.w_change     = 15;
EXP.dp.max_step     = 4.5;
EXP.dp.trigger_time = 1.5;   % 近场目标时刻 s（中期报告正文 1.5 s；表 3.3 写第 25 层，统一取 1.5 s）
EXP.dp.Lc_time      = 2.1;   % 五次多项式横向过渡时间 s

%% ---------- 控制域节点风险包络 + CBF（专利式(23)-(26)） ----------
EXP.ctl.q          = 2e-3;   % 【改】控制域弧长调制系数：时域 2.5 s->1.25 s 后 S 减半，q×4 保持幅值量级
EXP.ctl.a_base     = 0.05;   % 【新增】控制域基础幅值（专利要求 >0）
EXP.ctl.b          = 0.05;
EXP.ctl.sigma0     = 0.5;
EXP.ctl.sigma_min  = 1.5;
EXP.ctl.w_scale    = 1;      % 风险代价开关（由 exp_apply_controller_mode 设置）
EXP.ctl.gamma_cbf  = 0.25;   % 屏障衰减率 s^-1（表 4.1）
EXP.ctl.r_thr      = 0.20;   % 风险阈值（表 4.1）
EXP.ctl.gamma_ell  = 1 - (1-0.4)^(EXP.mpc.Ts/0.05);  % 椭圆离散 CBF 每步系数：保持与 50 ms、0.4 等效的连续衰减
EXP.ctl.far        = 1e4;    % 缺省周车放置坐标（远离，不产生约束）

%% ---------- 场景（参数表驱动，混合方案 C） ----------
EXP.scenario = struct('param_driven', false, 'id', 'GUI', 'actors', struct([]), ...
                      'ego_x0', 0, 'ego_y0', 0, 'ego_v0', 60/3.6);
EXP.actor_layout = [];        % 由 exp_probe_actor_state 生成 exp/config/actor_state_layout.mat

lay = fullfile(fileparts(mfilename('fullpath')), 'actor_state_layout.mat');
if isfile(lay)
    S = load(lay);
    EXP.actor_layout = S.layout;
    if isfield(S,'ego'), EXP.scenario.ego_x0 = S.ego.x0; EXP.scenario.ego_y0 = S.ego.y0; EXP.scenario.ego_v0 = S.ego.v0; end
end

%% ---------- 指标 ----------
EXP.metrics.ttc_cap  = 10;   % s
EXP.metrics.ttc_tet  = 2.0;  % TET 阈值 s
EXP.metrics.goal_dx  = 250;  % 第三章通行时间：自车纵向前进 250 m 所用时间
end
