function exp_setup(EXPin)
%EXP_SETUP 每次仿真前调用：写入全局配置、清空运行时缓存与日志、准备参考线快速查表。
%   必须在 TrajectoryGenerator 执行之后调用（需要全局 Reference）。
global EXP EXP_RT EXP_LOG EXP_REF EXP_EGO Reference

EXP = EXPin;

%% 运行时缓存
EXP_RT = struct();
EXP_RT.pred_calls  = 0;      % prediction_provider 调用计数（25 ms 一次）
EXP_RT.pred_time   = -inf;   % 最近一次预测接口调用的仿真时刻
EXP_RT.PX = []; EXP_RT.PY = [];
EXP_RT.P2_time = -inf;
EXP_RT.P2_cur  = zeros(3,2);
EXP_RT.raw_hist = struct('t',{},'PX',{},'PY',{},'cur',{});  % delay 噪声用
EXP_RT.cv_hist  = zeros(0,7);                               % [t x1 y1 x2 y2 x3 y3]
EXP_RT.hold_prediction = [];                              % hold 噪声的原始预测及其时刻
EXP_RT.noise_stream = RandStream('mt19937ar','Seed', 1000 + EXP.seed);
EXP_RT.act = [];             % 场景周车状态（scenario_actor_advance 维护）
EXP_RT.act_t = -inf;

%% 日志（m 函数内部量；Simulink 信号由 To Workspace 记录）
EXP_LOG = struct();
EXP_LOG.plan_t    = zeros(0,1);
EXP_LOG.plan_cpu  = zeros(0,1);
EXP_LOG.plan_act  = strings(0,6);
EXP_LOG.plan_traj = zeros(244,0);
EXP_LOG.plan_root = {};          % 根节点各动作 [act N V]
EXP_LOG.plan_risk = zeros(0,1);  % 输出参考沿线规划域风险累计
EXP_LOG.plan_nodes= zeros(0,1);
EXP_LOG.pred_t    = zeros(0,1);
EXP_LOG.pred_cpu  = zeros(0,1);
EXP_LOG.ctlp_cpu  = zeros(0,1);
EXP_LOG.actor_trigger = nan(1,3);  % 各场景周车横向机动触发时刻
EXP_LOG.warn = strings(0,1);

%% 参考线快速查表（等弧长近似）
R = Reference;                 % 4×N : X Y heading kappa
X = R(1,:); Y = R(2,:);
s = [0, cumsum(hypot(diff(X), diff(Y)))];
EXP_REF = struct();
EXP_REF.X = X(:); EXP_REF.Y = Y(:); EXP_REF.F = R(3,:)'; EXP_REF.K = R(4,:)';
EXP_REF.s = s(:);
EXP_REF.ds = s(end) / (numel(s) - 1);
EXP_REF.n = numel(s);

EXP_EGO = [0, EXP.scenario.ego_x0, EXP.scenario.ego_y0, 0, EXP.scenario.ego_v0, 0, 0];
end
