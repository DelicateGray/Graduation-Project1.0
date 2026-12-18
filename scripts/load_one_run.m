function Log = load_one_run(matFile)
%LOAD_ONE_RUN 日志读取适配器 —— 唯一需要按你们现有日志格式修改的地方
%
% 目标: 把一次仿真运行保存的 .mat 转成 compute_metrics.m 需要的统一结构:
%   Log.t          1xN 时间 (s)
%   Log.ego        结构: x,y,yaw,vx,vy,r,delta(前轮转角 rad),ax,ay,len(车长 m)
%   Log.others(k)  结构: x,y,vx,vy,len  (第 k 辆周车, 与 ego 等长采样)
%   Log.events     结构: collision(逻辑向量), offroad, violation_flag, term_reason{cell}
%   Log.cbf        结构: h (CBF 裕度向量), slack
%   Log.solver     结构: solve_time(s), iters, feasible(逻辑)
%   Log.latency    结构: pred, riskfield, plan, mpc, total (各环节耗时, s)
%   Log.plan       结构: risk_cum(累计风险向量), action(语义动作编号向量)
%
% 你们现有数据文件示例(可作映射来源):
%   data\calculatetime.mat, controlinput.mat, trackingdata.mat, yawrate.mat,
%   roadXY.mat, GPdata.mat, data.xlsx
%
% 方法 A(推荐): 在 Simulink 里加一个 To Workspace 块把整个 Log 结构按 50ms 存下来,
%   这里直接 load 返回。
% 方法 B: 如果继续用现有分散的 .mat, 就在这里按你们的变量名逐个映射。
%
% TODO: 按你的实际变量名修改下面代码。

S = load(matFile);

if isfield(S, 'Log')                      % 方法 A: 已有统一结构
    Log = S.Log;
    return;
end

% ---- 方法 B: 从分散变量映射 (示例, 按实际变量名改) ----
Log = struct();
if isfield(S, 't'),        Log.t = S.t(:)';  else, Log.t = (0:0.05:(numel(S.x)-1)*0.05); end
Log.ego = struct('x', S.x(:)', 'y', S.y(:)', 'yaw', S.yaw(:)', ...
                 'vx', S.vx(:)', 'vy', S.vy(:)', 'r', S.r(:)', ...
                 'delta', S.delta(:)', 'ax', S.ax(:)', 'ay', S.ay(:)', ...
                 'len', 4.71);           % Tesla Model 3 车长
% 周车: 按你实际保存的周车状态数组填, 示例只做占位
Log.others = struct('x', {}, 'y', {}, 'vx', {}, 'vy', {}, 'len', {});
% 事件与标志: 按实际日志补
Log.events.collision = zeros(size(Log.t));
Log.events.offroad   = zeros(size(Log.t));
Log.events.violation_flag = zeros(size(Log.t));
Log.events.term_reason = {'正常'};
% 求解器与延迟: 按实际日志补
Log.solver.solve_time = zeros(size(Log.t)); Log.solver.iters = zeros(size(Log.t));
Log.solver.feasible = true(size(Log.t));
Log.latency = struct('pred', zeros(size(Log.t)), 'riskfield', zeros(size(Log.t)), ...
                     'plan', zeros(size(Log.t)), 'mpc', zeros(size(Log.t)), ...
                     'total', zeros(size(Log.t)));
Log.cbf.h = zeros(size(Log.t)); Log.cbf.slack = zeros(size(Log.t));
Log.plan.risk_cum = zeros(size(Log.t)); Log.plan.action = zeros(size(Log.t));

warning('load_one_run: 方法B映射是占位实现, 请按注释补齐实际变量名后再统计');
end
