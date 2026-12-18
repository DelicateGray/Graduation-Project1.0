function summary = compute_metrics(logDir, outXlsx, opts)
%COMPUTE_METRICS 批量统计仿真实验数据并保存 (xlsx + 每工况指标 .mat + 可选图)
%
% 用法:
%   compute_metrics('G:\risk\final\experiments\logs', ...
%                   'G:\risk\final\experiments\results\CH4_汇总.xlsx', ...
%                   struct('plots', true))
%
% 输入约定(重要):
%   logs 目录下每个 .mat 对应一次运行, 内含结构体 Log, 字段见
%   <论文实验数据统计清单.md> 第 1 节。如果现有日志变量名不同,
%   请在 load_one_run.m 里做一次字段映射(该文件是本脚本的唯一适配点)。
%
% 输出:
%   <outXlsx> : 每工况一行(场景ID/方法/run/全部指标)的 Excel 汇总表
%   <logDir 同级 results> : 每工况一个 *_metrics.mat
%   若 opts.plots=true : 时程曲线与对比图 PNG 存到 results\figs\
%
% 版本: MATLAB R2021b 兼容

if nargin < 3, opts = struct(); end
if ~isfield(opts, 'plots') || isempty(opts.plots), opts.plots = true; end

d = dir(fullfile(logDir, '*.mat'));
if isempty(d), error('目录 %s 下没有 .mat 日志', logDir); end

resDir = fileparts(outXlsx);
if ~exist(resDir, 'dir'), mkdir(resDir); end
figDir = fullfile(resDir, 'figs');
if opts.plots && ~exist(figDir, 'dir'), mkdir(figDir); end

rows = {};                      % 汇总行
for i = 1:numel(d)
    [~, name] = fileparts(d(i).name);
    fprintf('[%d/%d] %s ... ', i, numel(d), name);
    try
        Log = load_one_run(fullfile(logDir, d(i).name));
        m = compute_one(Log);
        m.id = name;
        % 解析命名: CH4_CI-7_ours_run3 -> 场景/方法/run
        parts = strsplit(name, '_');
        m.chapter  = parts{1};
        m.scenario = parts{2};
        m.method   = parts{3};
        m.run      = str2double(regexprep(parts{end}, '\D', ''));
        rows(end+1, :) = mat2row(m); %#ok<AGROW>
        save(fullfile(resDir, [name '_metrics.mat']), 'm');
        if opts.plots
            plot_one(Log, m, fullfile(figDir, name));
        end
        fprintf('OK\n');
    catch ME
        fprintf('失败: %s\n', ME.message);
        % 失败也占一行, 便于追踪
        rows(end+1, :) = {name, '', '', NaN, 'ERROR', ME.message}; %#ok<AGROW>
    end
end

T = cell2table(rows, 'VariableNames', {'id','chapter','scenario','method','run', ...
    'collision','offroad','min_gap_m','min_TTC_s','h_min','violation_count', ...
    'end_x_m','end_v_kmh','avg_v_kmh','finish_time_s', ...
    'max_abs_delta_deg','max_abs_ax','rms_jerk','max_abs_ay', ...
    'mpc_avg_ms','mpc_max_ms','mpc_iters','mpc_feasible_rate', ...
    'plan_avg_ms','total_latency_ms','risk_cum','lane_switches','status','note'});
writetable(T, outXlsx, 'Sheet', 1);
fprintf('\n汇总已保存: %s (%d 工况)\n', outXlsx, size(T, 1));
if nargout > 0, summary = T; end
end

%% ---------- 单次运行指标 ----------
function m = compute_one(Log)
ts   = diff(Log.t); if isempty(ts), ts = mean(diff(Log.t)); end
dt   = mean(ts);

ego  = Log.ego;
m.collision   = double(any(Log.events.collision));
m.offroad     = double(any(Log.events.offroad));
m.violation_count = numel(find(Log.events.violation_flag));

% 安全: 最小车间距(矩形近似->质心距-半长和), 最小 TTC
gap = inf(size(Log.t)); ttc = inf(size(Log.t));
for k = 1:numel(Log.others)
    o = Log.others(k);
    dx = o.x(:) - ego.x(:); dy = o.y(:) - ego.y(:);
    dvx = o.vx(:) - ego.vx(:); dvy = o.vy(:) - ego.vy(:);
    dist = sqrt(dx.^2 + dy.^2) - (ego.len/2 + o.len/2);
    gap = min(gap, dist);
    rel = dx.*dvx + dy.*dvy;          % 相对速度沿视线投影
    tc = dist ./ max(-rel, 1e-6);     % 逼近时为正
    tc(dist <= 0 | rel >= 0) = inf;
    ttc = min(ttc, tc);
end
m.min_gap_m = min(gap);
m.min_TTC_s = min(ttc);

% CBF
m.h_min = min(Log.cbf.h);
m.h_min = m.h_min(1);

% 效率
m.end_x_m      = ego.x(end);
m.end_v_kmh    = norm([ego.vx(end), ego.vy(end)]) * 3.6;
m.avg_v_kmh    = mean(sqrt(ego.vx.^2 + ego.vy.^2)) * 3.6;
m.finish_time_s = Log.t(end);

% 舒适
m.max_abs_delta_deg = max(abs(ego.delta)) * 180/pi;
ax = ego.ax(:);
m.max_abs_ax  = max(abs(ax));
m.rms_jerk    = rms(diff(ax) / dt);
m.max_abs_ay  = max(abs(ego.ay));

% 计算
m.mpc_avg_ms  = mean(Log.solver.solve_time) * 1000;
m.mpc_max_ms  = max(Log.solver.solve_time) * 1000;
m.mpc_iters   = mean(Log.solver.iters);
m.mpc_feasible_rate = mean(Log.solver.feasible) * 100;   % %
m.plan_avg_ms = mean(Log.latency.plan) * 1000;
m.total_latency_ms = mean(Log.latency.total) * 1000;

% 规划
m.risk_cum      = Log.plan.risk_cum(end);
m.lane_switches = numel(find(diff(Log.plan.action) ~= 0));

m.status = Log.events.term_reason{end};
m.note   = '';
end

%% ---------- 汇总行 ----------
function row = mat2row(m)
row = {m.id, m.chapter, m.scenario, m.method, m.run, ...
    m.collision, m.offroad, m.min_gap_m, m.min_TTC_s, m.h_min, m.violation_count, ...
    m.end_x_m, m.end_v_kmh, m.avg_v_kmh, m.finish_time_s, ...
    m.max_abs_delta_deg, m.max_abs_ax, m.rms_jerk, m.max_abs_ay, ...
    m.mpc_avg_ms, m.mpc_max_ms, m.mpc_iters, m.mpc_feasible_rate, ...
    m.plan_avg_ms, m.total_latency_ms, m.risk_cum, m.lane_switches, m.status, m.note};
end

%% ---------- 单工况图 ----------
function plot_one(Log, m, outPng)
f = figure('Visible', 'off', 'Position', [100 100 1200 800]);
subplot(2,3,1); plot(Log.t, Log.ego.x, 'b'); hold on;
for k = 1:numel(Log.others), plot(Log.t, Log.others(k).x, '--'); end
title('纵向位置'); xlabel('t/s'); ylabel('x/m');
subplot(2,3,2); plot(Log.t, sqrt(Log.ego.vx.^2+Log.ego.vy.^2)*3.6);
title('车速'); xlabel('t/s'); ylabel('km/h');
subplot(2,3,3); plot(Log.t, Log.ego.delta*180/pi);
title('前轮转角'); xlabel('t/s'); ylabel('deg');
subplot(2,3,4); plot(Log.t, Log.ego.ax);
title('纵向加速度'); xlabel('t/s'); ylabel('m/s^2');
subplot(2,3,5); plot(Log.t, Log.cbf.h); hold on;
yline(0, 'r--'); title('CBF 裕度 h'); xlabel('t/s');
subplot(2,3,6); plot(Log.ego.x, Log.ego.y, 'b'); hold on;
for k = 1:numel(Log.others), plot(Log.others(k).x, Log.others(k).y, '--'); end
title('轨迹平面'); xlabel('x/m'); ylabel('y/m'); axis equal;
sgtitle(sprintf('%s  gap=%.2fm  TTC=%.2fs  hmin=%.3f', m.id, m.min_gap_m, m.min_TTC_s, m.h_min));
exportgraphics(f, outPng, 'Resolution', 150);
close(f);
end
