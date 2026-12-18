function [T, G] = exp_export_ch3(out_dir, log_dir)
%EXP_EXPORT_CH3 导出第三章设置表、主对比、消融和论文图。
%   exp_export_ch3() 使用实验默认日志目录。比较指标来自实测日志。
E = exp_default_config();
if nargin < 2 || isempty(log_dir) || strlength(log_dir) == 0, log_dir = E.log_dir; end
if nargin < 1 || isempty(out_dir) || strlength(out_dir) == 0
    out_dir = fullfile(fileparts(log_dir), 'results');
end
if ~isfolder(out_dir), mkdir(out_dir); end
fig_dir = fullfile(out_dir, 'figs');
C = exp_cases_ch3();

T = table();
G = table();
if ~isempty(dir(fullfile(log_dir, 'CH3_*.mat')))
    [T, G] = exp_summarize('CH3_*', fullfile(out_dir, 'CH3_summary.xlsx'), log_dir);
end

out_xlsx = fullfile(out_dir, 'CH3_tables.xlsx');
writetable(scenario_table(C), out_xlsx, 'Sheet', '3-a', 'WriteMode', 'overwritesheet');
writetable(parameter_table(E), out_xlsx, 'Sheet', '3-b', 'WriteMode', 'overwritesheet');
main = comparison_table(C([C.tier] == 1), G);
writetable(main, out_xlsx, 'Sheet', '3-c', 'WriteMode', 'overwritesheet');
representative = ismember({C.scenario_id}, {'S1-dense', 'S4-ttc3'});
baseline = [C.tier] == 1 & strcmp({C.method}, 'MCTS');
abl = comparison_table(C(representative & (baseline | [C.tier] == 2)), G);
writetable(abl, out_xlsx, 'Sheet', '3-d', 'WriteMode', 'overwritesheet');
fprintf('第三章论文表：%s（已记录 %d 次运行 / %d 次计划运行）\n', out_xlsx, height(T), numel(C));

exp_plot_ch3_risk_fields(fig_dir);
plot_budget(abl, fig_dir, E.mcts.iterations);
plot_case('CH3_DEMO-GUI_MCTS_run1', [4 8 12]);
plot_case('CH3_DEMO-GUI_DP_run1', [4 8 12]);
plot_case('CH3_S1-dense_MCTS_run1', [4 8 12]);
plot_case('CH3_S3-rear20_MCTS_run1', [4 8 12]);
plot_case('CH3_S4-ttc3_MCTS_run1', [8 12 16]);

    function plot_case(name, snap_times)
        log_path = fullfile(log_dir, [name '.mat']);
        if ~isfile(log_path), return; end
        S = load(log_path, 'R');
        required = {'lg_xtraj', 'lg_surround_vehicle_info'};
        if ~isempty(S.R.error) || ~all(isfield(S.R.sig, required))
            fprintf('跳过 %s 的论文图，日志无有效轨迹。\n', name);
            return
        end
        if ~all(isfield(S.R.sig, {'lg_targetvehicle_traj', 'lg_decision_result'}))
            snap_times = [];
        end
        t = S.R.sig.lg_xtraj.t;
        if numel(t) < 2, return; end
        snap_times = snap_times(snap_times >= t(1) & snap_times <= t(end));
        exp_plot_run(name, fig_dir, snap_times, log_dir);
    end
end

function T = scenario_table(C)
% 每个场景三个周车槽位，保留每次重复试验的切入启动延迟。
C = C([C.tier] == 1 & strcmp({C.method}, 'MCTS'));
C1 = C([C.run_id] == 1);
rows = cell(numel(C1) * 3, 14);
k = 0;
for i = 1:numel(C1)
    E = C1(i);
    repeated = C(strcmp({C.scenario_id}, E.scenario_id));
    for j = 1:numel(E.scenario.actors)
        A = E.scenario.actors(j);
        delay = arrayfun(@(c) c.scenario.actors(j).lc.delay, repeated);
        parked = A.v0 == 0 && A.y0 < -10;
        ttc = nan; y_to = nan; vlat = nan;
        if ~strcmp(A.lc.type, 'none')
            ttc = A.lc.ttc0;
            y_to = A.lc.y_to;
            vlat = A.lc.vlat;
        end
        k = k + 1;
        rows(k,:) = {string(E.scenario_id), E.stop_time, j, A.x0, A.y0, A.v0 * 3.6, ...
            parked, string(A.lc.type), ttc, y_to, vlat, delay(1), delay(2), delay(3)};
    end
end
T = cell2table(rows(1:k,:), 'VariableNames', {'scenario','stop_time_s','actor', ...
    'x0_rel_m','y0_m','v0_kmh','parked','maneuver','ttc_trigger_s','y_target_m', ...
    'vlat_mps','delay_run1_s','delay_run2_s','delay_run3_s'});
end

function T = parameter_table(E)
P = E.plan; M = E.mcts; R = E.prisk; D = E.dp;
T = cell2table({ ...
    '规划域', '规划窗口', P.T, 's';
    '规划域', '节点间隔', P.dt, 's';
    '规划域', '节点数（含当前状态）', P.N, '个';
    '规划域', '重规划周期', P.period, 's';
    '规划域', '期望车速', E.v_des * 3.6, 'km/h';
    'MCTS', '搜索阶段', P.stage_T, 's';
    'MCTS', '每阶段子步', P.substeps, '个';
    'MCTS', '搜索预算', M.iterations, '次';
    'MCTS', '探索系数', M.c_uct, '—';
    'MCTS', '回报尺度', M.uct_scale, '—';
    'MCTS', '折扣因子', M.gamma, '—';
    'MCTS', '风险回报权重', M.w_risk, '—';
    'MCTS', '速度回报权重', M.w_speed, '—';
    'MCTS', '碰撞或越界惩罚', M.collision, '—';
    'MCTS', '纵横同时切换惩罚', M.comfort(1), '—';
    'MCTS', '仅纵向切换惩罚', M.comfort(2), '—';
    'MCTS', '仅横向切换惩罚', M.comfort(3), '—';
    'MCTS', '碰撞椭圆纵向半轴', M.col_s, 'm';
    'MCTS', '碰撞椭圆横向半轴', M.col_d, 'm';
    '风险带', '基础幅值', R.a_base, '—';
    '风险带', '弧长调制系数', R.q, 'm^-2';
    '风险带', '扩散系数', R.b, '—';
    '风险带', '基准宽度', R.c, 'm';
    '风险带', '最小空间尺度', R.sigma_min, 'm';
    'DP', '风险权重', D.w_risk, '—';
    'DP', '横向位置权重', D.w_lat, '—';
    'DP', '横向位置切换权重', D.w_change, '—';
    'DP', '近场目标时刻', D.trigger_time, 's';
    'DP', '横向过渡时间', D.Lc_time, 's'}, ...
    'VariableNames', {'component','parameter','value','unit'});
end

function T = comparison_table(C, G)
key_names = {'scenario','method'};
keys = table(string({C.scenario_id}).', string({C.method}).', 'VariableNames', key_names);
[~, first, ids] = unique(keys, 'rows', 'stable');
T = keys(first,:);
T.n_planned = accumarray(ids, 1, [height(T), 1]);
T.n_logged = zeros(height(T), 1);
T.n_valid = zeros(height(T), 1);
T.n_error = zeros(height(T), 1);
measure_names = {'min_gap_m','min_ttc_s','min_thw_s','plan_risk_exposure','v_mean_kmh', ...
    't_goal_s','lane_changes','plan_ms_mean','plan_ms_max','delta_max_deg','jerk_rms'};
measures = string(measure_names) + ["_mean"; "_std"];
metrics = [{'success_rate'}, cellstr(measures(:)).'];
for k = 1:numel(metrics)
    T.(metrics{k}) = nan(height(T), 1);
end
if isempty(G), return; end
[found, loc] = ismember(T(:,key_names), G(:,key_names), 'rows');
T.n_logged(found) = G.n(loc(found));
T.n_valid(found) = G.n_valid(loc(found));
T.n_error(found) = G.n_error(loc(found));
for k = 1:numel(metrics)
    name = metrics{k};
    if ismember(name, G.Properties.VariableNames)
        T.(name)(found) = G.(name)(loc(found));
    end
end
end

function plot_budget(T, out_dir, baseline_iterations)
budgets = [50 100 baseline_iterations 300];
methods = ["MCTSit50" "MCTSit100" "MCTS" "MCTSit300"];
scenes = unique(T.scenario, 'stable');
times = nan(numel(scenes), numel(budgets));
risks = times;
for k = 1:numel(scenes)
    for j = 1:numel(budgets)
        r = T.scenario == scenes(k) & T.method == methods(j);
        times(k,j) = T.plan_ms_mean_mean(r);
        risks(k,j) = T.plan_risk_exposure_mean(r);
    end
end
if ~any(isfinite(times), 'all') && ~any(isfinite(risks), 'all'), return; end
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1050 420]);
cleanup = onCleanup(@() close(f)); %#ok<NASGU>
tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
ax = nexttile;
plot(ax, budgets, times.', 'o-', 'LineWidth', 1.4);
grid(ax, 'on'); xticks(ax, budgets);
xlabel(ax, 'MCTS 迭代次数'); ylabel(ax, '平均规划耗时 / ms');
legend(ax, scenes, 'Location', 'best');
ax = nexttile;
plot(ax, budgets, risks.', 'o-', 'LineWidth', 1.4);
grid(ax, 'on'); xticks(ax, budgets);
xlabel(ax, 'MCTS 迭代次数'); ylabel(ax, '累计规划域风险');
legend(ax, scenes, 'Location', 'best');
exportgraphics(f, fullfile(out_dir, 'CH3_mcts_budget.png'), 'Resolution', 300);
savefig(f, fullfile(out_dir, 'CH3_mcts_budget.fig'));
end
