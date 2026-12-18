function exp_ch4_report(log_dir, out_dir)
%EXP_CH4_REPORT 输出第四章工况表、基于日志的论文表及对比图。
%   exp_ch4_report() 使用实验默认日志和结果路径。
%   exp_ch4_report(log_dir, out_dir) 可复核一组独立运行。
E = exp_default_config();
if nargin < 1 || isempty(log_dir), log_dir = E.log_dir; end
if nargin < 2 || isempty(out_dir), out_dir = fullfile(fileparts(log_dir), 'results'); end
if ~isfolder(out_dir), mkdir(out_dir); end
xlsx = fullfile(out_dir, 'CH4_tables.xlsx');
C = exp_cases_ch4();
labels = compose("CI-%d", (1:10).');
test_cases = nan(numel(labels), 4);
for i = 1:numel(labels)
    k = find(strcmp({C.scenario_id}, labels(i)), 1);
    P = C(k).scenario.parameters;
    test_cases(i,:) = [P.d0 P.dv P.vlat P.nominal_ttc_s];
end
U = array2table(test_cases, 'VariableNames', {'d0_m','dv_kmh','vlat_mps','nominal_ttc_s'});
U = addvars(U, labels, 'Before', 1, 'NewVariableNames', 'scenario');
writetable(U, xlsx, 'Sheet', '4a_CutIn', 'WriteMode', 'replacefile');
writetable(controller_parameters(E), xlsx, 'Sheet', '4b_Controller');

if isempty(dir(fullfile(log_dir, 'CH4_CI-*_run*.mat')))
    fprintf('已写入第四章工况与控制配置表。未找到第四章运行日志。\n');
    return
end
[T, G] = exp_summarize('CH4_CI-*', fullfile(out_dir, 'CH4_summary.xlsx'), log_dir);
if isempty(G), return; end
id_cols = {'scenario','method','n','n_valid','n_error','success_rate'};
cmp_cols = {'min_gap_m_pm','min_ttc_s_pm','h_min_pm','dx_m_pm','v_end_kmh_pm', ...
            'delta_max_deg_pm','ax_max_pm','jerk_rms_pm'};
G = sortrows(addvars(G, str2double(extractAfter(string(G.scenario), "CI-")), ...
    'NewVariableNames', 'scenario_number'), {'scenario_number', 'method'});
M = string(G.method);
main = ismember(M, ["full","ellipse","tracking"]);
write_rows(G(main,:), [id_cols, cmp_cols], xlsx, '4c_MainComparison');
ablation = ismember(M, ["full","risk_cost_only","cbf_only"]);
write_rows(G(ablation,:), [id_cols, cmp_cols], xlsx, '4d_Ablation');

noise_types = ["iid0.1","iid0.3","iid0.5","drift0.2","drift0.5","delay0.1","delay0.2","hold0.2","hold0.4"];
noise = endsWith(M, "_" + noise_types);
J = G(noise,:);
delta = nan(height(J), 3);
for i = 1:height(J)
    ref = G(string(G.scenario) == string(J.scenario(i)) & M == "full", :);
    if ~isempty(ref) && all(ismember({'min_gap_m_mean','h_min_mean'}, G.Properties.VariableNames))
        delta(i,:) = [J.success_rate(i) - ref.success_rate, ...
            J.min_gap_m_mean(i) - ref.min_gap_m_mean, J.h_min_mean(i) - ref.h_min_mean];
    end
end
J = addvars(J, delta(:,1), delta(:,2), delta(:,3), 'NewVariableNames', ...
    {'success_delta_vs_full','gap_delta_vs_full_m','h_delta_vs_full'});
write_rows(J, [id_cols, {'min_gap_m_pm','h_min_pm','success_delta_vs_full','gap_delta_vs_full_m', ...
    'h_delta_vs_full'}], xlsx, '4e_PredictionErrors');

mu = ismember(string(G.scenario), ["CI-1","CI-7"]) & (ismember(M, ["full","ellipse"]) | contains(M, "_mu"));
write_rows(G(mu,:), [id_cols, {'mu_mean','min_gap_m_pm','ay_max_mean','delta_max_deg_pm'}], xlsx, '4f_Friction');
rt = runtime_table(T, log_dir);
writetable(rt, xlsx, 'Sheet', '4g_Runtime');
sens = G(contains(M, "_g") & contains(M, "_thr"), :);
write_rows(sens, [id_cols, {'min_gap_m_pm','h_min_pm'}], xlsx, '4h_Sensitivity');

fig_dir = fullfile(out_dir, 'figs');
if ~isfolder(fig_dir), mkdir(fig_dir); end
plot_ci7(log_dir, fig_dir);
plot_noise(J, noise_types, fig_dir);
plot_sensitivity(sens, fig_dir);
fprintf('已写入第四章表格 %s（共 %d 次运行）。\n', xlsx, height(T));
end

function tab = controller_parameters(E)
param = ["Ts"; "N"; "PredictionWindow"; "ExpectedSpeed"; "SolverIntegrator"; "TrackWeights"; ...
    "TerminalWeights"; "SmoothWeights"; "RiskWeight"; "q_ctl"; "a_base"; "b"; "sigma0"; ...
    "sigma_min"; "r_thr"; "gamma_cbf"; "gamma_ellipse"; "slack_L1_lower"; "slack_L2_lower"];
integrator = "ERK（默认）";
terminal = "[40,1200,40,40]（默认）";
info = fullfile(exp_project_root(), 'c_generated_code', 'exp_solver_build_info.mat');
if isfile(info)
    S = load(info, 'result');
    integrator = upper(string(S.result.method));
    if S.result.terminal_scaled, terminal = "[40,1200,40,40]"; else, terminal = "[1,30,1,1]"; end
end
val = [string([E.mpc.Ts; E.mpc.N; E.mpc.N*E.mpc.Ts; 3.6*E.v_des]); ...
    integrator; "[40,1200,40,40]"; terminal; "[2500,50,50,50,50]"; "100"; ...
    string([E.ctl.q; E.ctl.a_base; E.ctl.b; E.ctl.sigma0; E.ctl.sigma_min; ...
    E.ctl.r_thr; E.ctl.gamma_cbf; E.ctl.gamma_ell; 1e6; 1e3])];
unit = ["s"; "区间"; "s"; "km/h"; ""; ""; ""; ""; ""; "m^-2"; ""; ""; ...
    "m"; "m"; ""; "s^-1"; "每步"; ""; ""];
tab = table(param, val, unit, 'VariableNames', {'parameter','value','unit'});
end

function write_rows(G, cols, xlsx, sheet)
writetable(G(:, intersect(cols, G.Properties.VariableNames, 'stable')), xlsx, 'Sheet', sheet);
end

function rt = runtime_table(T, log_dir)
methods = ["full"; "ellipse"; "tracking"];
rt = table(methods, 'VariableNames', {'method'});
rt.n_valid = zeros(height(rt), 1);
metrics = {'mpc_ms_mean','mpc_ms_p95','mpc_ms_max','sqp_mean','infeasible_ratio'};
for k = 1:numel(metrics), rt.(metrics{k}) = nan(height(rt), 1); end
for i = 1:height(rt)
    u = T(string(T.method) == rt.method(i) & T.metrics_valid, :);
    rt.n_valid(i) = height(u);
    if isempty(u), continue; end
    cpu = cell(height(u),1);
    sqp = cpu;
    status = cpu;
    for k = 1:height(u)
        S = load(fullfile(log_dir, string(u.name(k)) + ".mat"), 'R');
        cpu{k} = 1e3 * exp_log_signal(S.R.sig, 'lg_cpu', 1);
        sqp{k} = exp_log_signal(S.R.sig, 'lg_sqp', 1);
        status{k} = exp_log_signal(S.R.sig, 'lg_status', 1);
    end
    c = vertcat(cpu{:});
    c = sort(c(isfinite(c) & c >= 0));
    if ~isempty(c)
        rt.mpc_ms_mean(i) = mean(c);
        rt.mpc_ms_p95(i) = c(ceil(0.95*numel(c)));
        rt.mpc_ms_max(i) = c(end);
    end
    rt.sqp_mean(i) = mean(vertcat(sqp{:}), 'omitnan');
    rt.infeasible_ratio(i) = mean(vertcat(status{:}) ~= 0);
end
end

function plot_ci7(log_dir, out_dir)
methods = {'full','ellipse','tracking'};
labels = {'风险 CBF-MPC','椭圆 CBF-MPC','普通 MPC'};
data = cell(size(methods)); time = data; actors = data; risk = data; barrier = data;
for k = 1:numel(methods)
    file = fullfile(log_dir, sprintf('CH4_CI-7_%s_run1.mat', methods{k}));
    if ~isfile(file), return; end
    S = load(file, 'R');
    if ~isempty(S.R.error), return; end
    [data{k}, time{k}] = exp_log_signal(S.R.sig, 'lg_xtraj', 11);
    if size(data{k},1) < 2 || any(~isfinite(data{k}(:))), return; end
    actors{k} = exp_log_signal(S.R.sig, 'lg_surround_vehicle_info', 2);
    [risk{k}, barrier{k}] = exp_control_trace(S.R.sig, time{k}, data{k});
end
road = S.R.EXP.road;

f = paper_figure(1100, 350);
ax = axes(f); hold(ax, 'on'); grid(ax, 'on');
for k = 1:numel(methods)
    line = plot(ax, data{k}(:,1), data{k}(:,2), 'DisplayName', labels{k}, 'LineWidth', 1.5);
    if ~isempty(actors{k})
        plot(ax, actors{k}(:,1), actors{k}(:,2), '--', 'Color', line.Color, 'HandleVisibility', 'off');
    end
end
for y = [-road.half_w, -road.lane_w/2, road.lane_w/2, road.half_w]
    yline(ax, y, 'k:', 'HandleVisibility', 'off');
end
xlabel(ax, 'X / m'); ylabel(ax, 'Y / m'); legend(ax, 'Location', 'best');
title(ax, '虚线表示切入车辆轨迹');
save_fig(f, out_dir, 'CH4_CI-7_comparison_a_xy');

f = paper_figure(900, 690);
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact');
yl = {'Y / m','v_x / (km/h)','δ / (°)','a_x / (m/s^2)'};
for n = 1:numel(yl)
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for k = 1:numel(methods)
        X = data{k}; t = time{k};
        values = [X(:,2), 3.6*X(:,4), rad2deg(0.1*X(:,7)), ...
            movmean(gradient(X(:,4), t) - X(:,5).*X(:,6), 3)];
        plot(ax, t, values(:,n), 'DisplayName', labels{k}, 'LineWidth', 1.3);
    end
    ylabel(ax, yl{n});
    if n == 1, legend(ax, 'Location', 'best'); end
end
xlabel(tl, 't / s');
save_fig(f, out_dir, 'CH4_CI-7_comparison_b_time');

if any(cellfun(@(x) ~any(isfinite(x)), risk)), return; end
f = paper_figure(900, 520);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
for n = 1:2
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    q = risk;
    if n == 2, q = barrier; yline(ax, 0, 'k:', 'HandleVisibility', 'off'); end
    for k = 1:numel(methods)
        plot(ax, time{k}, q{k}, 'DisplayName', labels{k}, 'LineWidth', 1.3);
    end
    if n == 1, ylabel(ax, 'R_{norm}'); legend(ax, 'Location', 'best');
    else, ylabel(ax, 'h');
    end
end
xlabel(tl, 't / s');
save_fig(f, out_dir, 'CH4_CI-7_comparison_c_risk');
end

function plot_noise(G, labels, out_dir)
if isempty(G) || ~ismember('min_gap_m_mean', G.Properties.VariableNames) || ~any(G.n_valid > 0), return; end
f = paper_figure(1250, 650);
tl = tiledlayout(f, 2, 3, 'TileSpacing', 'compact');
scenarios = ["CI-1","CI-7","CI-9"];
metrics = {'min_gap_m_mean','success_rate'};
for m = 1:numel(metrics)
    for s = 1:numel(scenarios)
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        for method = ["full","ellipse"]
            y = nan(size(labels));
            for i = 1:numel(labels)
                k = find(string(G.scenario) == scenarios(s) & string(G.method) == method+"_"+labels(i), 1);
                if ~isempty(k), y(i) = G.(metrics{m})(k); end
            end
            plot(ax, 1:numel(labels), y, '-o', 'DisplayName', method, 'LineWidth', 1.3);
        end
        xticks(ax, 1:numel(labels)); xticklabels(ax, labels); xtickangle(ax, 45);
        title(ax, scenarios(s));
        if m == 1, ylabel(ax, '最小间距 / m'); else, ylabel(ax, '成功率'); ylim(ax, [0 1.05]); end
        if m == 1 && s == 1, legend(ax, 'Location', 'best'); end
    end
end
save_fig(f, out_dir, 'CH4_prediction_errors');
end

function plot_sensitivity(G, out_dir)
if isempty(G), return; end
gammas = [0.1 0.25 0.5 1]; thresholds = [0.1 0.2 0.3];
Z = nan(numel(gammas), numel(thresholds));
for i = 1:numel(gammas)
    for j = 1:numel(thresholds)
        key = sprintf('full_g%.2g_thr%.2g', gammas(i), thresholds(j));
        k = find(string(G.method) == key, 1);
        if ~isempty(k), Z(i,j) = G.success_rate(k); end
    end
end
if ~any(isfinite(Z(:))), return; end
f = paper_figure(680, 445);
ax = axes(f);
im = imagesc(ax, Z, [0 1]);
im.AlphaData = isfinite(Z);
set(ax, 'YDir', 'normal');
xticks(ax, 1:numel(thresholds)); xticklabels(ax, string(thresholds));
yticks(ax, 1:numel(gammas)); yticklabels(ax, string(gammas));
xlabel(ax, '风险阈值'); ylabel(ax, 'γ / s^{-1}');
cb = colorbar(ax); cb.Label.String = '成功率';
save_fig(f, out_dir, 'CH4_gamma_threshold');
end

function f = paper_figure(w, h)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 w h], ...
    'DefaultAxesFontName', 'SimSun', 'DefaultTextFontName', 'SimSun');
end

function save_fig(f, out_dir, name)
exportgraphics(f, fullfile(out_dir, [name '.png']), 'Resolution', 300);
savefig(f, fullfile(out_dir, [name '.fig']));
close(f);
end
