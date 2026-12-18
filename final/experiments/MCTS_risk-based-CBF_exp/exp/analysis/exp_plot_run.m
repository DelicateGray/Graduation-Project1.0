function exp_plot_run(name, out_dir, snap_times, log_dir)
%EXP_PLOT_RUN 单次运行的论文用图：(a) 轨迹俯视 + 周车快照；(b) 横向位置/车速/前轮转角/纵向加速度时程；
%   (c) 控制域归一风险与屏障裕度 h；(d) 指定时刻的规划域风险地图 + 长时域参考（第三章）。
%   exp_plot_run('CH4_CI-7_full_run1')
%   exp_plot_run('CH3_S1-dense_MCTS_run1', '', [4 8 12])
D = exp_default_config();
if nargin < 4 || isempty(log_dir), log_dir = D.log_dir; end
if nargin < 2 || isempty(out_dir) || strlength(out_dir) == 0
    out_dir = fullfile(fileparts(log_dir), 'results', 'figs');
end
if nargin < 3, snap_times = []; end
S = load(fullfile(log_dir, [char(name) '.mat']), 'R'); R = S.R; E = R.EXP;
[ego, t] = exp_log_signal(R.sig, 'lg_xtraj', 11);
SV = exp_log_signal(R.sig, 'lg_surround_vehicle_info', 12, t);
if ~isempty(R.error) || isempty(ego) || isempty(SV) || any(~isfinite(ego(:))) || any(~isfinite(SV(:)))
    error('exp_plot_run:incomplete', '运行 %s 缺少可绘制的有效轨迹。', name);
end
if ~isfolder(out_dir), mkdir(out_dir); end
X = ego(:,1); Y = ego(:,2); vx = ego(:,4); vy = ego(:,5); r = ego(:,6);
half_road = E.road.half_w;
lanes = (-E.road.n_lanes/2+1:E.road.n_lanes/2-1)*E.road.lane_w;

%% (a) 俯视轨迹
f1 = paper_figure(1200, 300); hold on; box on;
xl = [min(X)-10, max(X)+20];
for yl = [-half_road half_road], plot(xl, [yl yl], 'k-', 'LineWidth', 1.5); end
for yl = lanes, plot(xl, [yl yl], 'k--'); end
plot(X, Y, 'r-', 'LineWidth', 1.8);
ts = t(1):2:t(end);
for k = 1:numel(ts)
    [~, j] = min(abs(t - ts(k)));
    rect(X(j), Y(j), ego(j,3), E.dims.ego, [1 0 0]);
    for i = 1:3
        if any(SV(j,4*i-3:4*i) ~= 0) && abs(SV(j,4*i-2)) < half_road + 2
            rect(SV(j,4*i-3), SV(j,4*i-2), deg2rad(SV(j,4*i)), E.dims.obs(i,:), [0 0.3 0.8]);
            text(SV(j,4*i-3), SV(j,4*i-2)+1.6, sprintf('%.0fs', ts(k)), 'FontSize', 7, 'HorizontalAlignment', 'center');
        end
    end
end
axis equal; xlim(xl); ylim([min(-half_road, min(Y))-2, max(half_road, max(Y))+2]);
xlabel('X / m'); ylabel('Y / m');
title(name, 'Interpreter', 'none');
save_fig(f1, out_dir, [name '_a_xy']);

%% (b) 时程
f2 = paper_figure(900, 700);
if isscalar(t), ax = nan; else, ax = movmean(gradient(vx, t) - vy .* r, 3); end
subplot(4,1,1); plot(t, Y, 'LineWidth', 1.2); ylabel('Y / m'); grid on;
subplot(4,1,2); plot(t, vx*3.6, 'LineWidth', 1.2); ylabel('v_x / (km/h)'); grid on;
subplot(4,1,3); plot(t, ego(:,7)*0.1*180/pi, 'LineWidth', 1.2); ylabel('\delta / (°)'); grid on;
subplot(4,1,4); plot(t, ax, 'LineWidth', 1.2); ylabel('a_x / (m/s^2)'); xlabel('t / s'); grid on;
save_fig(f2, out_dir, [name '_b_time']);

%% (c) 控制域风险与 h
[rn, h] = exp_control_trace(R.sig, t, ego);
if any(isfinite(rn))
    f3 = paper_figure(900, 350);
    plot(t, rn, 'LineWidth', 1.2); hold on; plot(t, h, 'LineWidth', 1.2);
    yline(0, 'k:', 'HandleVisibility', 'off');
    legend('归一风险 R_{norm}', '屏障裕度 h'); xlabel('t / s'); grid on;
    save_fig(f3, out_dir, [name '_c_risk']);
end

%% (d) 规划域风险地图快照
snap_times = snap_times(isfinite(snap_times) & snap_times >= t(1) & snap_times <= t(end));
snap = zeros(numel(snap_times),1);
for q = 1:numel(snap_times), [~, snap(q)] = min(abs(t - snap_times(q))); end
if isempty(snap), return; end
horizon_points = min(E.pred.N, round(E.plan.T/E.pred.dt));
p2 = exp_log_signal(R.sig, 'lg_targetvehicle_traj', 6*horizon_points, t(snap));
dr = exp_log_signal(R.sig, 'lg_decision_result', 4*E.plan.N, t(snap));
if ~isempty(p2) && ~isempty(dr)
    f4 = paper_figure(1200, 250*numel(snap));
    for q = 1:numel(snap)
        j = snap(q);
        Mk = reshape(p2(q,:), 6, []).';
        PX = [SV(j,1:4:12); Mk(:,1:2:end)]; PY = [SV(j,2:4:12); Mk(:,2:2:end)];
        xa = X(j) + linspace(E.prisk.x_range(1), E.prisk.x_range(2), E.prisk.nx);
        ya = linspace(E.prisk.y_range(1), E.prisk.y_range(2), E.prisk.ny);
        [XG, YG] = meshgrid(xa, ya);
        M = planning_risk_eval(XG, YG, PX, PY, E.prisk);
        if strcmpi(E.prisk.normalize, 'max') && max(M(:)) > 1e-9, M = M/max(M(:)); end
        subplot(numel(snap), 1, q);
        imagesc(xa, ya, M); set(gca, 'YDir', 'normal'); colormap(parula); colorbar; hold on;
        tr = reshape(dr(q,:), [], 4);
        plot(tr(:,1), tr(:,2), 'w-', 'LineWidth', 2);
        plot(X(j), Y(j), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 10);
        for yl = [-half_road lanes half_road], plot(xa([1 end]), [yl yl], 'w:'); end
        title(sprintf('t = %.1f s', t(j))); ylabel('Y / m');
    end
    xlabel('X / m');
    save_fig(f4, out_dir, [name '_d_riskmap']);
end
end

function f = paper_figure(w, h)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 w h], ...
    'DefaultAxesFontName', 'SimSun', 'DefaultTextFontName', 'SimSun');
end

function rect(cx, cy, yaw, LW, col)
c = cos(yaw); s = sin(yaw); l = LW(1)/2; w = LW(2)/2;
P = [l w; -l w; -l -w; l -w] * [c s; -s c] + [cx cy];
patch(P(:,1), P(:,2), col, 'FaceAlpha', 0.35, 'EdgeColor', col);
end

function save_fig(f, d, n)
exportgraphics(f, fullfile(d, [n '.png']), 'Resolution', 300);
savefig(f, fullfile(d, [n '.fig']));
close(f);
end
