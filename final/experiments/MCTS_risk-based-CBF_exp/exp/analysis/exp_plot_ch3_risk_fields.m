function exp_plot_ch3_risk_fields(out_dir)
%EXP_PLOT_CH3_RISK_FIELDS 画单车、多车与静止车辆的解析风险带示意。
%   轨迹按示例参数构造，用于解释规划域风险模型。
E = exp_default_config();
if nargin < 1 || isempty(out_dir) || strlength(out_dir) == 0
    out_dir = fullfile(fileparts(E.log_dir), 'results', 'figs');
end
if ~isfolder(out_dir), mkdir(out_dir); end

t = (0:E.plan.dt:E.plan.T).';
X1 = 20 + 15 * t;
Y1 = zeros(size(t));
X2 = [X1, 35 + 12 * t, 51 + 9 * t];
Y2 = [Y1, E.road.lane_w * ones(size(t)), -E.road.lane_w * ones(size(t))];
X3 = 42 * ones(size(t));
Y3 = zeros(size(t));
scenarios = {'单辆行驶车辆', X1, Y1; '三辆行驶车辆', X2, Y2; '静止车辆', X3, Y3};
x = linspace(10, 90, 240);
y = linspace(-E.road.half_w, E.road.half_w, 100);
[X, Y] = meshgrid(x, y);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1100 740]);
cleanup = onCleanup(@() close(f)); %#ok<NASGU>
tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
colormap(f, parula);
for i = 1:size(scenarios,1)
    PX = scenarios{i,2}; PY = scenarios{i,3};
    R = planning_risk_eval(X, Y, PX, PY, E.prisk);
    ax = nexttile;
    imagesc(ax, x, y, R);
    set(ax, 'YDir', 'normal');
    hold(ax, 'on');
    for y_lane = [-0.5 0.5] * E.road.lane_w
        yline(ax, y_lane, 'w:');
    end
    plot(ax, PX, PY, 'w--', 'LineWidth', 1.1);
    plot(ax, PX(1,:), PY(1,:), 'wo', 'MarkerSize', 6, 'LineWidth', 1.2);
    h = colorbar(ax);
    h.Label.String = '规划域风险';
    if i == 3
        caxis(ax, [0 E.prisk.a_base]);
    else
        caxis(ax, [0 max(R(:))]);
    end
    title(ax, scenarios{i,1});
    ylabel(ax, 'Y / m');
end
xlabel(ax, 'X / m');
exportgraphics(f, fullfile(out_dir, 'CH3_risk_field_examples.png'), 'Resolution', 300);
savefig(f, fullfile(out_dir, 'CH3_risk_field_examples.fig'));
end
