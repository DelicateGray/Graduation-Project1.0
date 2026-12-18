function [x_axis, y_axis, M, F] = planning_risk_map_patent(ego_x, PX, PY)
%PLANNING_RISK_MAP_PATENT 构建规划域风险代价地图（网格）并返回插值器。
%   F 用法：r = F(y, x)；网格外返回 NaN，调用方按 0 处理（与原代码一致）。
global EXP
P = EXP.prisk;
x_axis = linspace(ego_x + P.x_range(1), ego_x + P.x_range(2), P.nx);
y_axis = linspace(P.y_range(1), P.y_range(2), P.ny);
[XG, YG] = meshgrid(x_axis, y_axis);
M = planning_risk_eval(XG, YG, PX, PY, P);
if strcmpi(P.normalize, 'max')
    pk = max(M(:));
    if pk > 1e-9, M = M ./ pk; end
end
F = griddedInterpolant({y_axis, x_axis}, M, 'linear', 'none');
end
