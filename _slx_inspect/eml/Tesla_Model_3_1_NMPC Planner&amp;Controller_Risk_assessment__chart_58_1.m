function [riskGrid_out, lbx_vec, ubx_vec, ymin_arr_out, ymax_arr_out] = fcn(pred_traj, ego_state)

Predictive_Horizon = 50;

lbx = [-100000; -5;  -100000; -100000; -100000; -100000; -7; -3.05; -3.05; -3.05; -3.05];
ubx = [ 100000;  5;   100000;  100000;  100000;  100000;  7;  3.05;  3.05;  3.05;  3.05];
lbx_out = repmat(lbx&apos;, Predictive_Horizon-1, 1);
ubx_out = repmat(ubx&apos;, Predictive_Horizon-1, 1);

gridParams.x_min = 0.5;    % 起点离车头0.5m开始
gridParams.x_max = 50;     % 向前100m
gridParams.nx    = 50;     % 纵向分100点（与预测步数可对应）
gridParams.y_min = -5;     % 左右各5m
gridParams.y_max = 5;
gridParams.ny    = 40;
gridParams.R_safe= 1.5;    % 安全半径（m）
gridParams.dt= 0.05;    % 时间间隔
gridParams.Predictive_Horizon= 50;
risk_threshold = 0.4;


[~, ~, riskGrid, ymin_arr_out, ymax_arr_out] = compute_occupancy_bounds(pred_traj, ego_state, gridParams, risk_threshold);

% x 的约束
for k = 1:(Predictive_Horizon-1)
    lbx_out(k,1) = ego_state(1);         % x_min
    ubx_out(k,1) = ego_state(1) + 50;    % x_max
end

% y 的约束（y 是状态第 2 个元素）
lbx_out(:,2) = ymin_arr_out;
ubx_out(:,2) = ymax_arr_out;

lbx_vec = reshape(lbx_out&apos;, [], 1);
ubx_vec = reshape(ubx_out&apos;, [], 1);

% b = riskGrid(1,:);
% a = b;
riskGrid_out = reshape(riskGrid&apos;,[],1);


end
