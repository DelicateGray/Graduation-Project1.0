function [PX, PY] = scenario_native_prediction(cur, t, tau, N)
%SCENARIO_NATIVE_PREDICTION 将已保存的 PreScan 轨迹增量锚定到本次测量。
%   开始切入前，预测保持当前车道。远处停放车保持原位置。
query = [t; t + tau(:)];
x = interp1(N.t, N.x, query, 'linear', 'extrap');
y = interp1(N.t, N.y, query, 'linear', 'extrap');
PX = cur(:,1).' + x(2:end,:) - x(1,:);
PY = cur(:,2).' + y(2:end,:) - y(1,:);
hidden = t < N.cutin_onset_s - 1e-9;
PY(:,hidden) = repmat(cur(hidden,2).', numel(tau), 1);
PX(:,~N.active) = repmat(cur(~N.active,1).', numel(tau), 1);
PY(:,~N.active) = repmat(cur(~N.active,2).', numel(tau), 1);
end
