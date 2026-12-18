function [risk, h, cbf] = exp_control_trace(sig, t, ego)
%EXP_CONTROL_TRACE 按统一求解器的节点 0 参数重算控制域风险和屏障残差。
P0 = exp_log_signal(sig, 'lg_traj_params', 16, t);
risk = []; h = []; cbf = [];
if isempty(P0), return; end

raw = zeros(size(t)); gx = raw; gy = raw;
for i = 1:3
    b = 4*(i-1);
    sigma = max(P0(:,b+4), eps);
    sl = 5.0*sigma; st = 1.2*sigma;
    ex = ego(:,1) - P0(:,b+1); ey = ego(:,2) - P0(:,b+2);
    ri = P0(:,b+3) .* exp(-0.5*((ex./sl).^2 + (ey./st).^2));
    raw = raw + ri;
    gx = gx - ri .* ex ./ sl.^2;
    gy = gy - ri .* ey ./ st.^2;
end
clipped = min(max(raw, 0), 1e4);
risk = clipped ./ (1 + clipped);
h = P0(:,15) - risk;
d_norm = (raw > 0 & raw < 1e4) ./ (1 + clipped).^2;
vwx = ego(:,4) .* cos(ego(:,3)) - ego(:,5) .* sin(ego(:,3));
vwy = ego(:,4) .* sin(ego(:,3)) + ego(:,5) .* cos(ego(:,3));
cbf = -d_norm .* (gx .* vwx + gy .* vwy) + P0(:,14) .* h;

% 参数尚未写入节点时，Rate Transition 可能输出全零。
valid = all(isfinite(P0),2) & P0(:,15) > 0 & all(P0(:,4:4:12) > 0,2);
risk(~valid) = nan; h(~valid) = nan; cbf(~valid) = nan;
end
