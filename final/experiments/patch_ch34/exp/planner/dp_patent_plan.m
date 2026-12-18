function [traj, info] = dp_patent_plan(ego, Frisk)
%DP_PATENT_PLAN 中期报告第三章 DP 方法作为第三章对比基线。
%   与 MCTS 使用同一张规划域风险地图（公平比较），输出格式统一为 61×4 [X Y yaw v]，t = 0:0.05:3。
%   节点：沿参考线按期望车速 v_des 推进的 61 层，每层横向候选 {-3.5, 0, 3.5}；
%   代价：w_risk*风险 + w_lat*l^2 + w_change*1(切换)；Bellman 递推 + 回溯；
%   近场目标（trigger_time 处）触发五次多项式横向过渡（Lc_time），纵向速度参考为 v_des。
%   ego : [s d phi v x y]
global EXP
D = EXP.dp;
tq = (0:EXP.plan.dt:EXP.plan.T).';
N  = numel(tq);
L  = D.l_set(:).'; NL = numel(L);

s_nodes = ego(1) + EXP.v_des .* tq;
risk = zeros(N, NL);
for j = 1:NL
    [qx, qy] = ref_sd2xy(s_nodes, L(j) * ones(N,1));
    r = Frisk(qy, qx); r(~isfinite(r)) = 0;
    risk(:, j) = r;
end

cost = inf(N, NL); parent = zeros(N, NL);
[~, j0] = min(abs(L - ego(2)));
cost(1, j0) = 0;
for k = 2:N
    for j = 1:NL
        Jn = D.w_lat * L(j)^2 + D.w_risk * risk(k, j);
        for jp = 1:NL
            if abs(L(j) - L(jp)) > D.max_step, continue; end
            Jt = cost(k-1, jp) + Jn + D.w_change * (j ~= jp);
            if Jt < cost(k, j), cost(k, j) = Jt; parent(k, j) = jp; end
        end
    end
end
seq = zeros(N,1); [~, seq(N)] = min(cost(N,:));
for k = N:-1:2
    p = parent(k, seq(k)); if p == 0, p = seq(k); end
    seq(k-1) = p;
end
l_seq = L(seq);

% 近场触发式五次多项式
kt = min(N, round(D.trigger_time / EXP.plan.dt) + 1);
target = l_seq(kt);
dl = target - ego(2);
if abs(dl) < 0.3
    l_s = ego(2) * ones(N,1);
else
    r = min(tq ./ D.Lc_time, 1);
    l_s = ego(2) + dl .* (10*r.^3 - 15*r.^4 + 6*r.^5);
end
[X, Y] = ref_sd2xy(s_nodes, l_s);
X(1) = ego(5); Y(1) = ego(6);
yaw = unwrap(atan2(gradient(Y), gradient(X)));
yaw = movmean(yaw, 5);
traj = [X Y yaw EXP.v_des * ones(N,1)];

info = struct('root', zeros(0,3), 'seq', string(l_seq([2 11 21 31 41 51 61])), ...
              'first_action', 0, 'nodes', N*NL);
end
