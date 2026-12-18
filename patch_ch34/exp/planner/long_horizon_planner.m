function out = long_horizon_planner(vehicle_info)
%LONG_HORIZON_PLANNER 长时域规划统一入口（替换 Behavior Planner 中的 behavior_planner）。
%   输入（384×1，与原 behavior_planner 相同）：
%     1:6    自车 [x y yaw vx vy r]
%     7:18   周车 [x y vx heading_deg] × 3（PreScan，航向为度）
%     19:384 规划域预测 P2：61 节点 × [x1 y1 x2 y2 x3 y3]，节点 j 对应 t_pred + 0.05 j
%   输出（244×1）：61×4 [X Y yaw v] 按列展开，t = 0:0.05:3（相对本次规划时刻）
%   EXP.planner = 'mcts' | 'dp' | 'lane'
global EXP EXP_RT EXP_LOG
global last_lane_id lane_is_changed lane_change_reach_1s semantic_control_seq
tc = tic;
vi = vehicle_info(:);
nv = 3; Np = EXP.pred.N;
ego_w = vi(1:6);
svs = reshape(vi(7:18), 4, nv).';
P2  = reshape(vi(19:18 + 2*nv*Np), 2*nv, Np).';     % Np × 6
PX = P2(:, 1:2:end); PY = P2(:, 2:2:end);
active = (any(svs ~= 0, 2) | any(PX ~= 0 | PY ~= 0, 1).').';

% 自车 Frenet
[es, ed] = ref_xy2sd(ego_w(1), ego_w(2));
ego = [es, ed, ego_w(3), ego_w(4), ego_w(1), ego_w(2)];
lane = max(-1, min(1, round(ed / EXP.road.lane_w)));

% 换道冷却（沿用原 behavior_planner 逻辑）
if isempty(last_lane_id)
    last_act = 0; lane_is_changed = 0; lane_change_reach_1s = 0;
elseif last_lane_id == lane
    if isempty(semantic_control_seq), last_act = 0; else, last_act = semantic_control_seq; end
    if lane_is_changed == 1
        lane_change_reach_1s = lane_change_reach_1s + 1;
        if lane_change_reach_1s >= EXP.mcts.lc_cooldown
            lane_is_changed = 0; lane_change_reach_1s = 0;
        end
    end
else
    last_act = 2;              % "CK"
    lane_is_changed = 1; lane_change_reach_1s = 0;
end
last_lane_id = lane;

% 将预测重采样到当前规划时刻与 3 s 窗口，P2 多出的 1 点用于缓存预测的插值。
cur = svs(:, 1:2).';
tau = (0:EXP.plan.dt:EXP.plan.T).';
now = max(0, (EXP_RT.pred_calls - 1) * EXP.mpc.Ts);
if isfield(EXP_RT, 'pred_time') && isfinite(EXP_RT.pred_time)
    now = EXP_RT.pred_time;
end
t_off = 0;
if isfinite(EXP_RT.P2_time)
    t_off = max(0, now - EXP_RT.P2_time);
end
anchor = cur;
if t_off > 0
    anchor = EXP_RT.P2_cur.';
end
tg = [0; EXP.pred.dt * (1:Np).'];
OSx = zeros(numel(tau), nv); OSy = OSx;
for i = 1:nv
    if active(i)
        OSx(:,i) = interp1(tg, [anchor(1,i); PX(:,i)], tau + t_off, 'linear', 'extrap');
        OSy(:,i) = interp1(tg, [anchor(2,i); PY(:,i)], tau + t_off, 'linear', 'extrap');
        OSx(1,i) = cur(1,i); OSy(1,i) = cur(2,i);
    end
end
[~, ~, ~, F] = planning_risk_map_patent(ego_w(1), OSx, OSy);

switch lower(EXP.planner)
    case 'mcts'
        [OS, OD] = ref_xy2sd(OSx, OSy);
        ctx = struct('root_lane', lane, 'last_action', last_act, 'lane_locked', lane_is_changed == 1);
        [traj, info] = mcts_patent_plan(ego, OS, OD, active, F, ctx);
        semantic_control_seq = info.first_action;
    case 'dp'
        [traj, info] = dp_patent_plan(ego, F);
        semantic_control_seq = 0;
    case 'lane'
        X = ego_w(1) + EXP.v_des .* tau;
        traj = [X, EXP.ref_lane_y * ones(size(tau)), zeros(size(tau)), EXP.v_des * ones(size(tau))];
        info = struct('root', zeros(0,3), 'seq', strings(1,6), 'first_action', 0, 'nodes', 0);
    otherwise
        error('long_horizon_planner:mode', '未知规划器 %s', EXP.planner);
end
out = reshape(traj, [], 1);

% 日志
r_ref = F(traj(:,2), traj(:,1)); r_ref(~isfinite(r_ref)) = 0;
k = numel(EXP_LOG.plan_t) + 1;
EXP_LOG.plan_t(k,1)   = now;
EXP_LOG.plan_cpu(k,1) = toc(tc);
sq = strings(1,6); sq(1:min(6,numel(info.seq))) = info.seq(1:min(6,numel(info.seq)));
EXP_LOG.plan_act(k,:) = sq;
EXP_LOG.plan_traj(:,k) = out;
EXP_LOG.plan_root{k,1} = info.root;
EXP_LOG.plan_risk(k,1) = sum(r_ref);
EXP_LOG.plan_nodes(k,1) = info.nodes;
end
