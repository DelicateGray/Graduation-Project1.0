function m = compute_metrics(R)
%COMPUTE_METRICS 由联合仿真日志计算单次运行指标。
E = R.EXP;
m = struct('name', string(E.name), 'chapter', string(E.chapter), 'scenario', string(E.scenario_id), ...
           'method', string(E.method), 'run', E.run_id, 'mu', E.mu, ...
           'error', strlength(string(R.error)) > 0, 'error_message', string(R.error), ...
           'metrics_valid', false, 'success', false, 't_end', R.t_end, 'wall_s', R.wall);
if m.error, return; end

%% 自车（MPC 节点 0 = 实测初值，含执行器状态）
[x0, t] = exp_log_signal(R.sig, 'lg_xtraj', 11);
SV = exp_log_signal(R.sig, 'lg_surround_vehicle_info', 12, t);
status = exp_log_signal(R.sig, 'lg_status', 1);
if isempty(t) || isempty(SV) || isempty(status) || ~isfinite(R.t_end) || ...
        any(~isfinite(x0(:))) || any(~isfinite(SV(:))) || any(~isfinite(status))
    m.error = true;
    m.error_message = "缺少有效的自车、周车、求解状态或仿真终止时间日志";
    return
end
X = x0(:,1); Y = x0(:,2); yaw = x0(:,3); vx = x0(:,4); vy = x0(:,5); r = x0(:,6);
delta = x0(:,7) * 0.1;                       % Normalize_u = 0.1
vwx = vx .* cos(yaw) - vy .* sin(yaw);
dt = diff(t);
Le = E.dims.ego(1); We = E.dims.ego(2);

%% 周车间距、碰撞与 TTC
col_obb = false; dmin = inf; ttc_min = E.metrics.ttc_cap; thw_min = inf;
tet_mask = false(size(t));
for i = 1:size(E.dims.obs, 1)
    xyvh = SV(:,4*i-3:4*i);
    active = any(xyvh ~= 0, 2);
    if ~any(active), continue; end
    if E.scenario.param_driven && i <= numel(E.scenario.actors) && ...
            E.scenario.actors(i).v0 == 0 && E.scenario.actors(i).y0 < -10
        continue
    end
    xo = xyvh(:,1); yo = xyvh(:,2); ho = deg2rad(xyvh(:,4));
    Lo = E.dims.obs(i,1); Wo = E.dims.obs(i,2);
    vo = xyvh(:,3) .* cos(ho);
    dx = xo - X; dy = yo - Y;

    % 外接圆给出矩形距离的下界，先检查最可能产生最小间距的候选。
    if ~col_obb
        lower = hypot(dx, dy) - (hypot(Le, We) + hypot(Lo, Wo))/2;
        ids = find(active);
        [~, order] = sort(lower(ids));
        for k = ids(order).'
            if lower(k) > dmin, break; end
            [col_obb, dd] = obb_dist([X(k) Y(k) yaw(k) Le We], [xo(k) yo(k) ho(k) Lo Wo]);
            dmin = min(dmin, dd);
            if col_obb, break; end
        end
    end
    lat = active & abs(dy) < (We + Wo)/2 + 0.3 & dx > 0;
    gap = dx - (Le + Lo)/2;
    clos = vwx - vo;
    ttc = inf(size(t)); idx = lat & clos > 0.01;
    ttc(idx) = max(gap(idx), 0) ./ clos(idx);
    ttc_min = min(ttc_min, min(ttc));
    tet_mask = tet_mask | ttc < E.metrics.ttc_tet;
    thw = inf(size(t)); id2 = lat & gap > 0;
    thw(id2) = gap(id2) ./ max(vwx(id2), 0.1);
    thw_min = min(thw_min, min(thw));
end
ps = exp_log_signal(R.sig, 'lg_collision', 1);
col_ps = any(isfinite(ps) & ps ~= 0);
early = R.t_end < E.stop_time - 0.1;
m.collision = col_ps || col_obb || early;
m.collision_prescan = double(col_ps);
if isempty(ps), m.collision_prescan = nan; end
m.collision_obb = col_obb; m.stopped_early = early;
if ~isfinite(dmin), dmin = nan; end
if ~isfinite(thw_min), thw_min = nan; end
m.min_gap_m = dmin; m.min_ttc_s = ttc_min;
m.tet_s = sum(dt(tet_mask(1:end-1))); m.min_thw_s = thw_min;
half_lateral = (Le*abs(sin(yaw)) + We*abs(cos(yaw)))/2;
m.offroad = any(abs(Y) + half_lateral > E.road.half_w);
m.max_abs_y = max(abs(Y));

%% 控制域风险与 CBF 裕度
[rn, h, cbf] = exp_control_trace(R.sig, t, x0);
if any(isfinite(rn))
    m.h_min = min(h, [], 'omitnan'); m.h_neg_s = sum(dt(h(1:end-1) < 0));
    m.cbf_res_min = min(cbf, [], 'omitnan'); m.rnorm_max = max(rn, [], 'omitnan');
    pieces = dt .* (rn(1:end-1) + rn(2:end))/2;
    m.risk_exposure = sum(pieces, 'omitnan');
end

%% 规划域风险暴露（统一用原始风险，便于对比归一化消融）
if ~isscalar(t)
    stride = max(1, round(0.1/median(dt)));
    idx = unique([1:stride:numel(t), numel(t)]);
    horizon_points = min(E.pred.N, round(E.plan.T/E.pred.dt));
    P2 = exp_log_signal(R.sig, 'lg_targetvehicle_traj', 6*horizon_points, t(idx));
    if ~isempty(P2)
        pr = zeros(numel(idx),1);
        for k = 1:numel(idx)
            j = idx(k);
            Mk = reshape(P2(k,:), 6, []).';
            PX = [SV(j,1:4:12); Mk(:,1:2:end)]; PY = [SV(j,2:4:12); Mk(:,2:2:end)];
            pr(k) = planning_risk_eval(X(j), Y(j), PX, PY, E.prisk);
        end
        m.plan_risk_exposure = trapz(t(idx), pr);
    end
end

%% 效率、行为与舒适性
m.dx_m = X(end) - X(1); m.v_end_kmh = vx(end) * 3.6; m.v_mean_kmh = mean(vx) * 3.6;
k = find(X - X(1) >= E.metrics.goal_dx, 1);
if isempty(k), m.t_goal_s = nan; else, m.t_goal_s = t(k) - t(1); end
ln = round(Y / E.road.lane_w); chg = find(diff(ln) ~= 0);
if numel(chg) > 1, chg = chg([true; diff(t(chg)) > 0.5]); end
m.lane_changes = numel(chg);
m.delta_max_deg = max(abs(delta)) * 180/pi;
if ~isscalar(t)
    ax = movmean(gradient(vx, t) - vy .* r, 3);
    ay = movmean(gradient(vy, t) + vx .* r, 3);
    m.ax_max = max(abs(ax)); m.ay_max = max(abs(ay));
    m.jerk_rms = sqrt(sum((diff(ax) ./ dt).^2 .* dt)/sum(dt));
end

%% 计算与成功判据
c = exp_log_signal(R.sig, 'lg_cpu', 1) * 1e3;
c = sort(c(isfinite(c) & c >= 0));
if ~isempty(c)
    m.mpc_ms_mean = mean(c); m.mpc_ms_max = c(end);
    m.mpc_ms_p95 = c(ceil(0.95*numel(c)));
end
sqp = exp_log_signal(R.sig, 'lg_sqp', 1);
if ~isempty(sqp), m.sqp_mean = mean(sqp, 'omitnan'); end
m.infeasible_ratio = mean(status ~= 0);
kkt = exp_log_signal(R.sig, 'lg_kkt', 1);
if ~isempty(kkt), m.kkt_max = max(kkt, [], 'omitnan'); end
L = R.log;
if ~isempty(L) && isfield(L, 'plan_cpu') && ~isempty(L.plan_cpu)
    m.plan_ms_mean = mean(L.plan_cpu) * 1e3; m.plan_ms_max = max(L.plan_cpu) * 1e3;
    m.plan_risk_mean = mean(L.plan_risk);
    a1 = L.plan_act(:,1); m.plan_switches = sum(a1(2:end) ~= a1(1:end-1));
end
if ~isempty(L) && isfield(L, 'pred_cpu') && ~isempty(L.pred_cpu), m.pred_ms_mean = mean(L.pred_cpu) * 1e3; end
if ~isempty(L) && isfield(L, 'actor_trigger') && ~isempty(L.actor_trigger), m.cutin_t = L.actor_trigger(1); end
m.metrics_valid = true;
m.success = ~m.collision && ~m.offroad && m.infeasible_ratio < 0.05;
end

function [ov, d] = obb_dist(a, b)
% 矩形不重叠时，最小距离由一侧顶点到对边线段的距离给出。
Pa = corners(a); Pb = corners(b);
ov = sat(Pa, Pb);
if ov, d = 0; return; end
d = inf;
for i = 1:4
    for j = 1:4
        d = min(d, pseg(Pa(i,:), Pb(j,:), Pb(mod(j,4)+1,:)));
        d = min(d, pseg(Pb(i,:), Pa(j,:), Pa(mod(j,4)+1,:)));
    end
end
end

function P = corners(a)
c = cos(a(3)); s = sin(a(3)); l = a(4)/2; w = a(5)/2;
P = [l w; -l w; -l -w; l -w] * [c s; -s c] + a(1:2);
end

function ov = sat(A, B)
ov = true;
for P = {A, B}
    Q = P{1};
    for i = 1:4
        e = Q(mod(i,4)+1,:) - Q(i,:); n = [-e(2) e(1)];
        pa = A * n.'; pb = B * n.';
        if max(pa) < min(pb) || max(pb) < min(pa), ov = false; return; end
    end
end
end

function d = pseg(p, a, b)
ab = b - a;
tt = max(0, min(1, dot(p - a, ab) / max(dot(ab, ab), 1e-12)));
d = norm(p - (a + tt * ab));
end
