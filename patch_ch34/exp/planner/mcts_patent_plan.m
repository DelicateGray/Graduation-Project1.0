function [traj, info] = mcts_patent_plan(ego, OS, OD, active, Frisk, ctx)
%MCTS_PATENT_PLAN 专利式长时域安全轨迹规划：语义动作前向推演 + MCTS + 贝塞尔参考整形。
%   ego    : [s d phi v x y]   自车 Frenet 状态（phi 为世界航向）+ 世界位置
%   OS, OD : (H*M+1)×nv 周车在各子步时刻 tau=0:dt:T 的 Frenet 位置（第 1 行 tau=0）
%   active : 1×nv 逻辑量
%   Frisk  : griddedInterpolant，Frisk(y,x) 为规划域风险代价地图
%   ctx    : root_lane (-1/0/1), last_action (0..9，0 表示无历史), lane_locked (逻辑)
%   traj   : 61×4 [X Y yaw v]，t = 0:0.05:3
%   info   : 根节点统计、所选动作序列等
%
%   与原 @POMDP 实现的主要差别（均对应专利描述）：
%   - 每条搜索边 0.5 s 分 10 个子步积分，语义动作保持、连续控制随状态更新；
%   - 每个子步查询风险地图与时间对齐的碰撞检查（原实现只在边末端查一次）；
%   - 扩展时每次只扩展一个未访问合法动作，模拟默认延续当前语义动作，失效时随机替代；
%   - 回传使用各节点自身深度的折扣回报 G_d = R_d + gamma*G_{d+1}，V 为增量均值；
%   - 根节点选平均回报最高者，同值取访问次数多者。
global EXP
C   = EXP.mcts;
H   = round(EXP.plan.T / EXP.plan.stage_T);     % 6
M   = EXP.plan.substeps;                         % 10
dt  = EXP.plan.stage_T / M;                      % 0.05
LW  = EXP.road.lane_w;
lf  = EXP.veh.lf; lr = EXP.veh.lr; Lw = lf + lr;
ACT = ["AK","CK","DK","AL","CL","DL","AR","CR","DR"];
LAT = [0 0 0 1 1 1 -1 -1 -1];
LON = [1 0 -1 1 0 -1 1 0 -1];
nA  = 9;
nv  = size(OS, 2);
road_lim = EXP.road.half_w - EXP.dims.ego(2)/2;

%% 合法动作（相对根节点车道，与原代码一致）
legal = true(1, nA);
if ctx.root_lane >= 1,  legal(LAT == 1)  = false; end
if ctx.root_lane <= -1, legal(LAT == -1) = false; end
if ctx.lane_locked,     legal(LAT ~= 0)  = false; end
legal_idx = find(legal);

%% 节点存储（每次迭代至多新增 1 个节点）
maxN = C.iterations + 2;
P_par  = zeros(maxN,1);  P_dep = zeros(maxN,1); P_act = zeros(maxN,1);
P_st   = zeros(maxN,4);  P_R   = zeros(maxN,1); P_N   = zeros(maxN,1);
P_V    = zeros(maxN,1);  P_ch  = zeros(maxN,nA); P_term = false(maxN,1);
P_st(1,:) = ego(1:4); P_act(1) = ctx.last_action; nn = 1;

%% 搜索
for it = 1:C.iterations
    node = 1; path = 1;
    while ~P_term(node) && P_dep(node) < H
        unexp = legal_idx(P_ch(node, legal_idx) == 0);
        if ~isempty(unexp)
            a = unexp(randi(numel(unexp)));        % 未访问合法动作优先扩展
            [R, st, ~, term] = edge(P_st(node,:), a, P_act(node), P_dep(node) + 1);
            nn = nn + 1;
            P_par(nn) = node; P_dep(nn) = P_dep(node) + 1; P_act(nn) = a;
            P_st(nn,:) = st; P_R(nn) = R; P_term(nn) = term;
            P_ch(node, a) = nn;
            node = nn; path(end+1) = nn; %#ok<AGROW>
            break
        end
        kids = P_ch(node, legal_idx);
        ucb = P_V(kids) ./ C.uct_scale + C.c_uct .* sqrt(log(max(P_N(node),1)) ./ max(P_N(kids),1));
        [~, j] = max(ucb);
        node = kids(j); path(end+1) = node; %#ok<AGROW>
    end
    % 模拟（rollout）
    G = 0;
    if ~P_term(node) && P_dep(node) < H
        G = rollout(P_st(node,:), P_act(node), P_dep(node));
    end
    % 回传
    for p = numel(path):-1:2
        c = path(p);
        G = P_R(c) + C.gamma * G;
        P_N(c) = P_N(c) + 1;
        P_V(c) = P_V(c) + (G - P_V(c)) / P_N(c);
    end
    P_N(1) = P_N(1) + 1;
end

%% 策略选择与粗轨迹提取
stage_st = zeros(H, 4); seq = zeros(1, H);
node = 1; st = ego(1:4); prev = ctx.last_action;
for dpt = 1:H
    kids = [];
    if node > 0
        kids = P_ch(node, legal_idx); kids = kids(kids > 0); kids = kids(P_N(kids) > 0);
    end
    if isempty(kids)
        % 有限搜索未覆盖的分支：用同一回报函数贪心补全
        best = -inf;
        for a = legal_idx
            [R, s2, ~, ~] = edge(st, a, prev, dpt);
            if R > best, best = R; ba = a; bs = s2; end
        end
        a = ba; st = bs; node = 0;
    else
        V = P_V(kids); Nk = P_N(kids);
        cand = find(V >= max(V) - 1e-9);
        [~, j] = max(Nk(cand));
        node = kids(cand(j)); a = P_act(node); st = P_st(node,:);
    end
    stage_st(dpt,:) = st; seq(dpt) = a; prev = a;
end

%% 参考整形（专利：当前状态 + 6 个粗轨迹状态为 7 个控制点）
[xw, yw] = ref_sd2xy(stage_st(:,1), stage_st(:,2));
CP = [ego(5) ego(6) ego(3) ego(4); xw yw stage_st(:,3) stage_st(:,4)];
CP(:,3) = unwrap(CP(:,3));
tq = (0:EXP.plan.dt:EXP.plan.T).';            % 61 节点
switch lower(C.shaping)
    case 'bezier'
        rho = tq ./ EXP.plan.T; n = 6;
        traj = zeros(numel(rho), 4);
        for ib = 0:n
            traj = traj + nchoosek(n, ib) .* (1 - rho).^(n - ib) .* rho.^ib .* CP(ib+1,:);
        end
    otherwise   % 'linear'：去参考整形消融
        tc = (0:H).' .* EXP.plan.stage_T;
        traj = interp1(tc, CP, tq, 'linear');
end

%% 输出统计
info = struct();
rk = P_ch(1, legal_idx); rk = rk(rk > 0);
info.root = [P_act(rk) P_N(rk) P_V(rk)];
info.seq  = ACT(seq);
info.first_action = seq(1);
info.nodes = nn;

%% ===================== 局部函数 =====================
    function [R, x, smp, term] = edge(x, a, parent_act, depth)
        % 一条搜索边：10 子步积分，返回阶段奖励 R（专利式(13)(14)）
        d_tgt = (ctx.root_lane + LAT(a)) * LW;
        v_cmd = min(max(x(4) + LON(a) * C.dv_cmd, 0), C.v_max);
        smp = zeros(M, 4); col = false; out = false; mlast = M;
        for m = 1:M
            [~, ~, fr, kp] = ref_sd2xy(x(1), x(2));
            dd  = d_tgt - x(2);
            dsp = sqrt(max(C.preview^2 - dd^2, 1));
            alp = atan2(dd, dsp) - (x(3) - fr);
            dlt = atan2(2 * Lw * sin(alp), C.preview);
            dlt = min(max(dlt, -C.delta_max), C.delta_max);
            acc = min(max(C.kp * (v_cmd - x(4)), C.a_lim(1)), C.a_lim(2));
            bet = atan(lr / Lw * tan(dlt));
            v   = max(x(4) + acc * dt, 0);
            al  = x(3) - fr;
            sd  = v * cos(al + bet) / (1 - kp * x(2));
            ddt = v * sin(al + bet);
            pd  = v / lr * sin(bet);
            x = [x(1) + sd*dt, x(2) + ddt*dt, x(3) + pd*dt, v];
            smp(m,:) = x;
            g = (depth - 1) * M + m + 1;
            for i = 1:nv
                if active(i)
                    if ((x(1) - OS(g,i)) / C.col_s)^2 + ((x(2) - OD(g,i)) / C.col_d)^2 < 1
                        col = true;
                    end
                end
            end
            if abs(x(2)) > road_lim, out = true; end
            if col || out, mlast = m; break; end
        end
        term = col || out;
        % 风险回报：本阶段采样点（首阶段含起点）
        Rs = 0;
        if C.use_risk
            pts = smp(1:mlast, 1:2);
            if depth == 1, pts = [ego(1:2); pts]; end
            [qx, qy] = ref_sd2xy(pts(:,1), pts(:,2));
            r = Frisk(qy, qx); r(~isfinite(r)) = 0;
            Rs = -C.w_risk * sum(r);
        end
        Rc = C.collision * term;
        Re = -C.w_speed * (x(4) - EXP.v_des)^2;
        Rf = 0;
        if C.use_comfort && parent_act > 0 && parent_act ~= a
            chLat = LAT(parent_act) ~= LAT(a); chLon = LON(parent_act) ~= LON(a);
            if chLat && chLon, Rf = C.comfort(1);
            elseif chLon,      Rf = C.comfort(2);
            elseif chLat,      Rf = C.comfort(3);
            end
        end
        R = Rs + Rc + Re + Rf;
    end

    function G = rollout(x, a, depth)
        % 模拟：默认延续当前语义动作，失效时从合法动作中随机替代；碰撞/越界终止
        G = 0; disc = 1; prv = a;
        for dd2 = depth+1:H
            if a == 0 || ~legal(a)
                a = legal_idx(randi(numel(legal_idx)));
            end
            [R, x, ~, term] = edge(x, a, prv, dd2);
            G = G + disc * R; disc = disc * C.gamma;
            if term, break; end
            prv = a;
        end
    end
end
