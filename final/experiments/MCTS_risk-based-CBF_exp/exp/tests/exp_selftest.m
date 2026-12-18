function ok = exp_selftest()
%EXP_SELFTEST 离线自检（不需要 Simulink / PreScan / CarSim / acados），本地智能体第一步运行。
%   检查：坐标转换、规划域风险带、MCTS/DP 规划、场景周车与 oracle 预测、预测时间对齐、
%   控制域参数、MPC 参考打包、控制器配置、指标计算。全部 PASS 后再动 Simulink 模型。
global Reference EXP EXP_RT EXP_LOG EXP_EGO %#ok<GVMIS>
np = 0; nf = 0;
Xr = 0:0.1:3000; Reference = [Xr; zeros(size(Xr)); zeros(size(Xr)); zeros(size(Xr))];
E = exp_default_config(); E.log_dir = tempdir; E.scenario.ego_x0 = 100; E.scenario.ego_v0 = 60/3.6;
exp_setup(E);

%% T1 参考线坐标转换
[s, d] = ref_xy2sd([100.03; 200], [1.2; -3.5]);
chk('T1 xy2sd', abs(s(1)-100) < 0.11 && abs(d(1)-1.2) < 1e-6 && abs(d(2)+3.5) < 1e-6);
[x, y] = ref_sd2xy(150, -3.5);
chk('T1 sd2xy', abs(x-150) < 0.11 && abs(y+3.5) < 1e-9);

%% T2 规划域风险带
tq = (0:61)' * 0.05;
PX = 100 + 16*tq; PY = zeros(62,1); S = 16*61*0.05;
r0 = planning_risk_eval(100, 0, PX, PY, E.prisk);
chk('T2 起点幅值 = a_base + qS^2', abs(r0 - (E.prisk.a_base + E.prisk.q*S^2)) < 1e-6);
r1 = planning_risk_eval(100, 3.5, PX, PY, E.prisk);
chk('T2 横向衰减', r1 < 0.05 * r0);
rs = planning_risk_eval(100.5, 0, 100*ones(62,1), zeros(62,1), E.prisk);
chk('T2 静止车风险为正', rs > 0.5 * E.prisk.a_base);
[~, ~, M, F] = planning_risk_map_patent(100, PX, PY);
r_in = planning_risk_eval(120, 0, PX, PY, E.prisk);
chk('T2 网格尺寸 60x150 且插值一致', isequal(size(M), [60 150]) && abs(F(0, 120) - r_in) < 0.15*r_in);

%% T3 MCTS：中车道前方 30 m 慢车（8 m/s），两侧车道空
clear_lane_globals();
vi = make_input([100 0 0 16.67 0 0], [130 0 8; -300 -15 0; -300 -15 0]);
EXP_RT.pred_calls = 1; EXP_RT.P2_time = 0;
tc = tic; out = long_horizon_planner(vi); tm = toc(tc);
tr = reshape(out, 61, 4);
lead = 130 + 8*(0:60)'*0.05;
gapmin = min(hypot(tr(:,1) - lead, tr(:,2)));
fprintf('   MCTS 用时 %.0f ms，动作序列 %s，末端 Y=%.2f v=%.2f，与慢车最小中心距 %.1f m\n', ...
    1e3*tm, strjoin(EXP_LOG.plan_act(end,:), ' '), tr(end,2), tr(end,4), gapmin);
chk('T3 MCTS 输出 61x4 有限', all(isfinite(tr(:))) && size(tr,1) == 61);
chk('T3 MCTS 首点 = 当前状态', abs(tr(1,1)-100) < 1e-6 && abs(tr(1,2)) < 1e-6);
chk('T3 MCTS 避开慢车（换道或减速）', gapmin > 4 || abs(tr(end,2)) > 2.5);
chk('T3 MCTS 单次 < 1.5 s', tm < 1.5);

%% T4 DP
EXP.planner = 'dp'; clear_lane_globals();
out = long_horizon_planner(vi); tr = reshape(out, 61, 4);
chk('T4 DP 输出有限', all(isfinite(tr(:))));
EXP.planner = 'lane'; out = long_horizon_planner(vi); tr = reshape(out, 61, 4);
chk('T4 lane 参考', all(abs(tr(:,2)) < 1e-9) && abs(tr(end,1) - (100 + 3*E.v_des)) < 1e-6);
EXP.planner = 'mcts';

%% T5 场景周车 + oracle 预测 + 25 ms 时间对齐（CI-7：20 m、逼近 20 km/h、vlat 0.5）
E2 = E; E2.prediction = 'oracle'; E2.planner = 'lane';
E2.scenario = exp_scenario_lib('CI', struct('d0',20,'dv',20,'vlat',0.5), 1);
E2.scenario.ego_x0 = 100; E2.scenario.ego_v0 = 60/3.6;
exp_setup(E2);
Ts = 0.025; vEgo = 60/3.6; hist = zeros(0,3); P1keep = []; P2keep = [];
for k = 0:400
    t = k*Ts; EXP_EGO = [t, 100 + vEgo*t, 0, 0, vEgo, 0, 0];
    cur = zeros(12,1);
    for i = 1:3
        st = scenario_actor_advance(i, t);
        cur(4*i-3:4*i) = [st.x; st.y; st.v; 0];
    end
    hist(end+1,:) = [t cur(1) cur(2)]; %#ok<AGROW>
    o = prediction_provider(cur);
    if k == 0, chk('T5 输出维度 672', numel(o) == 672); end
    if abs(t - 5.0) < 1e-9, P1keep = o(1:306); P2keep = o(307:end); t5 = t; end
    if abs(t - 5.025) < 1e-9, P1odd = o(1:306); end
end
ttrig = EXP_LOG.actor_trigger(1);
fprintf('   切入触发时刻 %.3f s（gap 触发，名义约 4 s）\n', ttrig);
chk('T5 切入被触发', isfinite(ttrig) && ttrig > 2 && ttrig < 6);
gap_at = interp1(hist(:,1), hist(:,2), ttrig) - (100 + vEgo*ttrig);
chk('T5 触发时纵向中心距 ≈ 20 m', abs(gap_at - 20) < 0.3);
P2m = reshape(P2keep, 6, 61).';
fut = interp1(hist(:,1), hist(:,2:3), t5 + 0.05*(1:61)');
chk('T5 触发后 oracle 预测 = 真实未来（x）', max(abs(P2m(:,1) - fut(:,1))) < 1e-3);
chk('T5 触发后 oracle 预测 = 真实未来（y）', max(abs(P2m(:,2) - fut(:,2))) < 1e-3);
P1m = reshape(P1keep, 6, 51).';
chk('T5 P1 节点 0 = 当前位置', abs(P1m(1,1) - interp1(hist(:,1), hist(:,2), t5)) < 1e-6);
P1o = reshape(P1odd, 6, 51).';
fut2 = interp1(hist(:,1), hist(:,2), 5.025 + 0.025*(0:50)', 'linear', 'extrap');
chk('T5 奇数步（缓存预测）时间对齐', max(abs(P1o(1:40,1) - fut2(1:40))) < 1e-3);

%% T6 控制域参数
EXP.ctl.w_scale = 1;
p = compute_ctl_risk_params(P1keep);
chk('T6 维度 816', numel(p) == 816);
P = reshape(p, 16, 51).';
chk('T6 停放车（静止）幅值 = a_base', all(abs(P(:,5) - (100-300)) < 1e-6) && all(abs(P(:,7) - E.ctl.a_base) < 1e-9));
chk('T6 幅值随节点递减至 a_base', P(1,3) > P(end,3) && abs(P(end,3) - E.ctl.a_base) < 1e-9);
chk('T6 配置项', all(P(:,14) == E.ctl.gamma_cbf) && all(P(:,15) == E.ctl.r_thr));

%% T7 MPC 参考打包
EXP.planner = 'mcts';
trj = [100 + 16*(0:60)'*0.05, zeros(61,1), zeros(61,1), 16*ones(61,1)];
inp = [trj(:); [100;0;0;16;0;0;zeros(11,1)]; zeros(17*49,1); zeros(11,1); 0.275];
pk = mpc_reference_patent(inp);
chk('T7 维度 861', numel(pk) == 861);
st = reshape(pk(1:850), 17, 50);
chk('T7 相位对齐（t=0.275 → 计划内 0.275 s）', abs(st(1,1) - (100 + 16*0.275)) < 1e-6 && abs(st(1,2) - (100 + 16*0.3)) < 1e-6);

%% T8 控制器配置
for mm = {'full','tracking','ellipse','risk_cost_only','cbf_only','full_ellipse'}
    [lb, ub, w] = exp_apply_controller_mode(mm{1});
    ok8 = numel(lb) == 6 && numel(ub) == 6 && all(lb <= ub) && (w == 0 || w == 1);
    chk(['T8 ' mm{1}], ok8);
end

%% T9 指标计算（合成日志）
tt = (0:0.025:10)'; n = numel(tt);
xt = zeros(n, 561); xt(:,1) = 100 + 16*tt; xt(:,4) = 16;
R = struct('EXP', E2, 'error', '', 't_end', E2.stop_time, 'wall', 1, 'log', EXP_LOG);
R.EXP.stop_time = 10;
R.sig.lg_xtraj = struct('t', tt, 'v', xt);
svv = zeros(n,12); svv(:,1) = 150 + 12*tt; svv(:,2) = 0; svv(:,3) = 12; svv(:,5) = -200; svv(:,6) = -15; svv(:,9) = -200; svv(:,10) = -15;
R.sig.lg_surround_vehicle_info = struct('t', tt, 'v', svv);
R.sig.lg_cpu = struct('t', tt, 'v', 2e-3*ones(n,1));
R.sig.lg_status = struct('t', tt, 'v', zeros(n,1));
m = compute_metrics(R);
g_exp = 10 - (4.69+5.27)/2; ttc_exp = g_exp/4;
fprintf('   合成：min_gap=%.3f m（应为 %.3f），min_ttc=%.3f s（应为 %.3f）\n', m.min_gap_m, g_exp, m.min_ttc_s, ttc_exp);
chk('T9 最小间距', abs(m.min_gap_m - g_exp) < 0.02);
chk('T9 最小 TTC', abs(m.min_ttc_s - ttc_exp) < 0.05);
chk('T9 无碰撞', ~m.collision);

fprintf('\n==== 自检结果：%d PASS / %d FAIL ====\n', np, nf);
ok = nf == 0;

    function chk(nm, c)
        if c, np = np + 1; fprintf('[PASS] %s\n', nm);
        else, nf = nf + 1; fprintf(2, '[FAIL] %s\n', nm); end
    end
end

function vi = make_input(ego, sv)
% sv: 3×3 [x y v]（直线匀速），生成 long_horizon_planner 的 384 维输入
Np = 61; tau = 0.05*(1:Np)';
P2 = zeros(Np, 6);
for i = 1:3
    P2(:, 2*i-1) = sv(i,1) + sv(i,3)*tau; P2(:, 2*i) = sv(i,2);
end
svs = [sv(:,1:3) zeros(3,1)].';
vi = [ego(:); svs(:); reshape(P2.', [], 1)];
end

function clear_lane_globals()
global last_lane_id lane_is_changed lane_change_reach_1s semantic_control_seq %#ok<GVMIS>
last_lane_id = []; lane_is_changed = 0; lane_change_reach_1s = 0; semantic_control_seq = [];
end
