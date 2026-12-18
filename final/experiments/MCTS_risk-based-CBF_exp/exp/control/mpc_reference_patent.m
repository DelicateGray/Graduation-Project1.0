function packed = mpc_reference_patent(input)
%MPC_REFERENCE_PATENT 把长时域参考写入 acados 参考端口（替换 mcts_mpc_reference）。
%   输入：[规划输出 244（61×4，t=0:0.05:3）; y0_ref 17; y_ref 17×49; ye_ref 11; 仿真时钟 1]
%   输出：861 = [stage 0..49 的 17 维参考; 终端 11 维]
%   以每个控制节点的绝对时刻在长时域参考上线性插值（专利：时间网格对齐）；
%   EXP.planner = 'lane' 时由当前自车位置生成车道保持参考（第四章，隔离上层影响）。
global EXP EXP_EGO
Nm = EXP.mpc.N; Ts = EXP.mpc.Ts; Np = EXP.plan.N;
sw = 17; tw = 11;
in = input(:);
nT = Np * 4;
traj = reshape(in(1:nT), Np, 4);
traj(:,3) = unwrap(traj(:,3));
stage = reshape(in(nT+1:nT + sw*Nm), sw, Nm);
term  = in(nT + sw*Nm + 1 : nT + sw*Nm + tw);
t     = in(nT + sw*Nm + tw + 1);
x0    = stage(1:6, 1);                          % y0_ref 前 6 维为当前自车状态
EXP_EGO = [t, x0(:).'];                         % 供场景触发使用

tk = (0:Nm).' * Ts;
if strcmpi(EXP.planner, 'lane')
    ref = [x0(1) + EXP.v_des .* tk, EXP.ref_lane_y * ones(Nm+1,1), zeros(Nm+1,1), EXP.v_des * ones(Nm+1,1)];
else
    t_plan = floor(t / EXP.plan.period + 1e-9) * EXP.plan.period;
    tp = (0:Np-1).' * EXP.plan.dt;
    ref = interp1(tp, traj, (t - t_plan) + tk, 'linear', 'extrap');
end
stage(1:4, :) = ref(1:Nm, :).';
term(1:4) = ref(end, :).';
packed = [stage(:); term];
end
