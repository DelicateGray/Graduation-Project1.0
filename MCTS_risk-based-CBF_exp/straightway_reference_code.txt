function [X_ref, Y_ref, psi_ref, Vx_ref] = straightway_reference_casadi(x0, Vx_r)
% =========================================================================
% 参考轨迹生成（CasADi CBF-MPC solve 格式）
%
% 输入:
%   x0   — 自车状态 [11]: [X,Y,phi,vx,vy,omega,delta,T_fl,T_fr,T_rl,T_rr]
%   Vx_r — 参考纵向速度
%
% 输出 (各 [50×1]):
%   X_ref, Y_ref, psi_ref, Vx_ref(50)
%   拼接后为 [200×1]，对应 solve 输入 u_in 的第 12-211 维
% =========================================================================

global Reference Predictive_Horizon pind
Ts = 0.05;

global_reference_X     = Reference(1, :);
global_reference_Y     = Reference(2, :);
global_reference_head  = Reference(3, :);
global_reference_kappa = Reference(4, :);

vehicle_state = x0(1:2);
refInt = [global_reference_X; global_reference_Y];

[matchpoint, matchpoint_ind] = calculatematchpoint(vehicle_state, refInt, pind);
pind = matchpoint_ind;

X_ref   = zeros(Predictive_Horizon, 1);
Y_ref   = zeros(Predictive_Horizon, 1);
psi_ref = zeros(Predictive_Horizon, 1);

dind = 0;
for i = 1:Predictive_Horizon
    dind = dind + round(Vx_r * Ts / 0.1);
    ref_ind = matchpoint_ind + dind;

    X_ref(i)   = global_reference_X(ref_ind);
    Y_ref(i)   = global_reference_Y(ref_ind);
    psi_ref(i) = global_reference_head(ref_ind);
end

Vx_ref = Vx_r * ones(Predictive_Horizon, 1);

end
