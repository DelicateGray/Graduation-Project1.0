function u_out = cbf_mpc_solve(u_in)
%#codegen
% =========================================================================
% CasADi CBF-MPC 逐步求解（Simulink MATLAB Function 块调用）
%
% 输入 u_in [517]:
%   host_state(11): [X,Y,phi,vx,vy,omega,delta,T_fl,T_fr,T_rl,T_rr]
%   X_ref(50), Y_ref(50), psi_ref(50), Vx_ref(50)    ← 参考轨迹
%   p_traj(306)                                        ← 周车轨迹
%
% 输出 u_out [567]:
%   [delta, delta, T_fl, T_fr, T_rl, T_rr,    ← 6 维控制
%    ISV(11), SV_flat(550)]                   ← 51×11 状态轨迹
% =========================================================================

global solver IDV;
Np = 50;  Nc = 50;
nx = 11;  nu = 5;  N_steps = 51;  N_obs = 3;

%% ---- 检查输入是否含 NaN ----
if any(isnan(u_in))
    error('cbf_mpc_solve error: u_in contains NaN! Element indices: %s', mat2str(find(isnan(u_in))));
end

%% ---- 解析输入 ----
ISV = u_in(1:11);                           % 自车 11 维状态

X_ref  = u_in(12     : 61);
Y_ref  = u_in(62     : 111);
psi_ref = u_in(112   : 161);
Vx_ref = u_in(162    : 211);

p_traj = u_in(212 : 517);                   % 306 维周车轨迹

%% ---- 内部计算 612 维 EDRF 参数 ----
p_edrf = expand_to_edrf(p_traj);

%% ---- 初始控制 ----
ICV = zeros(1, nu);
if ~isempty(IDV) && size(IDV,2) >= nu
    ICV = IDV(1, 1:nu);
end

%% ---- 参数向量 PV ----
PV = [ISV(:)', ICV, p_edrf(:)', X_ref(:)', Y_ref(:)', psi_ref(:)', Vx_ref(:)'];

%% ---- 边界 ----
% 控制: delta_dot, Tdot_fl, Tdot_fr, Tdot_rl, Tdot_rr
lbu = [-7, -5, -5, -5, -5];
ubu = [ 7,  5,  5,  5,  5];

% 状态 (与 acados 一致)
lbx = [-inf, -6, -inf, -inf, -inf, -inf,  -7, -3.05, -3.05, -3.05, -3.05];
ubx = [ inf,  6,  inf,  inf,  inf,  inf,   7,  3.05,  3.05,  3.05,  3.05];

eq_lbux = [repmat(lbu, 1, Nc), repmat(lbx, 1, Np)];
eq_ubux = [repmat(ubu, 1, Nc), repmat(ubx, 1, Np)];

% 等式: 动力学 = 0
eq_lbg = zeros(1, Np * nx);
% 不等式: alphaf ∈ [-inf,0.12], alphar ∈ [-inf,0.12], cbf ≥ 0
ieq_lbg = [-inf*ones(1,Np*2), zeros(1,Np)];
ieq_ubg = [0.12*ones(1,Np*2), inf*ones(1,Np)];

%% ---- 热启动 ----
if isempty(IDV) || size(IDV,2) < Nc*nu + Np*nx
    IDV = [zeros(1, Nc*nu), repmat(ISV(:)', 1, Np)];
end

%% ---- 求解 ----
res = solver('x0',  IDV,   'p',   PV, ...
             'lbg', [eq_lbg, ieq_lbg], ...
             'ubg', [eq_lbg, ieq_ubg], ...
             'lbx', eq_lbux, 'ubx', eq_ubux);

u_opt = full(res.x);
IDV   = u_opt';

%% ---- 提取控制输出 (6 维) ----
% 第一个优化状态中的绝对转向角和力矩
idx_sv1 = Nc * nu;                          % 跳过控制段，到状态段起点
delta_state = u_opt(idx_sv1 + 7);           % SV(1, 7), normalized steering state
T_fl_state  = u_opt(idx_sv1 + 8);
T_fr_state  = u_opt(idx_sv1 + 9);
T_rl_state  = u_opt(idx_sv1 + 10);
T_rr_state  = u_opt(idx_sv1 + 11);

% Match the original acados controller output sent to CarSim:
%   steering state * Normalize_u * 180/pi, torque state * Normalize_T.
delta_out = delta_state * 0.1 * 180 / pi;
T_fl_out  = T_fl_state * 100;
T_fr_out  = T_fr_state * 100;
T_rl_out  = T_rl_state * 100;
T_rr_out  = T_rr_state * 100;

u_ctrl = [delta_out, delta_out, T_fl_out, T_fr_out, T_rl_out, T_rr_out];

%% ---- 提取状态轨迹 (51×11 = 561) ----
% ISV + SV(1:50,:) → 51 个状态点
SV_flat = zeros(1, Np * nx);
for k = 1:Np
    idx_k = Nc*nu + (k-1)*nx;
    for j = 1:nx
        SV_flat((k-1)*nx + j) = u_opt(idx_k + j);
    end
end

u_out = [u_ctrl, ISV(:)', SV_flat];         % [6 + 11 + 550] = [567]

end

%% =====================================================================
function p_edrf = expand_to_edrf(p_traj)
% 内部: 306 维轨迹坐标 → 612 维 EDRF 参数
% p_traj: [stage0(6), stage1(6), ..., stage50(6)]
% p_edrf: [stage0(12), stage1(12), ..., stage50(12)]
%   每 stage: [x₁,y₁,a₁,σ₁, x₂,y₂,a₂,σ₂, x₃,y₃,a₃,σ₃]
% =====================================================================
N_obs2 = 3;  N_steps2 = 51;  np_stage = 12;
q = 0.0005;  b = 0.05;  k_c = 1.0;  c = 0.5;

p_edrf = zeros(np_stage * N_steps2, 1);

for i = 1:N_obs2
    Xo = zeros(1, N_steps2);  Yo = zeros(1, N_steps2);
    for t = 1:N_steps2
        idx_t = (t-1)*6 + (i-1)*2;
        Xo(t) = p_traj(idx_t + 1);
        Yo(t) = p_traj(idx_t + 2);
    end

    is_zero = true;
    for t = 1:N_steps2
        if (Xo(t) ~= 0.0) || (Yo(t) ~= 0.0), is_zero = false; break; end
    end
    if is_zero, continue; end

    s_total = 0.0;
    for t = 2:N_steps2
        dx = Xo(t)-Xo(t-1);  dy = Yo(t)-Yo(t-1);
        s_total = s_total + sqrt(dx*dx + dy*dy);
    end
    if s_total < 1e-6, continue; end

    s_k = 0.0;
    for k = 1:N_steps2
        if k > 1
            dx = Xo(k)-Xo(k-1);  dy = Yo(k)-Yo(k-1);
            s_k = s_k + sqrt(dx*dx + dy*dy);
        end
        diff_s = s_k - s_total;
        a_s = q * diff_s * diff_s;
        sigma = (b + k_c*0.0) * s_k + c;
        if sigma < 1.5, sigma = 1.5; end

        stage_base = (k-1) * np_stage;
        obs_base   = (i-1) * 4;
        p_edrf(stage_base + obs_base + 1) = Xo(k);
        p_edrf(stage_base + obs_base + 2) = Yo(k);
        p_edrf(stage_base + obs_base + 3) = a_s;
        p_edrf(stage_base + obs_base + 4) = sigma;
    end
end
end
