%% Initialize the workspace for the bundled EDRF CBF-MPC S-function.
% Match the horizon and bounds in cbf_mpc_ocp.m and the generated solver.

global Predictive_Horizon Control_Horizon Ts N_obs

Predictive_Horizon = 50;
Control_Horizon = Predictive_Horizon;
Ts = 0.05;
N_obs = 3;

lbx = [-1e5, -6, -1e5, -1e5, -1e5, -1e5, -7, -3.05, -3.05, -3.05, -3.05];
ubx = -lbx;
lbu = [-7, -5, -5, -5, -5];
ubu = -lbu;

% Nonlinear constraint order is [front slip angle, rear slip angle, EDRF CBF].
lbh = [-0.12, -0.12, 0];
ubh = [0.12, 0.12, 1e15];
lbh0 = lbh;
ubh0 = ubh;
