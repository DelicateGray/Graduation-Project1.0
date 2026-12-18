function [lbh, ubh, w_scale] = exp_apply_controller_mode(mode)
%EXP_APPLY_CONTROLLER_MODE 控制器配置 → 非线性约束上下界与风险代价开关（同一 acados 求解器）。
%   h = [alpha_f; alpha_r; cbf_risk; cbf_ell_1..3]，下界置 OFF 即禁用该约束。
%   'full'           风险感知 CBF-MPC（本文方法）：风险代价 + 风险梯度屏障
%   'tracking'       普通轨迹跟踪 MPC：无风险代价、无 CBF（第三章下层控制器 / 第四章最弱基线）
%   'ellipse'        基础椭圆 CBF-MPC（中期报告对比方法）：椭圆离散 CBF、无风险代价
%   'risk_cost_only' 消融：去 CBF 软约束，仅保留风险代价
%   'cbf_only'       消融：去风险代价，仅保留风险梯度屏障
%   'full_ellipse'   附加：本文方法 + 椭圆 CBF（可选）
OFF = -1e9;
ubh = [0.12, 0.12, 1e9, 1e9, 1e9, 1e9];
sa = [-0.12, -0.12];
switch lower(mode)
    case 'full',           lbh = [sa, 0,   OFF, OFF, OFF]; w_scale = 1;
    case 'tracking',       lbh = [sa, OFF, OFF, OFF, OFF]; w_scale = 0;
    case 'ellipse',        lbh = [sa, OFF, 0,   0,   0  ]; w_scale = 0;
    case 'risk_cost_only', lbh = [sa, OFF, OFF, OFF, OFF]; w_scale = 1;
    case 'cbf_only',       lbh = [sa, 0,   OFF, OFF, OFF]; w_scale = 0;
    case 'full_ellipse',   lbh = [sa, 0,   0,   0,   0  ]; w_scale = 1;
    otherwise, error('exp_apply_controller_mode:mode', '未知控制器配置 %s', mode);
end
end
