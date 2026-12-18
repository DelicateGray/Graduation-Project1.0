function p_all = compute_ctl_risk_params(p_in)
%COMPUTE_CTL_RISK_PARAMS 控制域节点风险包络参数（专利式(23)），替换 compute_edrf_params。
%   输入 p_in : 306×1，51 个 MPC 节点 × [x1 y1 x2 y2 x3 y3]（已按节点绝对时刻对齐）
%   输出 p_all: 816×1，51 个 stage × 16 参数：
%     [x_i y_i a_i sigma_i](i=1..3), w_scale, gamma_cbf, r_thr, gamma_ell
%   a_i(k)     = a_base + q_ctl (s_k - S_total)^2      S_total 为本次控制网格 0..Nc 的累计弧长
%   sigma_i(k) = max(b s_k + sigma0, sigma_min)       纵横向尺度在模型内乘 zeta_long=5 / zeta_lat=1.2
%   与原 compute_edrf_params 的区别：基础幅值 a_base；S_total 取 1.25 s 控制网格；缺省车放远处而非原点。
global EXP EXP_LOG
tc = tic;
P = EXP.ctl; nv = 3; Ns = EXP.mpc.N + 1; np = 16;
p_all = zeros(np * Ns, 1);
xy = reshape(p_in(:), 2*nv, Ns);
for k = 1:Ns
    b0 = (k-1)*np;
    for i = 1:nv
        p_all(b0 + 4*(i-1) + (1:4)) = [P.far; P.far; 0; P.sigma_min];
    end
    p_all(b0 + 13:b0 + 16) = [P.w_scale; P.gamma_cbf; P.r_thr; P.gamma_ell];
end
for i = 1:nv
    X = xy(2*i-1, :); Y = xy(2*i, :);
    if all(X == 0 & Y == 0), continue; end
    s = [0, cumsum(hypot(diff(X), diff(Y)))];
    S = s(end);
    a = P.a_base + P.q .* (s - S).^2;
    sg = max(P.b .* s + P.sigma0, P.sigma_min);
    for k = 1:Ns
        b0 = (k-1)*np + 4*(i-1);
        p_all(b0 + (1:4)) = [X(k); Y(k); a(k); sg(k)];
    end
end
EXP_LOG.ctlp_cpu(end+1,1) = toc(tc);
end
