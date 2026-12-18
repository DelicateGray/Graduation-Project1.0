function p_edrf_all = compute_edrf_params(p_all)
%#codegen
% =========================================================================
% 从周车轨迹 [306×1] 一次生成全部 51 个 stage 的 EDRF 参数 [612×1]
% 直接连接 MPC S-function 的 parameters 输入端口
%
% 输入:
%   p_all — [306×1] 周车轨迹（与原 pathtracking_model S-function 的
%           parameters 输入格式完全一致，按 stage 优先排列）:
%           [x₁(1),y₁(1),x₂(1),y₂(1),x₃(1),y₃(1),  ← stage 1
%            x₁(2),y₁(2),x₂(2),y₂(2),x₃(2),y₃(2),  ← stage 2
%            ...
%            x₁(51),y₁(51),x₂(51),y₂(51),x₃(51),y₃(51)] ← stage 51
%
% 输出:
%   p_edrf_all — [612×1] 全部 51 stage 拼接:
%                [p₀(12), p₁(12), ..., p₅₀(12)]
%                每个 p_k = [x₁,y₁,a_s₁,σ₁, x₂,y₂,a_s₂,σ₂, x₃,y₃,a_s₃,σ₃]
%
% EDRF 超参数（固定于函数内部）:
%   q = 0.0005, b = 0.05, k_c = 1.0, c = 0.5
% =========================================================================

%% ---- 编译时常量 ----
N_obs   = 3;
N_steps = 51;
np_stage = N_obs * 4;       % 12

%% ---- EDRF 超参数（固定）----
q   = 0.0005;   % 降低 10×，恢复至论文标准，防止过大的风险梯度导致避障反应过猛
b   = 0.05;
k_c = 1.0;
c   = 0.5;

%% ---- 初始化 ----
p_edrf_all = zeros(np_stage * N_steps, 1);   % [612×1]
% Zero-amplitude obstacle slots still enter the generated Gaussian expressions.
min_sigma = 1.5;
p_edrf_all(4:4:end) = min_sigma;

%% ---- 预计算：提取每车完整轨迹 + s_total ----
for i = 1:N_obs
    % 从 stage 优先排列中抽取车 i 的全部 51 步
    Xo = zeros(1, N_steps);
    Yo = zeros(1, N_steps);
    for t = 1:N_steps
        idx_t = (t - 1) * N_obs * 2 + (i - 1) * 2;
        Xo(t) = p_all(idx_t + 1);
        Yo(t) = p_all(idx_t + 2);
    end

    % 检查空障碍车
    is_zero = true;
    for t = 1:N_steps
        if (Xo(t) ~= 0.0) || (Yo(t) ~= 0.0)
            is_zero = false;
            break;
        end
    end
    if is_zero
        continue;
    end

    % 轨迹总长（所有 stage 共用）
    s_total = 0.0;
    for t = 2:N_steps
        dx = Xo(t) - Xo(t-1);
        dy = Yo(t) - Yo(t-1);
        s_total = s_total + sqrt(dx*dx + dy*dy);
    end
    if s_total < 1e-6
        continue;
    end

    % ---- 逐 stage 计算 EDRF 参数 ----
    s_k = 0.0;
    for k = 1:N_steps
        % 累计路径长度到当前步
        if k > 1
            dx = Xo(k) - Xo(k-1);
            dy = Yo(k) - Yo(k-1);
            s_k = s_k + sqrt(dx*dx + dy*dy);
        end

        % EDRF 公式
        diff_s = s_k - s_total;
        a_s    = q * diff_s * diff_s;
        sigma  = (b + k_c * 0.0) * s_k + c;
        sigma = max(sigma, min_sigma);

        % 填入本 stage (k-1, 因为 stage 索引 0-based)
        stage_base = (k - 1) * np_stage;
        obs_base   = i * 4 - 4;   % 车 i 在 stage 内的偏移

        p_edrf_all(stage_base + obs_base + 1) = Xo(k);
        p_edrf_all(stage_base + obs_base + 2) = Yo(k);
        p_edrf_all(stage_base + obs_base + 3) = a_s;
        p_edrf_all(stage_base + obs_base + 4) = sigma;
    end
end

end
