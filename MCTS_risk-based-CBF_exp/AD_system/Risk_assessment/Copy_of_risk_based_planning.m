function [planning_traj] = risk_based_planning(u_in)

    Predictive_Horizon = 50;
    dt = 0.05; % [注意] 时间步长设为 0.1s 以获得更长的预测视距
    
    % ==========================================
    % 1. 参数设置
    % ==========================================
    % EDRF 风险场参数 (收紧参数，防止风险拖尾影响回正)
    param_q = 0.0001;     
    param_b = 0.05;       
    param_k = 1.0;        
    param_c = 0.5;        
    
    state = u_in(1:6);
    % state: [x, y, phi, v, ...]

    % ==========================================
    % 2. 参考线与障碍物解析 (严格保留原始逻辑)
    % ==========================================
    % 2.1 解析障碍物预测轨迹
    len_obs = 6 * (Predictive_Horizon + 1);
    pred_traj = u_in(7 : 7 + len_obs - 1);

    % 2.2 解析参考轨迹 (17维数据结构)
    end_idx_obs = 6 + 6*(Predictive_Horizon+1); 
    
    % Part 1: 前49个点
    len_ref_part1 = 17 * (Predictive_Horizon - 1);
    idx_start_ref1 = end_idx_obs + 1;
    idx_end_ref1   = end_idx_obs + len_ref_part1;
    refer_xy_part1 = u_in(idx_start_ref1 : idx_end_ref1);
    
    % Part 2: 最后1个点 (11维)
    len_ref_part2 = 11;
    idx_start_ref2 = idx_end_ref1 + 1;
    idx_end_ref2   = idx_end_ref1 + len_ref_part2;
    refer_xy_e = u_in(idx_start_ref2 : idx_end_ref2);

    % 拼接矩阵
    refer_xy_combined = [refer_xy_part1; refer_xy_e; zeros(6,1)]; 
    
    x_traj_ref = zeros(17, Predictive_Horizon);
    b = 1;
    for j = 1:Predictive_Horizon
        for i = 1:17
            x_traj_ref(i,j) = refer_xy_combined(b);
            b = b + 1;
        end
    end
    
    % 构建 DP 输入结构体
    reference_xy.x_ref = x_traj_ref(1, :);   
    reference_xy.y_ref = x_traj_ref(2, :);   
    reference_xy.psi_ref = x_traj_ref(3, :); 
    Vx_r_seq = x_traj_ref(4, :);             

    % ==========================================
    % 3. 障碍物处理 & 风险场计算
    % ==========================================
    X_obs_1 = zeros(1, Predictive_Horizon+1); Y_obs_1 = zeros(1, Predictive_Horizon+1);
    X_obs_2 = zeros(1, Predictive_Horizon+1); Y_obs_2 = zeros(1, Predictive_Horizon+1);
    X_obs_3 = zeros(1, Predictive_Horizon+1); Y_obs_3 = zeros(1, Predictive_Horizon+1);
    
    % 用于计算遮罩的最远障碍物距离
    global_max_obs_x = -inf;

    for i=1:(Predictive_Horizon+1)
        base_idx = 6*(i-1);
        X_obs_1(i)=pred_traj(base_idx+1); Y_obs_1(i)=pred_traj(base_idx+2);
        X_obs_2(i)=pred_traj(base_idx+3); Y_obs_2(i)=pred_traj(base_idx+4);
        X_obs_3(i)=pred_traj(base_idx+5); Y_obs_3(i)=pred_traj(base_idx+6);
    end
    
    % 查找最远障碍物位置
    all_x = [X_obs_1, X_obs_2, X_obs_3];
    all_x = all_x(all_x > 1); % 过滤无效点
    if ~isempty(all_x)
        global_max_obs_x = max(all_x);
    else
        global_max_obs_x = state(1) - 100; 
    end

    % 生成网格
    x_min = state(1) - 10;
    x_max = state(1) + 120;
    y_min = -10;
    y_max = 10;
    [x_grid, y_grid] = meshgrid(linspace(x_min, x_max, 150), linspace(y_min, y_max, 60));
    risk_map = zeros(size(x_grid));

    obs_all_X = {X_obs_1, X_obs_2, X_obs_3};
    obs_all_Y = {Y_obs_1, Y_obs_2, Y_obs_3};

    for obs_idx = 1:length(obs_all_X)
        Xo = obs_all_X{obs_idx};
        Yo = obs_all_Y{obs_idx};
        if all(Xo==0), continue; end 

        path_len = length(Xo);
        s_dist = zeros(1, path_len);
        for t = 2:path_len
            d_s = sqrt((Xo(t)-Xo(t-1))^2 + (Yo(t)-Yo(t-1))^2);
            s_dist(t) = s_dist(t-1) + d_s;
        end
        s_total = s_dist(end);
        K_avg = 0; 

        for t = 1:path_len
            s_curr = s_dist(t);
            a_s = param_q * (s_curr - s_total)^2;
            sigma_s = (param_b + param_k * K_avg) * s_curr + param_c;
            dist_sq = (x_grid - Xo(t)).^2 + (y_grid - Yo(t)).^2;
            risk_map = risk_map + a_s * exp(-dist_sq / (2 * sigma_s^2));
        end
    end

    % 归一化
    max_risk = max(risk_map(:));
    if max_risk > 1e-9
        risk_map = risk_map ./ max_risk;
    end
    
    % [重要] 风险遮罩：清除障碍物后方 8米 以外的风险
    % 确保 DP 在障碍物之后看到的是一片净土，从而专心处理回正
    safe_buffer = 8.0; 
    risk_map(x_grid > (global_max_obs_x + safe_buffer)) = 0;

    % ==========================================
    % 4. 路径规划 (DP)
    % ==========================================
    mid = dp_planner(state, reference_xy, x_grid, y_grid, risk_map);

    % ==========================================
    % 5. 输出构建 (拼接一维向量)
    % ==========================================
    X_opt = mid.x_ref; Y_opt = mid.y_ref; Psi_opt = mid.psi_ref;
    
    traj_segments = [];
    
    % Part A: 前 49 步
    for i = 1:(Predictive_Horizon - 1)
        current_vec = x_traj_ref(:, i); 
        current_vec(1) = X_opt(i);
        current_vec(2) = Y_opt(i);
        current_vec(3) = Psi_opt(i);
        current_vec(4) = Vx_r_seq(i); 
        traj_segments = [traj_segments; current_vec];
    end
    
    % Part B: 第 50 步 (11维)
    i = Predictive_Horizon;
    last_vec_full = x_traj_ref(:, i); 
    last_vec = last_vec_full(1:11); % 截取前11维
    last_vec(1) = X_opt(i);
    last_vec(2) = Y_opt(i);
    last_vec(3) = Psi_opt(i);
    last_vec(4) = Vx_r_seq(i);
    traj_segments = [traj_segments; last_vec];

    planning_traj = traj_segments; 
end