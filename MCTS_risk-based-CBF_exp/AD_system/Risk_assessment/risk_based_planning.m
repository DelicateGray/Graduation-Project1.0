function [planning_traj] = risk_based_planning(u_in)

    % ==========================================
    % 0. 基础配置
    % ==========================================
    Predictive_Horizon = 50;
    state = u_in(1:6);
    % state: [x, y, phi, v, ...]

    % ==========================================
    % 2. 数据解析 (保持不变)
    % ==========================================
    len_obs = 6 * (Predictive_Horizon + 1);
    pred_traj = u_in(7 : 7 + len_obs - 1);

    end_idx_obs = 6 + 6*(Predictive_Horizon+1); 
    len_ref_part1 = 17 * (Predictive_Horizon - 1);
    idx_start_ref1 = end_idx_obs + 1;
    idx_end_ref1   = end_idx_obs + len_ref_part1;
    refer_xy_part1 = u_in(idx_start_ref1 : idx_end_ref1);
    
    len_ref_part2 = 11;
    idx_start_ref2 = idx_end_ref1 + 1;
    idx_end_ref2   = idx_end_ref1 + len_ref_part2;
    refer_xy_e = u_in(idx_start_ref2 : idx_end_ref2);

    refer_xy_combined = [refer_xy_part1; refer_xy_e; zeros(6,1)]; 
    
    x_traj_ref = zeros(17, Predictive_Horizon);
    b = 1;
    for j = 1:Predictive_Horizon
        for i = 1:17
            x_traj_ref(i,j) = refer_xy_combined(b);
            b = b + 1;
        end
    end
    
    reference_xy.x_ref = x_traj_ref(1, :);   
    reference_xy.y_ref = x_traj_ref(2, :);   
    reference_xy.psi_ref = x_traj_ref(3, :); 
    Vx_r_seq = x_traj_ref(4, :);             

    % ==========================================
    % 3. 障碍物处理 & 风险场计算 (重点修改部分)
    % ==========================================
    xy = reshape(pred_traj, 6, Predictive_Horizon + 1);
    [x_grid, y_grid, risk_map] = build_edrf_risk_map(state(1), ...
        xy(1:2:end,:).', xy(2:2:end,:).');

    % ==========================================
    % 4. 路径规划 (DP)
    % ==========================================
    mid = dp_planner(state, reference_xy, x_grid, y_grid, risk_map);

    % ==========================================
    % 5. 输出构建 (保持不变)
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
    
    % Part B: 第 50 步
    i = Predictive_Horizon;
    last_vec_full = x_traj_ref(:, i); 
    last_vec = last_vec_full(1:11); 
    last_vec(1) = X_opt(i);
    last_vec(2) = Y_opt(i);
    last_vec(3) = Psi_opt(i);
    last_vec(4) = Vx_r_seq(i);
    traj_segments = [traj_segments; last_vec];

    planning_traj = traj_segments; 
end