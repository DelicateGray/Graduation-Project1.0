function ref_out = dp_planner(state, reference, x_grid, y_grid, risk_map)

    %% ===============================
    % 1. 离散决策层参数
    %% ===============================
    N = length(reference.x_ref);   
    dt = 0.05; 
    
    l_set = [-3.5, 0, 3.5]; 
    NL = length(l_set);

    % 权重配置
    w_risk   = 200.0;   
    w_lat    = 0.5;     
    w_change = 15.0;    

    max_lat_logical_step = 4.5; 

    %% ===============================
    % Step 1: Risk & Tracking Cost
    %% ===============================
    if isfield(reference, 'psi_ref'), ref_yaw = reference.psi_ref;
    else, dx = gradient(reference.x_ref); dy = gradient(reference.y_ref); ref_yaw = atan2(dy, dx); end

    risk_table = zeros(N, NL);
    
    for k = 1:N
        xk_ref = reference.x_ref(k);
        yk_ref = reference.y_ref(k);
        yaw = ref_yaw(k);
        
        for j = 1:NL
            % [笛卡尔坐标系修正]
            % 显式计算候选点的绝对 Y 坐标
            xk = xk_ref - l_set(j) * sin(yaw);
            yk = yk_ref + l_set(j) * cos(yaw); % 核心：投影回 Y 轴

            val = interp2(x_grid, y_grid, risk_map, xk, yk, 'linear', 0);
            
            risk_table(k,j) = val;
        end
    end

    %% ===============================
    % Step 2: DP 递推
    %% ===============================
    cost = inf(N, NL);
    parent = zeros(N, NL);

    % 计算 Current L (横向偏差)
    current_l = - (state(1) - reference.x_ref(1))*sin(state(3)) + (state(2) - reference.y_ref(1))*cos(state(3));
    
    [~, start_idx] = min(abs(l_set - current_l));
    cost(1, :) = inf;
    cost(1, start_idx) = 0; 

    for k = 2:N

        for j = 1:NL     
            J_tracking = w_lat * (l_set(j))^2;
            J_risk     = w_risk * risk_table(k,j);
            J_node     = J_tracking + J_risk;

            for jp = 1:NL 
                if abs(l_set(j) - l_set(jp)) > max_lat_logical_step, continue; end
                
                J_edge = 0;
                if j ~= jp, J_edge = w_change; end
                
                J_total = cost(k-1,jp) + J_node + J_edge;

                if J_total < cost(k,j)
                    cost(k,j) = J_total;
                    parent(k,j) = jp;
                end
            end
        end
    end

    %% ===============================
    % Step 3: 回溯决策
    %% ===============================
    lane_idx_seq = zeros(N,1);
    [~, idx] = min(cost(N,:));
    lane_idx_seq(N) = idx;

    for k = N:-1:2
        idx = parent(k,idx);
        if idx == 0, idx = lane_idx_seq(k+1); end 
        lane_idx_seq(k-1) = idx;
    end
    
    target_l_seq = l_set(lane_idx_seq);

    %% ===============================
    % [Step 4] 轨迹生成 - 近场触发式五次多项式
    %% ===============================
    smooth_l = zeros(N, 1);
    
    % 1. 定义触发前瞻 (Trigger Look-Ahead)
    trigger_steps = 25; 
    check_idx = min(trigger_steps, N); 
    active_target = target_l_seq(check_idx);
    
    % 2. 计算偏差
    diff = active_target - current_l;
    
    % [关键修复] 将 Lc_Time 提到 if 外面，防止变量未定义错误
    Lc_Time = 2.1; 
    
    % 3. 执行逻辑
    if abs(diff) < 0.3
        % [情况 A] 保持直行
        smooth_l(:) = current_l;
        
        % 微水平滑起步
        for k = 1:5
            alpha = k/6; 
            smooth_l(k) = (1-alpha)*current_l + alpha*current_l;
        end
    else
        % [情况 B] 启动五次多项式变道
        for k = 1:N
            t_curr = k * dt;
            if t_curr <= Lc_Time
                r = t_curr / Lc_Time;
                % Min-Jerk 公式
                poly_factor = 10*r^3 - 15*r^4 + 6*r^5;
                smooth_l(k) = current_l + diff * poly_factor;
            else
                smooth_l(k) = active_target;
            end
        end
    end
    
    % 4. 强制锚定起点 (现在 Lc_Time 肯定存在了，不会报错)
    smooth_l(1) = current_l + diff * (10*(dt/Lc_Time)^3 - 15*(dt/Lc_Time)^4 + 6*(dt/Lc_Time)^5);
    
%     % 双重保险：如果不需要变道，强制第1点为 current_l
%     if abs(diff) < 0.3, smooth_l(1) = current_l; end

    %% ===============================
    % Step 5: 生成输出 & 航向角优化
    %% ===============================
    x_ref_new = zeros(N,1);
    y_ref_new = zeros(N,1);
    
    ref_yaw = ref_yaw(:); % 确保列向量
    
    for k = 1:N
        x_ref_new(k) = reference.x_ref(k) - smooth_l(k) * sin(ref_yaw(k));
        y_ref_new(k) = reference.y_ref(k) + smooth_l(k) * cos(ref_yaw(k));
    end

    dx = gradient(x_ref_new);
    dy = gradient(y_ref_new);
    psi_raw = atan2(dy, dx);
    psi_raw = unwrap(psi_raw);
    
    try
        psi_smooth = smoothdata(psi_raw, 'movmean', 5);
    catch
        b = ones(1,5)/5;
        psi_smooth = filter(b, 1, psi_raw);
    end

    ref_out.x_ref   = x_ref_new';
    ref_out.y_ref   = y_ref_new';
    ref_out.psi_ref = psi_smooth';
end