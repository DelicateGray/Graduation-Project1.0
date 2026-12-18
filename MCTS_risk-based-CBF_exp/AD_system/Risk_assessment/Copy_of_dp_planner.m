function ref_out = dp_planner(state, reference, x_grid, y_grid, risk_map)

    %% ===============================
    % 1. 离散决策层参数
    %% ===============================
    N = length(reference.x_ref);   
    dt = 0.05; % 配合 risk_based_planning
    
    % 三车道决策：相对于参考线的偏移量
    l_set = [-3.5, 0, 3.5]; 
    NL = length(l_set);

    % ========================================================
    % 代价函数权重 (核心逻辑)
    % ========================================================
    % 1. 风险权重：遇到障碍必须避让
    w_risk   = 200.0;   
    
    % 2. 跟踪权重 (Tracking Cost)：
    % 只要没有风险，这个权重会产生持续的代价，迫使车辆回到 l=0 (参考线)。
    % 例如在 3.5m 处，Cost = 1.5 * 3.5^2 ≈ 18.3
    w_lat    = 0.1;     
    
    % 3. 换道/动作权重 (Change Cost)：
    % 这是变道的阻力。只要 w_change (15) < Tracking Cost (18.3)，
    % 车辆就会认为“长痛不如短痛”，选择变道回正。
    w_change = 15.0;    

    max_lat_logical_step = 5.0; 

    %% ===============================
    % Step 1: 预计算 Risk & Tracking Cost
    %% ===============================
    if isfield(reference, 'psi_ref'), ref_yaw = reference.psi_ref;
    else, dx = gradient(reference.x_ref); dy = gradient(reference.y_ref); ref_yaw = atan2(dy, dx); end

    risk_table = zeros(N, NL);
    
    for k = 1:N
        xk_ref = reference.x_ref(k);
        yk_ref = reference.y_ref(k);
        yaw = ref_yaw(k);
        
        for j = 1:NL
            % 计算物理坐标
            xk = xk_ref - l_set(j) * sin(yaw);
            yk = yk_ref + l_set(j) * cos(yaw);

            % 采样风险 (二值化处理)
            val = interp2(x_grid, y_grid, risk_map, xk, yk, 'linear', 0);
            if val > 0.1, val = 100.0; end 
            
            risk_table(k,j) = val;
        end
    end

    %% ===============================
    % Step 2: DP 递推
    %% ===============================
    cost = inf(N, NL);
    parent = zeros(N, NL);

    % 起点初始化：找到离当前车辆最近的车道
    current_l = - (state(1) - reference.x_ref(1))*sin(state(3)) + (state(2) - reference.y_ref(1))*cos(state(3));
    [~, start_idx] = min(abs(l_set - current_l));
    cost(1, :) = inf;
    cost(1, start_idx) = 0; 

    for k = 2:N
        for j = 1:NL     
            % 节点代价 = 跟踪代价 + 风险代价
            % 只要风险为0，J_tracking 就会主导，驱动 l 向 0 靠拢
            J_tracking = w_lat * (l_set(j))^2;
            J_risk     = w_risk * risk_table(k,j);
            J_node     = J_tracking + J_risk;

            for jp = 1:NL 
                if abs(l_set(j) - l_set(jp)) > max_lat_logical_step, continue; end
                
                % 边代价 = 换道惩罚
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
    % [修复版] Step 4: 轨迹生成 - 物理平滑
    %% ===============================
    
    % [安全修正 1] 防止 current_l 未定义
    if ~exist('current_l', 'var')
        % 尝试重新计算，如果 state 也不存在则设为 0
        try
           current_l = - (state(1) - reference.x_ref(1))*sin(state(3)) + (state(2) - reference.y_ref(1))*cos(state(3));
        catch
           current_l = 0; 
        end
    end

    pad_len = 20; 
    
    % [安全修正 2] 强制 target_l_seq 转为列向量，防止拼接维度报错
    target_l_seq = target_l_seq(:); 
    
    % 构建填充序列
    padded_seq = [repmat(current_l, pad_len, 1); target_l_seq];
    
    % [参数调整] 平滑窗口
    smooth_window = 30; 
    
    try
        % 优先使用新版函数
        padded_smooth = smoothdata(padded_seq, 'gaussian', smooth_window);
    catch
        % [安全修正 3] 旧版兼容：改用 filter 而不是 filtfilt
        % filtfilt 在数据短时会崩溃，filter 不会
        b = ones(1, smooth_window)/smooth_window;
        % 使用 filter 会有延迟，我们需要反向再滤一次或者简单接受延迟
        % 这里为了不报错，使用简单 filter
        padded_smooth = filter(b, 1, padded_seq);
        
        % 简单的延迟补偿 (向左移半个窗口)
        shift = floor(smooth_window/2);
        padded_smooth = [padded_smooth(shift+1:end); repmat(padded_smooth(end), shift, 1)];
    end
    
    % 裁剪
    smooth_l = padded_smooth(pad_len+1 : end);
    
    % 锚定起点
    smooth_l(1) = current_l;
    for k = 2:min(6, N)
        alpha = (k-1) / 5.0; 
        smooth_l(k) = (1 - alpha) * current_l + alpha * smooth_l(k);
    end

    %% ===============================
    % [修复版] Step 5: 生成输出
    %% ===============================
    x_ref_new = zeros(N,1);
    y_ref_new = zeros(N,1);
    
    % 确保 ref_yaw 是列向量
    ref_yaw = ref_yaw(:);
    
    for k = 1:N
        x_ref_new(k) = reference.x_ref(k) - smooth_l(k) * sin(ref_yaw(k));
        y_ref_new(k) = reference.y_ref(k) + smooth_l(k) * cos(ref_yaw(k));
    end

    % 计算航向角
    dx = gradient(x_ref_new);
    dy = gradient(y_ref_new);
    psi_raw = atan2(dy, dx);
    psi_raw = unwrap(psi_raw);
    
    try
        psi_smooth = smoothdata(psi_raw, 'movmean', 5);
    catch
        % 简单的移动平均 filter
        b_psi = ones(1,5)/5;
        psi_smooth = filter(b_psi, 1, psi_raw);
    end

    % [最后检查] 确保输出全部转置为行向量 (1xN)，适应你的 Simulink 接口
    ref_out.x_ref   = x_ref_new';
    ref_out.y_ref   = y_ref_new';
    ref_out.psi_ref = psi_smooth';
end