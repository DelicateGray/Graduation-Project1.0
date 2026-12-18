function plot_road_figure(u_in)

% 添加 h_risk 到全局变量，用于刷新
global h1 h2 h3 h4 h5 h6 h7 h8 h9 h10 h11 h12 h13 h14 h15 h16 h17 h18 h19 h_risk;

global Predictive_Horizon;
global referencepath;

% 删除上一帧的句柄
delete(h1);
delete(h2);
delete(h3);
delete(h4);
delete(h5);
delete(h6);
delete(h7);
delete(h8);
delete(h9);
delete(h10);
delete(h11);
delete(h12);
delete(h13);
delete(h14);
delete(h15);
delete(h16);
delete(h17);
delete(h18);
delete(h19);
delete(h_risk); % 删除上一帧的风险图

global planning_road_init;

% ======================================================================
% 接口对齐：u_in 由 Simulink 中的 Mux 合并两路信号
%   信号1: controller_pre_status  — 自车预测状态 11*(Predictive_Horizon+1)
%   信号2: targetvehicle_traj_under_uncertainty — 障碍物预测轨迹 6*(Predictive_Horizon+1)
% ======================================================================

n_ego = (Predictive_Horizon + 1) * 11;   % 自车预测状态长度 (默认 51*11 = 561)
n_obs = (Predictive_Horizon + 1) * 6;    % 障碍物轨迹长度  (默认 51*6  = 306)

ego_vehicle_status = u_in(1:n_ego);
obs_position       = u_in(n_ego + 1 : n_ego + n_obs);

vehicle_speed = ego_vehicle_status(4);


if(isempty(planning_road_init)==1)
    % 定义车道宽度和车道边界
    lane_width = 3.5;
    center_lane_left = 1.75;   % 中心车道左边界
    center_lane_right = -1.75; % 中心车道右边界

    % 计算左边和右边的车道边界
    left_lane_left = center_lane_left + lane_width;
    left_lane_right = center_lane_left;

    right_lane_left = center_lane_right;
    right_lane_right = center_lane_right - lane_width;

    % 创建x轴范围 (车道的长度)
    x = referencepath(:,1);  % 100米长的车道

    % 绘制车道线
    figure;
    set(gcf,'outerposition',get(0,'screensize'));
    hold on;

    % 绘制中心车道边界 (虚线)
    plot(x, center_lane_left * ones(size(x)), 'k--', 'LineWidth', 1.5);  % 中心车道左边界
    plot(x, center_lane_right * ones(size(x)), 'k--', 'LineWidth', 1.5); % 中心车道右边界

    % 绘制左侧车道边界 (虚线)
    plot(x, left_lane_left * ones(size(x)), 'k-', 'LineWidth', 2.0);  % 左侧车道左边界
    plot(x, left_lane_right * ones(size(x)), 'k--', 'LineWidth', 1.5); % 左侧车道右边界

    % 绘制右侧车道边界 (虚线)
    plot(x, right_lane_left * ones(size(x)), 'k--', 'LineWidth', 1.5);  % 右侧车道左边界
    plot(x, right_lane_right * ones(size(x)), 'k-', 'LineWidth', 2.0); % 右侧车道右边界

    % 设置轴标签和标题
    xlabel('X (m)','FontSize',24,'FontWeight','bold');
    ylabel('Y (m)','FontSize',24,'FontWeight','bold');
    title('T = ','FontSize',24,'FontWeight','bold'); % 修改标题
    ylim([-2*lane_width, 2*lane_width]);  % 纵向限制在两个车道的范围内

    % 添加网格
    grid on;

    % 保持图形
    hold on;

    axis equal

    planning_road_init=true;
end


%% 画出车辆的运行轨迹
x_traj = zeros(11, Predictive_Horizon + 1);

a = 1;
for j = 1:(Predictive_Horizon + 1)
    for i = 1:11
        x_traj(i,j) = ego_vehicle_status(a);
        a = a + 1;
    end
end

X   = x_traj(1,:);
Y   = x_traj(2,:);
yaw = x_traj(3,:);
vx  = x_traj(4,:);

% 参考轨迹使用全局变量 referencepath（道路中心线）
X_ref = referencepath(:,1)';
Y_ref = referencepath(:,2)';


% 障碍物位置解析
X_obs_1 = zeros(1, Predictive_Horizon+1); Y_obs_1 = zeros(1, Predictive_Horizon+1);
X_obs_2 = zeros(1, Predictive_Horizon+1); Y_obs_2 = zeros(1, Predictive_Horizon+1);
X_obs_3 = zeros(1, Predictive_Horizon+1); Y_obs_3 = zeros(1, Predictive_Horizon+1);

for i = 1:(Predictive_Horizon+1)
    X_obs_1(i) = obs_position(6*(i-1)+1);
    Y_obs_1(i) = obs_position(6*(i-1)+2);
    X_obs_2(i) = obs_position(6*(i-1)+3);
    Y_obs_2(i) = obs_position(6*(i-1)+4);
    X_obs_3(i) = obs_position(6*(i-1)+5);
    Y_obs_3(i) = obs_position(6*(i-1)+6);
end

Yaw_obs_1 = calc_heading_kappa(X_obs_1,Y_obs_1);
Yaw_obs_2 = calc_heading_kappa(X_obs_2,Y_obs_2);
Yaw_obs_3 = calc_heading_kappa(X_obs_3,Y_obs_3);


% %% ========================================================================
% %% 插入：风险场计算与可视化 (复刻 risk_based_planning.m 逻辑)
% %% ========================================================================
% 
% % 1. 风险场参数 (必须与 cbf_mpc_model 保持一致)
% param_q = 0.0001; % 论文标准值
% param_b = 0.04;   % 论文标准值
% param_k = 1.0;    % 论文标准值
% param_c = 0.5;
% 
% % 2. 生成可视化网格 (根据当前自车位置动态调整范围)
% x_min_grid = X(1,1) - 10;
% x_max_grid = X(1,1) + 80; % 可视范围覆盖前方
% y_min_grid = -10;
% y_max_grid = 10;
% 
% % 分辨率
% [x_grid_vis, y_grid_vis] = meshgrid(linspace(x_min_grid, x_max_grid, 100), linspace(y_min_grid, y_max_grid, 50));
% risk_map_vis = zeros(size(x_grid_vis));
% 
% % 准备障碍物数据容器 (使用上面已经解析出的轨迹)
% obs_all_X_vis = {X_obs_1, X_obs_2, X_obs_3};
% obs_all_Y_vis = {Y_obs_1, Y_obs_2, Y_obs_3};
% 
% % 3. 循环计算每个障碍物的风险场叠加
% for obs_idx = 1:length(obs_all_X_vis)
%     Xo = obs_all_X_vis{obs_idx};
%     Yo = obs_all_Y_vis{obs_idx};
% 
%     % 简单判断障碍物是否有效 (全0则跳过)
%     if all(Xo==0), continue; end
% 
%     path_len = length(Xo);
% 
%     % --- 计算 S (路径长) ---
%     s_dist = zeros(1, path_len);
%     for t = 2:path_len
%         d_s = sqrt((Xo(t)-Xo(t-1))^2 + (Yo(t)-Yo(t-1))^2);
%         s_dist(t) = s_dist(t-1) + d_s;
%     end
%     s_total = s_dist(end);
% 
%     % --- 计算平均曲率 kappa_pt ---
%     kappa_sum = 0.0;
%     kappa_count = 0.0;
%     for t = 2:(path_len-1)
%         x1 = Xo(t-1); y1 = Yo(t-1);
%         x2 = Xo(t);   y2 = Yo(t);
%         x3 = Xo(t+1); y3 = Yo(t+1);
%         
%         area2 = abs(x1*(y2 - y3) + x2*(y3 - y1) + x3*(y1 - y2));
%         d12 = sqrt((x2-x1)^2 + (y2-y1)^2);
%         d23 = sqrt((x3-x2)^2 + (y3-y2)^2);
%         d31 = sqrt((x3-x1)^2 + (y3-y1)^2);
%         
%         denom = d12 * d23 * d31;
%         if denom > 1e-6
%             kappa_t = (2.0 * area2) / denom;
%             kappa_sum = kappa_sum + kappa_t;
%             kappa_count = kappa_count + 1.0;
%         end
%     end
%     if kappa_count > 0.0
%         kappa_pt = kappa_sum / kappa_count;
%     else
%         kappa_pt = 0.0;
%     end
% 
%     % --- 预计算场参数 ---
%     a_s_vec = param_q * (s_dist - s_total).^2;
%     sigma_s_vec = (param_b + param_k * kappa_pt) * s_dist + param_c;
% 
%     % --- 计算每个网格点在所有轨迹点上的最大高斯风险值 (对应 cbf_mpc_model 的 Cartesian 椭圆高斯) ---
%     current_obs_risk = zeros(size(x_grid_vis));
%     for t = 1:path_len
%         sigma_t = sigma_s_vec(t);
%         if sigma_t < 1.5
%             sigma_t = 1.5; % 最小限制，防止贴车
%         end
%         sigma_long = 5.0 * sigma_t;
%         sigma_lat  = 1.2 * sigma_t;
% 
%         dx2 = (x_grid_vis - Xo(t)).^2;
%         dy2 = (y_grid_vis - Yo(t)).^2;
% 
%         risk_t = a_s_vec(t) * exp( -(dx2/(2*sigma_long^2) + dy2/(2*sigma_lat^2)) );
%         current_obs_risk = max(current_obs_risk, risk_t);
%     end
% 
%     risk_map_vis = risk_map_vis + current_obs_risk;
% end
% 
% % 4. 乘以虚拟质量 M_virtual
% M_val = 1430;
% alpha_val = 1.566e-14;
% beta_val  = 6.687;
% gamma_val = 0.3345;
% T_type    = 1.0;
% M_virtual = M_val * T_type * (alpha_val * vehicle_speed^beta_val + gamma_val);
% risk_map_vis = risk_map_vis * M_virtual;
% 
% % 归一化 (用于颜色映射)
% max_risk_vis = max(risk_map_vis(:));
% if max_risk_vis > 1e-9
%     risk_map_vis_norm = risk_map_vis ./ max_risk_vis;
% else
%     risk_map_vis_norm = risk_map_vis;
% end
% 
% 
% % 4. 绘制风险场 (使用 contourf)
% % 注意：绘制在所有车辆图层之前，但要在 Hold On 之后
% % 使用 'LineStyle','none' 去掉等高线边框，只显示颜色
% [~, h_risk] = contourf(x_grid_vis, y_grid_vis, risk_map_vis_norm, 20, 'LineStyle', 'none');
% uistack(h_risk, 'bottom');
% % 设置 colormap 和透明度
% colormap(jet); % 使用 jet 颜色图 (蓝->红)
% caxis([0, 1.0]); % 限制颜色范围，避免背景全是深蓝，0.8以上为深红
% alpha(h_risk, 0.08); % 设置透明度 0.3，保证能看到车道线

%% ========================================================================
%% 继续原有的绘图逻辑
%% ========================================================================

h1 = plot(X, Y, "m", 'Linewidth', 2);
hold on;
% h2 = plot(X_ref, Y_ref, "r--", 'Linewidth', 2);
hold on;
h3 = plot(X(1,1), Y(1,1), "r*", 'Linewidth', 5);
hold on;
xlim([X(1,1)-10 X(1,1)+60]);
ylim([-10 10]);

center = [X(1,1), Y(1,1)];
width = 4;
height = 2;

% 计算矩形的四个顶点坐标
rectPoints = [-width/2, -height/2;  % 左下角点
              width/2, -height/2;   % 右下角点
              width/2, height/2;    % 右上角点
              -width/2, height/2];  % 左上角点

% 计算旋转矩阵
rotationMatrix = [cos(yaw(1,1)), -sin(yaw(1,1));
                      sin(yaw(1,1)), cos(yaw(1,1))];

% 将矩形的顶点坐标进行旋转
rotatedRectPoints = (rotationMatrix * rectPoints')';

% 将旋转后的坐标平移到中心点位置
rotatedRectPoints = rotatedRectPoints + center;

% 绘制矩形
h4 = patch(rotatedRectPoints(:, 1), rotatedRectPoints(:, 2), 'r', 'EdgeColor', 'r', 'FaceAlpha', 0.5);
hold on;

% 图中添加车辆速度信息（紧贴场景中上方）
textString = sprintf('Vx: %.2f km/h', vehicle_speed*3.6);
cur_xlim = xlim; cur_ylim = ylim;
text_x = (cur_xlim(1) + cur_xlim(2)) / 2;
text_y = cur_ylim(2) - 0.5;  % 距顶部留一点点距离
h19 = text(text_x, text_y, textString, ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
    'FontSize', 24, 'FontWeight', 'bold', 'Color', 'k');


%% 障碍物1可视化
X_obs_1_init   = X_obs_1(1);
Y_obs_1_init   = Y_obs_1(1);
Yaw_obs_1_init = Yaw_obs_1(1);


obs_1_center = [X_obs_1_init, Y_obs_1_init];
obs_1_rotationMatrix = [cos(Yaw_obs_1_init), -sin(Yaw_obs_1_init);
                      sin(Yaw_obs_1_init), cos(Yaw_obs_1_init)];

obs_width = 4;
obs_height = 2;

% 计算矩形的四个顶点坐标
obs_rectPoints = [-obs_width/2, -obs_height/2;  % 左下角点
                  obs_width/2, -obs_height/2;   % 右下角点
                  obs_width/2, obs_height/2;    % 右上角点
                  -obs_width/2, obs_height/2];  % 左上角点

obs_1_rotatedRectPoints = (obs_1_rotationMatrix * obs_rectPoints')';
obs_1_rotatedRectPoints = obs_1_rotatedRectPoints + obs_1_center;
h5 = patch(obs_1_rotatedRectPoints(:, 1), obs_1_rotatedRectPoints(:, 2), 'b', 'EdgeColor', 'b', 'FaceAlpha', 0.5);

theta = linspace(0, 2*pi, 100); % 创建角度向量
radius = sqrt(4); % 圆的半径
obs_1_x_circle = radius * cos(theta) + X_obs_1_init; % x 坐标
obs_1_y_circle = radius * sin(theta) + Y_obs_1_init;  % y 坐标


h6 = plot(X_obs_1, Y_obs_1, "b", 'Linewidth', 2);
hold on;

%% 障碍物2可视化
X_obs_2_init   = X_obs_2(1);
Y_obs_2_init   = Y_obs_2(1);
Yaw_obs_2_init = Yaw_obs_2(1);


obs_2_center = [X_obs_2_init, Y_obs_2_init];
obs_2_rotationMatrix = [cos(Yaw_obs_2_init), -sin(Yaw_obs_2_init);
                      sin(Yaw_obs_2_init), cos(Yaw_obs_2_init)];

obs_width = 4;
obs_height = 2;

% 计算矩形的四个顶点坐标
obs_rectPoints = [-obs_width/2, -obs_height/2;  % 左下角点
                  obs_width/2, -obs_height/2;   % 右下角点
                  obs_width/2, obs_height/2;    % 右上角点
                  -obs_width/2, obs_height/2];  % 左上角点

obs_2_rotatedRectPoints = (obs_2_rotationMatrix * obs_rectPoints')';
obs_2_rotatedRectPoints = obs_2_rotatedRectPoints + obs_2_center;
h7 = patch(obs_2_rotatedRectPoints(:, 1), obs_2_rotatedRectPoints(:, 2), 'b', 'EdgeColor', 'b', 'FaceAlpha', 0.5);

theta = linspace(0, 2*pi, 100); % 创建角度向量
radius = sqrt(4); % 圆的半径
obs_2_x_circle = radius * cos(theta) + X_obs_2_init; % x 坐标
obs_2_y_circle = radius * sin(theta) + Y_obs_2_init;  % y 坐标
%h9=plot(obs_2_x_circle, obs_2_y_circle);

h8 = plot(X_obs_2, Y_obs_2, "b", 'Linewidth', 2);
hold on;

%% 障碍物3可视化
X_obs_3_init   = X_obs_3(1);
Y_obs_3_init   = Y_obs_3(1);
Yaw_obs_3_init = Yaw_obs_3(1);


obs_3_center = [X_obs_3_init, Y_obs_3_init];
obs_3_rotationMatrix = [cos(Yaw_obs_3_init), -sin(Yaw_obs_3_init);
                      sin(Yaw_obs_3_init), cos(Yaw_obs_3_init)];

obs_width = 4;
obs_height = 2;

% 计算矩形的四个顶点坐标
obs_rectPoints = [-obs_width/2, -obs_height/2;  % 左下角点
                  obs_width/2, -obs_height/2;   % 右下角点
                  obs_width/2, obs_height/2;    % 右上角点
                  -obs_width/2, obs_height/2];  % 左上角点

obs_3_rotatedRectPoints = (obs_3_rotationMatrix * obs_rectPoints')';
obs_3_rotatedRectPoints = obs_3_rotatedRectPoints + obs_3_center;
h9 = patch(obs_3_rotatedRectPoints(:, 1), obs_3_rotatedRectPoints(:, 2), 'b', 'EdgeColor', 'b', 'FaceAlpha', 0.5);

theta = linspace(0, 2*pi, 100); % 创建角度向量
radius = sqrt(4); % 圆的半径
obs_3_x_circle = radius * cos(theta) + X_obs_3_init; % x 坐标
obs_3_y_circle = radius * sin(theta) + Y_obs_3_init;  % y 坐标
%h9=plot(obs_2_x_circle, obs_2_y_circle);

h10 = plot(X_obs_3, Y_obs_3, "b", 'Linewidth', 2);
hold on;

end
