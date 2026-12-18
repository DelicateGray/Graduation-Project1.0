function plot_decision_making(decision_result)
%PLOT_DECISION_MAKING 可视化行为规划结果
global h1 h2 h3 h4 h5 h6 h7 h8 h9 h10 h11 h12;

global referencepath;
global ego_vehicle_info;
global surrounding_vehicle_info;
global vehicle_rough_trajectory;
global semantic_control_seq;


trajectory_x=decision_result(1:60);
trajectory_y=decision_result(61:120);
trajectory_fai=decision_result(121:180);
trajectory_vx=decision_result(181:240);

delete(h4);
delete(h5);
delete(h6);
delete(h7);
delete(h8);
delete(h9);
delete(h10);
delete(h11);
delete(h12);
road_weight = 3.5;
persistent road_init;
if(isempty(road_init)==1)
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
    hold on;
       
    % 绘制中心车道边界 (虚线)
    plot(x, center_lane_left * ones(size(x)), 'k--', 'LineWidth', 1.5);  % 中心车道左边界
    plot(x, center_lane_right * ones(size(x)), 'k--', 'LineWidth', 1.5); % 中心车道右边界
    
    % 绘制左侧车道边界 (虚线)
    plot(x, left_lane_left * ones(size(x)), 'k--', 'LineWidth', 1.5);  % 左侧车道左边界
    plot(x, left_lane_right * ones(size(x)), 'k--', 'LineWidth', 1.5); % 左侧车道右边界
    
    % 绘制右侧车道边界 (虚线)
    plot(x, right_lane_left * ones(size(x)), 'k--', 'LineWidth', 1.5);  % 右侧车道左边界
    plot(x, right_lane_right * ones(size(x)), 'k--', 'LineWidth', 1.5); % 右侧车道右边界
    
    % 设置轴标签和标题
    xlabel('Distance (m)');
    ylabel('Lateral Position (m)');
    title('三车道可视化界面');
    ylim([-2*lane_width, 2*lane_width]);  % 纵向限制在两个车道的范围内
    
    % 添加网格
    grid on;
    
    % 保持图形
    hold off;

    axis equal

    road_init=true;
end



X=ego_vehicle_info.status.x;
Y=ego_vehicle_info.status.y;

xlim([X-10 X+60]);
ylim([-7 7]); 

center=[X,Y];
width=4;
height=2;

% 计算矩形的四个顶点坐标
rectPoints = [-width/2, -height/2;  % 左下角点
              width/2, -height/2;   % 右下角点
              width/2, height/2;    % 右上角点
              -width/2, height/2];  % 左上角点
    
% 计算旋转矩阵
rotationMatrix = [1, 0;
                      0, 1];
    
% 将矩形的顶点坐标进行旋转
rotatedRectPoints = (rotationMatrix * rectPoints')';
    
% 将旋转后的坐标平移到中心点位置
rotatedRectPoints1 = rotatedRectPoints + center;

% 绘制矩形
h4=patch(rotatedRectPoints1(:, 1), rotatedRectPoints1(:, 2), 'r', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

surrounding_vehicle_plot=struct;
for i=1:surrounding_vehicle_info.obj_num
    surrounding_vehicle_plot.obj(i).centor=[surrounding_vehicle_info.obj(i).status.x,...
                                            surrounding_vehicle_info.obj(i).status.y];
    surrounding_vehicle_plot.obj(i).trajectory=surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status;

end

rotatedRectPoints2 = rotatedRectPoints + surrounding_vehicle_plot.obj(1).centor;
h5=patch(rotatedRectPoints2(:, 1), rotatedRectPoints2(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints3 = rotatedRectPoints + surrounding_vehicle_plot.obj(2).centor;
h6=patch(rotatedRectPoints3(:, 1), rotatedRectPoints3(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints4 = rotatedRectPoints + surrounding_vehicle_plot.obj(3).centor;
h7=patch(rotatedRectPoints4(:, 1), rotatedRectPoints4(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints5 = rotatedRectPoints + surrounding_vehicle_plot.obj(4).centor;
h8=patch(rotatedRectPoints5(:, 1), rotatedRectPoints5(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints6 = rotatedRectPoints + surrounding_vehicle_plot.obj(5).centor;
h9=patch(rotatedRectPoints6(:, 1), rotatedRectPoints6(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints7 = rotatedRectPoints + surrounding_vehicle_plot.obj(6).centor;
h10=patch(rotatedRectPoints7(:, 1), rotatedRectPoints7(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);

rotatedRectPoints8 = rotatedRectPoints + surrounding_vehicle_plot.obj(7).centor;
h11=patch(rotatedRectPoints8(:, 1), rotatedRectPoints8(:, 2), 'b', 'EdgeColor', 'r', 'FaceAlpha', 0.5);



hold on;
h12=plot(trajectory_x,trajectory_y);

end

