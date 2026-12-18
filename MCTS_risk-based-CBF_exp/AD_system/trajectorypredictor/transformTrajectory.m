function transformed_trajectory = transformTrajectory(trajectory)
    % 读取轨迹点坐标 (nx2 矩阵)
    % trajectory 是一个 n x 2 的矩阵，第一列是 x 坐标，第二列是 y 坐标。
    
    % 提取起点
    x0 = trajectory(1, 1);
    y0 = trajectory(1, 2);
    
    % 平移轨迹
    translated_trajectory = trajectory - [x0, y0];
    
    % 计算旋转角度
    % 使用第二个点计算与 x 轴的夹角
    x1 = translated_trajectory(2, 1);
    y1 = translated_trajectory(2, 2);
    theta = atan2(y1, x1); % 角度
    
    % 构造旋转矩阵
    rotation_matrix = [cos(-theta), -sin(-theta); sin(-theta), cos(-theta)];
    
    % 旋转轨迹
    transformed_trajectory = (rotation_matrix * translated_trajectory')';
    
    % 显示原始轨迹和平移旋转后的轨迹
    figure;
    subplot(1, 2, 1);
    plot(trajectory(:, 1), trajectory(:, 2), 'b-o');
    title('原始轨迹');
    axis equal;
    grid on;
    
    subplot(1, 2, 2);
    plot(transformed_trajectory(:, 1), transformed_trajectory(:, 2), 'r-o');
    title('平移旋转后的轨迹');
    axis equal;
    grid on;
end
