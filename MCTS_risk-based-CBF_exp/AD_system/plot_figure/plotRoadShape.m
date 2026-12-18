function plotRoadShape(centerline, leftBoundary, rightBoundary)
    % 输入参数：
    % centerline: 道路中心线的坐标，形状为[N, 2]的矩阵，每行表示一个坐标点的(x, y)值
    % leftBoundary: 道路左侧边界线的坐标，形状为[N, 2]的矩阵，每行表示一个坐标点的(x, y)值
    % rightBoundary: 道路右侧边界线的坐标，形状为[N, 2]的矩阵，每行表示一个坐标点的(x, y)值
    
    % 绘制道路中心线
    plot(centerline(:, 1), centerline(:, 2), 'k--')
    hold on
    
    % 绘制道路边界线
    plot(leftBoundary(:, 1), leftBoundary(:, 2), 'r')
    plot(rightBoundary(:, 1), rightBoundary(:, 2), 'b')
    
    % 设置坐标轴范围
    axis equal
end