function [leftBoundary, rightBoundary] = calculateBoundaries(centerline, roadWidth)
    % 输入参数：
    % centerline: 道路中心线的坐标，形状为[N, 2]的矩阵，每行表示一个坐标点的(x, y)值
    % roadWidth: 道路宽度，标量值，表示道路的宽度
    
    % 计算中心线长度
    centerlineLength = size(centerline, 1);
    
    % 创建左侧和右侧边界线的坐标矩阵
    leftBoundary = zeros(centerlineLength, 2);
    rightBoundary = zeros(centerlineLength, 2);
    
    % 遍历中心线的每个坐标点
    for i = 1:centerlineLength
        % 获取当前中心线点的坐标
        currentPoint = centerline(i, :);
        
        % 计算当前点的切线向量
        if i == 1
            % 对于第一个点，使用第二个点计算切线向量
            nextPoint = centerline(i+1, :);
            tangentVector = nextPoint - currentPoint;
        elseif i == centerlineLength
            % 对于最后一个点，使用倒数第二个点计算切线向量
            prevPoint = centerline(i-1, :);
            tangentVector = currentPoint - prevPoint;
        else
            % 其他情况，使用前后两个点计算切线向量
            prevPoint = centerline(i-1, :);
            nextPoint = centerline(i+1, :);
            tangentVector = nextPoint - prevPoint;
        end
        
        % 归一化切线向量
        tangentVector = tangentVector / norm(tangentVector);
        
        % 计算法线向量（逆时针旋转90度）
        normalVector = [-tangentVector(2), tangentVector(1)];
        
        % 归一化法线向量
        normalVector = normalVector / norm(normalVector);
        
        % 计算左侧和右侧边界线的坐标
        leftBoundary(i, :) = currentPoint + roadWidth/2 * normalVector;
        rightBoundary(i, :) = currentPoint - roadWidth/2 * normalVector;
    end
end