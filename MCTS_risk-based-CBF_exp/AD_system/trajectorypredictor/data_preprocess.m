function processed_traj = data_preprocess(original_traj)

processed_traj=struct;

start = [original_traj(1,1),original_traj(1,2)];
m = [1, 0, 0, 1, -start(1), -start(2)];

transformed_points = affine_transform(original_traj,m);
transformed_points_end = transformed_points(20,:);

if transformed_points_end(1) == 0 && transformed_points_end(2) == 0
    angle = 0.0;
elseif transformed_points_end(1) == 0
    if transformed_points_end(2) > 0
        angle = -90.0;
    else
        angle = 90.0;
    end
elseif transformed_points_end(2) == 0
    if transformed_points_end(1) > 0
        angle = 0.0;
    else
        angle = 180.0;
    end
else
    angle = rad2deg(atan(transformed_points_end(2) / transformed_points_end(1))); % 计算角度并转为度数
    if (transformed_points_end(1) > 0 && transformed_points_end(2) > 0) || (transformed_points_end(1) > 0 && transformed_points_end(2) < 0)
        angle = -angle;
    else
        angle = 180.0 - angle;
    end
end

rotated_points = rotate_geometry(transformed_points,angle);

translation = m;
rotation = angle;

processed_traj.traj = rotated_points;
processed_traj.translation = translation;
processed_traj.rotation = rotation;

[reference,traj]=get_relative_distance(processed_traj.traj);
processed_traj.traj = traj;
processed_traj.reference = reference;
end




function transformed_points = affine_transform(points, matrix)
    % affine_transform: 对二维点集进行仿射变换
    % 
    % 输入参数：
    %   points: N x 2 的点坐标矩阵，每行是 (x, y)
    %   matrix: 包含 [a, b, d, e, x_off, y_off] 的 1x6 仿射变换矩阵
    %
    % 输出参数：
    %   transformed_points: N x 2 的变换后点坐标矩阵
    
    % 确保输入矩阵格式正确
    
    % 构造完整的 3x3 仿射变换矩阵
    a = matrix(1); b = matrix(2); d = matrix(3);
    e = matrix(4); x_off = matrix(5); y_off = matrix(6);
    transform_matrix = [
        a, b, x_off;
        d, e, y_off;
        0, 0, 1
    ];
    
    % 将输入点转换为齐次坐标 (N x 3)
    num_points = size(points, 1);
    homogenous_points = [points, ones(num_points, 1)];  % (x, y, 1)
    
    % 应用仿射变换
    transformed_homogenous = (transform_matrix * homogenous_points')';  % 转置后计算
    
    % 转换为普通 2D 坐标 (x', y')
    transformed_points = transformed_homogenous(:, 1:2);

    
end

function rotated_points = rotate_geometry(points, angle, origin)
    % rotate_geometry: 对几何点集进行旋转变换
    %
    % 输入参数：
    %   points: N x 2 的点坐标矩阵，每行是 (x, y)
    %   angle: 旋转角度（以度为单位，逆时针为正）
    %   origin: 旋转中心点，1x2 的向量 [x, y]，默认是 [0, 0]
    %
    % 输出参数：
    %   rotated_points: 旋转后的点坐标矩阵，大小为 N x 2
    
    if nargin < 3
        origin = [0, 0]; % 默认旋转中心为原点
    end

    % 将角度转换为弧度
    theta = deg2rad(angle);

    % 构造旋转矩阵
    rotation_matrix = [
        cos(theta), -sin(theta);
        sin(theta), cos(theta)
    ];

    % 将点平移到旋转中心
    translated_points = points - origin;

    % 应用旋转
    rotated_translated_points = (rotation_matrix * translated_points')';

    % 将点平移回原始位置
    rotated_points = rotated_translated_points + origin;
end

function [reference,data] = get_relative_distance(data)
    % get_relative_distance: 将绝对坐标转换为相对坐标，并返回参考点
    %
    % 输入参数：
    %   data: 大小为 (num_tracks x seq_len x num_features) 的 3D 数组，距离为前两个特征

    %
    % 输出参数：
    %   reference: 大小为 (num_tracks x 2) 的矩阵，表示每条轨迹的参考点（起点）
    
    % 深拷贝 data 的第一个时间点的前两个特征 (x, y) 作为参考点
    reference = data(1, 1:2);


    % 根据 mode 确定轨迹长度
    traj_len=size(data);
    traj_len = traj_len(1);


    % 将绝对坐标转换为相对坐标
    for i = traj_len:-1:2
        data(i, 1:2) = data(i, 1:2) - data(i-1, 1:2);
    end
    data(1, :) = 0;  % 将第一个时间步的所有特征置为 0

    % 返回参考点
    reference = squeeze(reference); % 去掉多余维度，转换为 2D 矩阵
end






