function [abs_traj] = data_postprocess(output_traj,input_traj_info)
%DATA_POSTPROCESS 此处显示有关此函数的摘要
%   此处显示详细说明
rotation=input_traj_info.rotation;
reference=input_traj_info.reference;
translation=input_traj_info.translation;
input_traj = input_traj_info.traj;

obs_len = size(input_traj);
obs_len = obs_len(1);

pred_len = size(output_traj);
pred_len = pred_len(1);

%% 还原相对距离
% 将参考点赋值为 input_ 的第一个时间点
input_traj(1, 1:2) = reference;

% 累加相对坐标，计算 input_ 的绝对坐标
for i = 2:obs_len
    input_traj(i, 1:2) = input_traj(i, 1:2) + input_traj(i-1, 1:2);
end

% 将 input_ 的最后一个时间点与 output 的第一个时间点相加
output_traj(1, 1:2) = output_traj(1, 1:2) + input_traj(end, 1:2);

% 累加相对坐标，计算 output 的绝对坐标
for i = 2:pred_len
    output_traj(i, 1:2) = output_traj(i, 1:2) + output_traj(i-1, 1:2);
end

%% 反归一化

rotated_traj = rotate_geometry(output_traj,-rotation);
M_inv=[1, 0, 0, 1, -translation(5), -translation(6)];
transformed_traj=affine_transform(rotated_traj,M_inv);



abs_traj = transformed_traj;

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
    if size(matrix, 2) ~= 6
        error('仿射变换矩阵必须是 1x6 向量');
    end
    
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
