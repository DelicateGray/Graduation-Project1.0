function [Decision_trajectory]=Bezier_interpolation(vehicle_status,Coordinate_trajectory)

rough_trajectory_X=[vehicle_status.x];
rough_trajectory_Y=[vehicle_status.y];
rough_trajectory_fai=[vehicle_status.fai];
rough_trajectory_Vx=[vehicle_status.vx];

rough_trajectory_X=[rough_trajectory_X;Coordinate_trajectory(:,1)];
rough_trajectory_Y=[rough_trajectory_Y;Coordinate_trajectory(:,2)];
rough_trajectory_fai=[rough_trajectory_fai;Coordinate_trajectory(:,3)];
rough_trajectory_Vx=[rough_trajectory_Vx;Coordinate_trajectory(:,4)];


%% 贝塞尔曲线拟合
% 定义控制点
control_points = [rough_trajectory_X(1), rough_trajectory_Y(1),rough_trajectory_fai(1),rough_trajectory_Vx(1);...
                    rough_trajectory_X(2), rough_trajectory_Y(2),rough_trajectory_fai(2),rough_trajectory_Vx(2);...
                    rough_trajectory_X(3), rough_trajectory_Y(3),rough_trajectory_fai(3),rough_trajectory_Vx(3);...
                    rough_trajectory_X(4), rough_trajectory_Y(4),rough_trajectory_fai(4),rough_trajectory_Vx(4);...
                    rough_trajectory_X(5), rough_trajectory_Y(5),rough_trajectory_fai(5),rough_trajectory_Vx(5);...
                    rough_trajectory_X(6), rough_trajectory_Y(6),rough_trajectory_fai(6),rough_trajectory_Vx(6);...
                    rough_trajectory_X(7), rough_trajectory_Y(7),rough_trajectory_fai(7),rough_trajectory_Vx(7)];

% 定义贝塞尔曲线点的数量
num_points = 60;
t = linspace(0, 1, num_points);

% 贝塞尔曲线公式
n = 6; % 五阶
curve_points = zeros(num_points, 4);

for i = 0:n
    binomial_coeff = nchoosek(n, i);
    bernstein_poly = binomial_coeff * (1-t).^(n-i) .* t.^i;
    curve_points = curve_points + bernstein_poly' * control_points(i+1, :);
end

Decision_trajectory=curve_points;


end
