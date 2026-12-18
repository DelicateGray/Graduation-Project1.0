function [surrounding_vehicle_info] = predicted_traj_process(surrounding_vehicle_info,surrounding_vehicle_predicted_traj)
global Reference;
predicted_traj_length = 61;
DM_predicted_traj_length = 6;
stride = 2 * surrounding_vehicle_info.obj_num;

%% 预测时间为3秒，分辨率为500毫秒
surrounding_vehicle_info.predictive_time=3;  
surrounding_vehicle_info.predictive_resolution=0.5;
surrounding_vehicle_info.predictive_depth=surrounding_vehicle_info.predictive_time/surrounding_vehicle_info.predictive_resolution;

for i=1:surrounding_vehicle_info.obj_num
    for j=1:predicted_traj_length
        surrounding_vehicle_info.obj(i).predicted_traj.X(j) = surrounding_vehicle_predicted_traj((j-1)*stride+2*i-1);
        surrounding_vehicle_info.obj(i).predicted_traj.Y(j) = surrounding_vehicle_predicted_traj((j-1)*stride+2*i);
    end
end
for i=1:surrounding_vehicle_info.obj_num
    [v, yaw] = traj2velyaw(surrounding_vehicle_info.obj(i).predicted_traj.X,...
                            surrounding_vehicle_info.obj(i).predicted_traj.Y,0.05);
            surrounding_vehicle_info.obj(i).predicted_traj.v = v';
            surrounding_vehicle_info.obj(i).predicted_traj.fai = yaw';
end
for i=1:surrounding_vehicle_info.obj_num
    for j=1:DM_predicted_traj_length
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).x = surrounding_vehicle_info.obj(i).predicted_traj.X(10*j);
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).y = surrounding_vehicle_info.obj(i).predicted_traj.Y(10*j);
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).vx = surrounding_vehicle_info.obj(i).predicted_traj.v(10*j);
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).fai = surrounding_vehicle_info.obj(i).predicted_traj.fai(10*j);
    end
end

for i=1:surrounding_vehicle_info.obj_num
    for j=1:DM_predicted_traj_length
        [s,d,vs,vd] = Coordinate2FrenetConverter(Reference',...
                         surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).x,...
                         surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).y,...
                         surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).fai,...
                         surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).vx);
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).s=s;
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).d=d;
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).vs=vs;
        surrounding_vehicle_info.obj(i).ForwardSimulation.vehicle_status(j).vd=vd;
    end
end

end


function [v, yaw] = traj2velyaw(X, Y, dt)
% 根据轨迹 X, Y 计算每一时刻的速度和横摆角
%
% 输入:
%   X  - 轨迹的 x 坐标 (1×N 或 N×1)
%   Y  - 轨迹的 y 坐标 (1×N 或 N×1)
%   dt - 采样时间间隔 (标量)
%
% 输出:
%   v    - 每一时刻的速度大小 (N×1)
%   yaw  - 每一时刻的横摆角 (弧度，范围 [-pi, pi])

    % 确保列向量
    X = X(:);
    Y = Y(:);
    N = length(X);

    % 差分求速度分量
    dX = diff(X) / dt;
    dY = diff(Y) / dt;

    % 补齐长度 (在首位补 NaN 或 0，这里用前向复制)
    dX = [dX(1); dX];
    dY = [dY(1); dY];

    % 速度大小
    v = sqrt(dX.^2 + dY.^2);

    % 横摆角（航向角）
    yaw = atan2(dY, dX);  % [-pi, pi]

end

