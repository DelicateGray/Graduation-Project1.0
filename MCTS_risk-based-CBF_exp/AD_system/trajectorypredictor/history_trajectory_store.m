function [history_trajectory] = history_trajectory_store(vehicleinput,history_trajectory_pre)
%  储存周围车辆的历史轨迹
% 输入参数：vehicleinput：当前时刻的状态输入，history_trajectory_pre：上一个时刻储存的历史轨迹。
% 输出参数：history_trajectory：更新的历史轨迹，history_num：历史轨迹的个数。
vehicle_num = 3;
max_history_trajectory = 40;

if isempty(history_trajectory_pre)
    for i=1:vehicle_num
        history_trajectory.vehicle(i).X0   = vehicleinput((i-1)*4+1);
        history_trajectory.vehicle(i).Y0   = vehicleinput((i-1)*4+2);
        history_trajectory.vehicle(i).Vx   = vehicleinput((i-1)*4+3);
        history_trajectory.vehicle(i).Yaw0 = vehicleinput((i-1)*4+4);
    end
    history_trajectory.history_num = 0;
else
    for i=1:vehicle_num
        if history_trajectory_pre.history_num == 0
        history_trajectory.vehicle(i).X0   = vehicleinput((i-1)*4+1);
        history_trajectory.vehicle(i).Y0   = vehicleinput((i-1)*4+2);
        history_trajectory.vehicle(i).Vx   = vehicleinput((i-1)*4+3);
        history_trajectory.vehicle(i).Yaw0 = vehicleinput((i-1)*4+4);
        elseif history_trajectory_pre.history_num == max_history_trajectory
        history_trajectory.vehicle(i).X0(1:max_history_trajectory-1) = history_trajectory_pre.vehicle(i).X0(2:max_history_trajectory);
        history_trajectory.vehicle(i).Y0(1:max_history_trajectory-1) = history_trajectory_pre.vehicle(i).Y0(2:max_history_trajectory);
        history_trajectory.vehicle(i).Vx(1:max_history_trajectory-1) = history_trajectory_pre.vehicle(i).Vx(2:max_history_trajectory);
        history_trajectory.vehicle(i).Yaw0(1:max_history_trajectory-1) = history_trajectory_pre.vehicle(i).Yaw0(2:max_history_trajectory);
        history_trajectory.vehicle(i).X0(max_history_trajectory) = vehicleinput((i-1)*4+1);
        history_trajectory.vehicle(i).Y0(max_history_trajectory) = vehicleinput((i-1)*4+2);
        history_trajectory.vehicle(i).Vx(max_history_trajectory) = vehicleinput((i-1)*4+3);
        history_trajectory.vehicle(i).Yaw0(max_history_trajectory) = vehicleinput((i-1)*4+4);
        else
        history_trajectory.vehicle(i).X0   = [history_trajectory_pre.vehicle(i).X0,vehicleinput((i-1)*4+1)];
        history_trajectory.vehicle(i).Y0   = [history_trajectory_pre.vehicle(i).Y0,vehicleinput((i-1)*4+2)];
        history_trajectory.vehicle(i).Vx   = [history_trajectory_pre.vehicle(i).Vx,vehicleinput((i-1)*4+3)];
        history_trajectory.vehicle(i).Yaw0 = [history_trajectory_pre.vehicle(i).Yaw0,vehicleinput((i-1)*4+4)];
        end
    end

    history_trajectory.history_num = size(history_trajectory.vehicle(1).X0);
    history_trajectory.history_num = history_trajectory.history_num(2);
end

end

