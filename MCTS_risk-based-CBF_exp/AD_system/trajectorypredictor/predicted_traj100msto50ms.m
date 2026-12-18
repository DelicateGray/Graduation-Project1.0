function [predicted_traj_50ms]=predicted_traj100msto50ms(history_trajectory_100ms)
t=[1:2:62];
t1=[1:62];
vehicle_num = 3;
for i=1:vehicle_num
currect_position=history_trajectory_100ms.vehicle(i).traj(20,:);
Interpolation_X=[currect_position(1,1);history_trajectory_100ms.vehicle(i).predicted_traj(:,1)];
Interpolation_Y=[currect_position(1,2);history_trajectory_100ms.vehicle(i).predicted_traj(:,2)];
predicted_traj_50ms_X = interp1(t,Interpolation_X,t1,'linear','extrap');
predicted_traj_50ms_Y = interp1(t,Interpolation_Y,t1,'linear','extrap');
predicted_traj_50ms_X = predicted_traj_50ms_X(2:62);
predicted_traj_50ms_Y = predicted_traj_50ms_Y(2:62);
predicted_traj_50ms.vehicle(i).traj = [predicted_traj_50ms_X;predicted_traj_50ms_Y];
end







end

