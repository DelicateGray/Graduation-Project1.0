function output = vehicletrajectorypredictor(vehicleinput)
%% 轨迹预测模型。当历史轨迹不足深度学习模型的输入个数时，采用基于运动学的轨迹预测方法,否则采用基于深度学习的轨迹预测方法。
% P1用于自动驾驶规划系统，需要2.5秒的预测信息，P2用于决策系统，需要3秒的预测信息。
global vehicle_history_trajectory
global Reachable_Set
global ProbabilisticReachable_Set
global Predictive_Horizon
max_history_num = 40;
vehicle_num = 3;
N       = 60;
Ts      = 0.05;

obs1_X0   = vehicleinput(1);
obs1_Y0   = vehicleinput(2);
obs1_Vx   = vehicleinput(3);
obs1_Yaw0 = vehicleinput(4);
obs2_X0   = vehicleinput(5);
obs2_Y0   = vehicleinput(6);
obs2_Vx   = vehicleinput(7);
obs2_Yaw0 = vehicleinput(8);
obs3_X0   = vehicleinput(9);
obs3_Y0   = vehicleinput(10);
obs3_Vx   = vehicleinput(11);
obs3_Yaw0 = vehicleinput(12);
% obs4_X0   = vehicleinput(13);
% obs4_Y0   = vehicleinput(14);
% obs4_Vx   = vehicleinput(15);
% obs4_Yaw0 = vehicleinput(16);
% obs5_X0   = vehicleinput(17);
% obs5_Y0   = vehicleinput(18);
% obs5_Vx   = vehicleinput(19);
% obs5_Yaw0 = vehicleinput(20);
% obs6_X0   = vehicleinput(21);
% obs6_Y0   = vehicleinput(22);
% obs6_Vx   = vehicleinput(23);
% obs6_Yaw0 = vehicleinput(24);
% obs7_X0   = vehicleinput(25);
% obs7_Y0   = vehicleinput(26);
% obs7_Vx   = vehicleinput(27);
% obs7_Yaw0 = vehicleinput(28);

[history_trajectory]=history_trajectory_store(vehicleinput,vehicle_history_trajectory);
vehicle_history_trajectory = history_trajectory;

if history_trajectory.history_num < max_history_num
%% 基于运动学的轨迹预测。


X1=zeros(N+1,1);
Y1=zeros(N+1,1);

X2=zeros(N+1,1);
Y2=zeros(N+1,1);

X3=zeros(N+1,1);
Y3=zeros(N+1,1);

% X4=zeros(N+1,1);
% Y4=zeros(N+1,1);
% 
% X5=zeros(N+1,1);
% Y5=zeros(N+1,1);
% 
% X6=zeros(N+1,1);
% Y6=zeros(N+1,1);
% 
% X7=zeros(N+1,1);
% Y7=zeros(N+1,1);

X1_add=obs1_X0;
X2_add=obs2_X0;
X3_add=obs3_X0;
% X4_add=obs4_X0;
% X5_add=obs5_X0;
% X6_add=obs6_X0;
% X7_add=obs7_X0;


for i=1:N+1
    X1_add = X1_add+Ts*obs1_Vx*cos(obs1_Yaw0/180*pi);
    Y1(i)  = obs1_Y0;
    X2_add = X2_add+Ts*obs2_Vx*cos(obs2_Yaw0/180*pi);
    Y2(i)  = obs2_Y0;
    X3_add = X3_add+Ts*obs3_Vx*cos(obs3_Yaw0/180*pi);
    Y3(i)  = obs3_Y0;
%     X4_add = X4_add+Ts*obs4_Vx*cos(obs4_Yaw0/180*pi);
%     Y4(i)  = obs4_Y0;
%     X5_add = X5_add+Ts*obs5_Vx*cos(obs5_Yaw0/180*pi);
%     Y5(i)  = obs5_Y0;
%     X6_add = X6_add+Ts*obs6_Vx*cos(obs6_Yaw0/180*pi);
%     Y6(i)  = obs6_Y0;
%     X7_add = X7_add+Ts*obs7_Vx*cos(obs7_Yaw0/180*pi);
%     Y7(i)  = obs7_Y0;

    X1(i)  = X1_add;
    X2(i)  = X2_add;
    X3(i)  = X3_add;
%     X4(i)  = X4_add;
%     X5(i)  = X5_add;
%     X6(i)  = X6_add;
%     X7(i)  = X7_add;

end

% for i=1:N+1
%     Y1_uncertainty(i)  = Y1(i)+ProbabilisticReachable_Set(i,1);
%     Y2_uncertainty(i)  = Y2(i)+ProbabilisticReachable_Set(i,1);
% end

else
%% 基于深度学习模型的轨迹预测方法。
%存储的数据是50ms的间隔，而深度学习模型的输入格式是100ms的间隔，因此需要将原来40个50ms间隔的数据转换为20个100ms间隔的数据
for i=1:vehicle_num
    for j=1:20
        history_trajectory_100ms.vehicle(i).traj(j,1)=history_trajectory.vehicle(i).X0(2*j);
        history_trajectory_100ms.vehicle(i).traj(j,2)=history_trajectory.vehicle(i).Y0(2*j);
    end
end

for i=1:vehicle_num
    original_traj1 = reshape(history_trajectory_100ms.vehicle(i).traj,1,40);
    history_trajectory_100ms.vehicle(i).predicted_traj=LSTM_trajectory_predictor(original_traj1);
end
% 轨迹从100ms插值到50ms
[predicted_traj_50ms]=predicted_traj100msto50ms(history_trajectory_100ms);
% 提取2.5秒的预测轨迹
X1 = predicted_traj_50ms.vehicle(1).traj(1,1:61)';
Y1 = predicted_traj_50ms.vehicle(1).traj(2,1:61)';
X2 = predicted_traj_50ms.vehicle(2).traj(1,1:61)';
Y2 = predicted_traj_50ms.vehicle(2).traj(2,1:61)';
X3 = predicted_traj_50ms.vehicle(3).traj(1,1:61)';
Y3 = predicted_traj_50ms.vehicle(3).traj(2,1:61)';
% X4 = predicted_traj_50ms.vehicle(4).traj(1,1:61)';
% Y4 = predicted_traj_50ms.vehicle(4).traj(2,1:61)';
% X5 = predicted_traj_50ms.vehicle(5).traj(1,1:61)';
% Y5 = predicted_traj_50ms.vehicle(5).traj(2,1:61)';
% X6 = predicted_traj_50ms.vehicle(6).traj(1,1:61)';
% Y6 = predicted_traj_50ms.vehicle(6).traj(2,1:61)';
% X7 = predicted_traj_50ms.vehicle(7).traj(1,1:61)';
% Y7 = predicted_traj_50ms.vehicle(7).traj(2,1:61)';

end
%% 整合周围车辆的预测轨迹。
% P1             = reshape([X1(1:51,1),Y1(1:51,1),X2(1:51,1),Y2(1:51,1),X3(1:51,1),Y3(1:51,1),X4(1:51,1),Y4(1:51,1),X5(1:51,1),Y5(1:51,1),X6(1:51,1),Y6(1:51,1),X7(1:51,1),Y7(1:51,1)]',Predictive_Horizon*14+14,1);
P1             = reshape([X1(1:51,1),Y1(1:51,1),X2(1:51,1),Y2(1:51,1),X3(1:51,1),Y3(1:51,1)]',Predictive_Horizon*6+6,1);
% P2             = reshape([X1,Y1,X2,Y2,X3,Y3,X4,Y4,X5,Y5,X6,Y6,X7,Y7]',N*14+14,1);
P2             = reshape([X1,Y1,X2,Y2,X3,Y3]',N*6+6,1);
%P_uncertainty = reshape([X1,Y1_uncertainty',X2,Y2_uncertainty']',N*4+4,1);
output        = [P1;P2];
end

