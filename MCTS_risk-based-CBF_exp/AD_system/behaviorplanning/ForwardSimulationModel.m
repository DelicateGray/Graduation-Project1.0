function [surroundingvehicleinfo] = ForwardSimulationModel(surroundingvehicleinfo)
%FORWARDSIMULATIONMODEL 此处显示有关此函数的摘要
%   此处显示详细说明

%% 设置前向仿真参数
preview_distance=10; %目前预瞄距离必须小于参考线间隔，开环预测时可能超出参考线长度，后续需要将参考线延长。

for i=1:surroundingvehicleinfo.obj_num
    surroundingvehicleinfo.obj(i).ForwardSimulation.method="pure_pursuit";
    surroundingvehicleinfo.obj(i).ForwardSimulation.preview_distance=preview_distance;
    surroundingvehicleinfo.obj(i).ForwardSimulation.reference_line=FS_reference_line(surroundingvehicleinfo.obj(i));
end

%% 开环前向模拟，先假设周围车辆的纵向速度不变，只采用纯跟踪算法进行横向控制。
for i=1:surroundingvehicleinfo.obj_num
    surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(1)=surroundingvehicleinfo.obj(i).status;
    for j=1:surroundingvehicleinfo.predictive_depth
        if j==1
            control_action=PurePursuit(surroundingvehicleinfo.obj(i).status,...
                                   surroundingvehicleinfo.obj(i).ForwardSimulation.reference_line,...
                                   surroundingvehicleinfo.obj(i).body_parameters,...
                                   surroundingvehicleinfo.obj(i).ForwardSimulation.preview_distance);%驾驶员模型
            surroundingvehicleinfo.obj(i).ForwardSimulation.control_action(j)=control_action;
            vehicle_next_status=ForwardSimulation(surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(j),...
                                              surroundingvehicleinfo.obj(i).ForwardSimulation.control_action(j),...
                                              surroundingvehicleinfo.obj(i).body_parameters);%运动学模型
            surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(j)=vehicle_next_status;

        else
            control_action=PurePursuit(surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(j-1),...
                                   surroundingvehicleinfo.obj(i).ForwardSimulation.reference_line,...
                                   surroundingvehicleinfo.obj(i).body_parameters,...
                                   surroundingvehicleinfo.obj(i).ForwardSimulation.preview_distance);%驾驶员模型
            surroundingvehicleinfo.obj(i).ForwardSimulation.control_action(j)=control_action;
            vehicle_next_status=ForwardSimulation(surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(j-1),...
                                              surroundingvehicleinfo.obj(i).ForwardSimulation.control_action(j-1),...
                                              surroundingvehicleinfo.obj(i).body_parameters);%运动学模型
            surroundingvehicleinfo.obj(i).ForwardSimulation.vehicle_status(j)=vehicle_next_status;
        end

    end
end


end

