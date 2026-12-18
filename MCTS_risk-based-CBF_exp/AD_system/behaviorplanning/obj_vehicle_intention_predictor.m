function surrounding_vehicle_rough_trajectory = obj_vehicle_intention_predictor(surrounding_vehicle_state)
%OBJ_VEHICLE_CC 此处显示有关此函数的摘要
%   此处显示详细说明

global Reference;
num_svs = 3;
num_sv  = size(surrounding_vehicle_state)/num_svs;
num_sv  = num_sv(1);
surrounding_vehicle_info=struct;
surrounding_vehicle_info.obj_num=num_sv;
for i=1:num_sv
    surrounding_vehicle_info.obj(i).x=surrounding_vehicle_state(3*(i-1)+1);
    surrounding_vehicle_info.obj(i).y=surrounding_vehicle_state(3*(i-1)+2);
    surrounding_vehicle_info.obj(i).vx=10;
    surrounding_vehicle_info.obj(i).vy=0;
end

%% 笛卡尔坐标系转换Frenet坐标系
for i=1:num_sv
    [s,d,vs,vd] = FrenetCoordinateConverter(Reference',...
                                            surrounding_vehicle_info.obj(i).x,...
                                            surrounding_vehicle_info.obj(i).y,...
                                            surrounding_vehicle_info.obj(i).vx,...
                                            surrounding_vehicle_info.obj(i).vy);
    surrounding_vehicle_info.obj(i).s=s;
    surrounding_vehicle_info.obj(i).d=d;
    surrounding_vehicle_info.obj(i).vs=vs;
    surrounding_vehicle_info.obj(i).vd=vd;

    %判断当前车处于哪一个车道
    if (surrounding_vehicle_info.obj(i).d >= -1.75) && (surrounding_vehicle_info.obj(i).d <= 1.75)
        surrounding_vehicle_info.obj(i).current_lane_id=0;
    elseif (surrounding_vehicle_info.obj(i).d >= 1.75) && (surrounding_vehicle_info.obj(i).d <= 5.25)
        surrounding_vehicle_info.obj(i).current_lane_id=1;
    elseif (surrounding_vehicle_info.obj(i).d >= -5.25) && (surrounding_vehicle_info.obj(i).d <= -1.75)
        surrounding_vehicle_info.obj(i).current_lane_id=2;
    else
        print("There's no such lane here.");
    end
end

%% 周围车辆意图预测
surrounding_vehicle_info=intention_predictor(surrounding_vehicle_info);

%% 前向仿真模型，根据意图获得粗略的行驶轨迹
surrounding_vehicle_info=ForwardSimulationModel(surrounding_vehicle_info);


surrounding_vehicle_rough_trajectory=0;
end

