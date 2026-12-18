function obj_vehicle_info = intention_predictor(obj_vehicle_info)
%intention_predictor 周围车辆意图识别
%   此处显示详细说明

%% 预测时间为3秒，分辨率为500毫秒
obj_vehicle_info.predictive_time=3;  
obj_vehicle_info.predictive_resolution=0.5;
obj_vehicle_info.predictive_depth=obj_vehicle_info.predictive_time/obj_vehicle_info.predictive_resolution;
%% 需要补充意图识别算法，目前先假设都直行。
num_obj_vehicle=obj_vehicle_info.obj_num;
for i=1:num_obj_vehicle
    for j=1:obj_vehicle_info.predictive_depth
        obj_vehicle_info.obj(i).intention(j)=0;
        obj_vehicle_info.obj(i).target_lane_id(j)=obj_vehicle_info.obj(i).current_lane_id;
        if j==obj_vehicle_info.predictive_depth  % 参考线延长，防止开环前向模拟超出参考线边界，延长的时域意图为最后一个时域的意图。
            obj_vehicle_info.obj(i).intention(j+1)=0;
            obj_vehicle_info.obj(i).intention(j+2)=0;
            obj_vehicle_info.obj(i).target_lane_id(j+1)=obj_vehicle_info.obj(i).current_lane_id;
            obj_vehicle_info.obj(i).target_lane_id(j+2)=obj_vehicle_info.obj(i).current_lane_id;
        end
    end
end

end

