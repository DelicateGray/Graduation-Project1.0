function vehicle_reference_line = FS_reference_line(vehicle_info)
%FS_REFERENCE_LINE 此处显示有关此函数的摘要
%   此处显示详细说明
T=0.5;

reference_line_length=size(vehicle_info.target_lane_id);
reference_line_length=reference_line_length(2);

for i=1:reference_line_length
    if vehicle_info.target_lane_id(i)==0 %中间车道
        vehicle_reference_line(i).s=vehicle_info.status.s+vehicle_info.status.vs*(i-1)*T;
        vehicle_reference_line(i).d=0;
    elseif vehicle_info.target_lane_id(i)==1 %左车道
        vehicle_reference_line(i).s=vehicle_info.status.s+vehicle_info.status.vs*(i-1)*T;
        vehicle_reference_line(i).d=3.5;
    elseif vehicle_info.target_lane_id(i)==-1 %右车道
        vehicle_reference_line(i).s=vehicle_info.status.s+vehicle_info.status.vs*(i-1)*T;
        vehicle_reference_line(i).d=-3.5;
    else
        vehicle_reference_line(i).s=vehicle_info.status.s+vehicle_info.status.vs*(i-1)*T;
        vehicle_reference_line(i).d=0;
        %print("have no exit reference line!");
    end
end

end

