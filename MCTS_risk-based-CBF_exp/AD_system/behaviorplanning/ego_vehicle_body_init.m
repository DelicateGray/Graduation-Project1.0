function ego_vehicle_info = ego_vehicle_body_init(ego_vehicle_info)


L=1.6;  %车轮轴距
m=1324;  %车身质量
Lf=1.61;  %质心到前轴距离
Lr=1.05;  %质心到后轴距离

ego_vehicle_info.body_parameters.L=L;
ego_vehicle_info.body_parameters.m=m;
ego_vehicle_info.body_parameters.Lf=Lf;
ego_vehicle_info.body_parameters.Lr=Lr;
end

