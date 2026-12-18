function surrounding_vehicle_info = surrounding_vehicle_body_init(surrounding_vehicle_info)
%SURROUNDING_VEHICLE_BODY_INIT 设定周围车辆的车身参数
%   此处显示详细说明

L=1.6;  %车轮轴距
m=1324;  %车身质量
Lf=1.61;  %质心到前轴距离
Lr=1.05;  %质心到后轴距离

surrounding_vehicle_info.body_parameters.L=L;
surrounding_vehicle_info.body_parameters.m=m;
surrounding_vehicle_info.body_parameters.Lf=Lf;
surrounding_vehicle_info.body_parameters.Lr=Lr;
end

