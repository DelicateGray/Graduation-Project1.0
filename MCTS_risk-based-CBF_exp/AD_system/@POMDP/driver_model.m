function control_action = driver_model(obj,vehicle_state,semantic_action)
%DRIVER_MODEL 此处显示有关此函数的摘要
%   此处显示详细说明
preview_distance=15;
T=obj.ego_vehicle_info.predictive_resolution;

if semantic_action=="AL" %加速左转
    
    %更改期望速度
    target_speed=vehicle_state.vx + 5; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id + 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];


elseif semantic_action=="CL" %匀速左转

    %更改期望速度
    target_speed = vehicle_state.vx; 
    %更改期望车道
    target_line_id = obj.ego_vehicle_info.current_lane_id + 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="DL" %减速左转

    %更改期望速度
    target_speed = vehicle_state.vx - 5; 
    %更改期望车道
    target_line_id = obj.ego_vehicle_info.current_lane_id + 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action == "AK" %加速直行

    %更改期望速度
    target_speed=vehicle_state.vx+5; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="CK" %匀速直行

    %更改期望速度
    target_speed=vehicle_state.vx; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="DK" %减速直行

    %更改期望速度
    target_speed=vehicle_state.vx-5; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="AR" %加速右转
    %更改期望速度
    target_speed=vehicle_state.vx+5; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id - 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="CR" %匀速右转

    %更改期望速度
    target_speed=vehicle_state.vx; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id - 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

elseif semantic_action=="DR" %减速右转

    %更改期望速度
    target_speed=vehicle_state.vx-5; 
    %更改期望车道
    target_line_id=obj.ego_vehicle_info.current_lane_id - 1; 
    %根据期望车道生成参考线,+2为了延长参考线
    for i=1:obj.ego_vehicle_info.predictive_depth+2
        if target_line_id == 0
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
        elseif target_line_id == -1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=-3.5;
        elseif target_line_id == 1
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=3.5;
        else  %没有目标车道，继续保持前行
            vehicle_reference_line(i).s=vehicle_state.s+vehicle_state.vs*(i-1)*T;
            vehicle_reference_line(i).d=0;
            %print("no exit lane id");
        end
    end
    %PID速度控制器生成加速度
    accleration=PID_speed_controller(vehicle_state.vx,...
                                     target_speed);
    %纯跟踪算法横向控制器生成转角
    steer_angle=PurePursuit(vehicle_state,...
                            vehicle_reference_line,...
                            obj.ego_vehicle_info.body_parameters,...
                            preview_distance);
    control_action=[steer_angle,accleration];

else
    %print("no this semantic action exit");
end

end

