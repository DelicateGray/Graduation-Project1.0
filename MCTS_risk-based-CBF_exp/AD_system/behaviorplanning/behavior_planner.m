function Decision_trajectory = behavior_planner(vehicle_info)
%% 蒙特卡洛树搜索进行自动驾驶决策，目前存在的问题：
% 评估直线行驶时可能会有右转的动作，导致前一时刻的直行价值变低，从而选择左转
% GPT回答：蒙特卡洛树搜索在进行模拟时，会考虑未来多个时刻的动作。如果算法预测到在直行之后的某个时刻会有
% 右转的动作（可能会引发风险或降低整体价值），那么直行这一动作的短期价值可能会因此被连带影响。
% 在这种情况下，直行动作的评估并不仅仅取决于当前时刻的状态，而是受到未来潜在动作（例如右转）的影响。
% 这会导致算法认为直行的潜在风险较高，从而在前一时刻选择避免直行，进而选择左转，尽管在实际驾驶中，直行可能是更合理的选择。
% 如果MCTS在评估过程中，对未来的右转动作赋予了较高的风险权重（例如认为在右转时可能会与其他车辆冲突或导致更大的延迟），则这一权重会影响前一时刻直行的价值评估，使得直行看起来不再是最优策略。

%% 解决办法：
% 目前基本无解，只能先排除这些工况，后续进行改进MCTS算法或者放弃MCTS。

global Reference;
global ego_vehicle_info;
global surrounding_vehicle_info
global vehicle_rough_trajectory
global semantic_control_seq
global Coordinate_trajectory
global last_action
global last_lane_id
global lane_is_changed
global lane_change_reach_1s


ego_vehicle_info=struct;
ego_vehicle_info.status.x=vehicle_info(1);
ego_vehicle_info.status.y=vehicle_info(2);
ego_vehicle_info.status.fai=vehicle_info(3);
ego_vehicle_info.status.vx=vehicle_info(4);
ego_vehicle_info.status.vy=vehicle_info(5);

ego_vehicle_info.predictive_time=3;  
ego_vehicle_info.predictive_resolution=0.5;
ego_vehicle_info.predictive_depth=ego_vehicle_info.predictive_time/ego_vehicle_info.predictive_resolution;

ego_vehicle_info=ego_vehicle_body_init(ego_vehicle_info);


state_width = 4;
prediction_steps = 61;
switch numel(vehicle_info)
    case 384
        num_sv = 3;
    case 888
        num_sv = 7;
    otherwise
        error('behavior_planner:InvalidInputSize', ...
            'Expected the 384-element or 888-element behavior planner input.');
end
state_end = 6 + state_width * num_sv;
surrounding_vehicle_state = reshape(vehicle_info(7:state_end), state_width, num_sv);
prediction = reshape(vehicle_info(state_end+1:end), 2*num_sv, prediction_steps);
active = any(surrounding_vehicle_state ~= 0, 1) | ...
    any(prediction(1:2:end,:) ~= 0 | prediction(2:2:end,:) ~= 0, 2).';
surrounding_vehicle_info=struct;
surrounding_vehicle_info.obj_num=num_sv;
for i=1:num_sv
    surrounding_vehicle_info.obj(i).status.x=surrounding_vehicle_state(1,i);
    surrounding_vehicle_info.obj(i).status.y=surrounding_vehicle_state(2,i);
    surrounding_vehicle_info.obj(i).status.vx=surrounding_vehicle_state(3,i);
    % 周车状态来自 PreScan，航向角采用度。Frenet 转换采用弧度。
    surrounding_vehicle_info.obj(i).status.fai=deg2rad(surrounding_vehicle_state(4,i));
    surrounding_vehicle_info.obj(i).status.vy=0;
    surrounding_vehicle_info.obj(i).index=i;
    surrounding_vehicle_info.obj(i).active=active(i);
end

%% 设定周围车辆的车身信息
for i=1:num_sv
    surrounding_vehicle_info.obj(i).body_parameters=[];
    surrounding_vehicle_info.obj(i)=surrounding_vehicle_body_init(surrounding_vehicle_info.obj(i));
end

%% 自车状态笛卡尔坐标系转换为Frenet坐标系
[s,d,vs,vd] = Coordinate2FrenetConverter(Reference',...
                                        ego_vehicle_info.status.x,...
                                        ego_vehicle_info.status.y,...
                                        ego_vehicle_info.status.fai,...
                                        ego_vehicle_info.status.vx);
ego_vehicle_info.status.s=s;
ego_vehicle_info.status.d=d;
ego_vehicle_info.status.vs=vs;
ego_vehicle_info.status.vd=vd;

% lane_id = 1 为左车道，-1为右车道
if (ego_vehicle_info.status.d >= -1.75) && (ego_vehicle_info.status.d <= 1.75)
    ego_vehicle_info.current_lane_id=0;
elseif (ego_vehicle_info.status.d >= 1.75) && (ego_vehicle_info.status.d <= 5.25)
    ego_vehicle_info.current_lane_id=1;
elseif (ego_vehicle_info.status.d >= -5.25) && (ego_vehicle_info.status.d <= -1.75)
    ego_vehicle_info.current_lane_id=-1;
else
    ego_vehicle_info.current_lane_id=sign(d);
end

%% 上一个时刻的语义动作作为下一个时刻root节点的动作
% 必须放在这里，不能放到最后。
if isempty(last_lane_id)
    last_action = "CK";
    lane_is_changed = 0;
    lane_change_reach_1s = 0;
elseif last_lane_id == ego_vehicle_info.current_lane_id
    last_action = semantic_control_seq(1);
    if lane_is_changed == 1
        lane_change_reach_1s = lane_change_reach_1s + 1;
        if lane_change_reach_1s == 4
            lane_is_changed = 0;
            lane_change_reach_1s = 0;
        else
            lane_is_changed = 1;
        end
    end
else
    last_action = "CK";
    lane_is_changed = 1; %换道完成标志，需要再隔一秒才能第二次换道。
end
last_lane_id = ego_vehicle_info.current_lane_id;


%% 周围车辆意图预测
%surrounding_vehicle_info = trajectory_predictor(surrounding_vehicle_info);


%% 周车状态笛卡尔坐标系转换为Frenet坐标系
for i=1:num_sv
    [s,d,vs,vd] = Coordinate2FrenetConverter(Reference',...
                             surrounding_vehicle_info.obj(i).status.x,...
                             surrounding_vehicle_info.obj(i).status.y,...
                             surrounding_vehicle_info.obj(i).status.fai,...
                             surrounding_vehicle_info.obj(i).status.vx);
    surrounding_vehicle_info.obj(i).status.s=s;
    surrounding_vehicle_info.obj(i).status.d=d;
    surrounding_vehicle_info.obj(i).status.vs=vs;
    surrounding_vehicle_info.obj(i).status.vd=vd;

    %判断当前车处于哪一个车道
    if (surrounding_vehicle_info.obj(i).status.d >= -1.75) && (surrounding_vehicle_info.obj(i).status.d <= 1.75)
        surrounding_vehicle_info.obj(i).current_lane_id=0;
    elseif (surrounding_vehicle_info.obj(i).status.d >= 1.75) && (surrounding_vehicle_info.obj(i).status.d <= 5.25)
        surrounding_vehicle_info.obj(i).current_lane_id=1;
    elseif (surrounding_vehicle_info.obj(i).status.d >= -5.25) && (surrounding_vehicle_info.obj(i).status.d <= -1.75)
        surrounding_vehicle_info.obj(i).current_lane_id=-1;
    else
        surrounding_vehicle_info.obj(i).current_lane_id=sign(d);
    end
end

%% 处理预测轨迹
surrounding_vehicle_info = predicted_traj_process(surrounding_vehicle_info,prediction(:));
% %% 周围车辆意图预测
% surrounding_vehicle_info = intention_predictor(surrounding_vehicle_info);
% 
% %% 前向仿真模型，根据意图获得粗略的行驶轨迹
% surrounding_vehicle_info = ForwardSimulationModel(surrounding_vehicle_info);

%% 自车行为规划，POMDP决策模型
[x_grid, y_grid, risk_map] = build_edrf_risk_map(ego_vehicle_info.status.x, ...
    prediction(1:2:end,:).', prediction(2:2:end,:).');
risk_at = griddedInterpolant({y_grid(:,1), x_grid(1,:)}, risk_map, 'linear', 'none');
[vehicle_rough_trajectory,semantic_control_seq] = ...
    POMDP_decision_making(surrounding_vehicle_info,ego_vehicle_info,last_action,risk_at);

%% 决策出的粗轨迹从frenet坐标系转换为笛卡尔坐标系
Coordinate_trajectory = Frenet2CoordinateConverter(Reference',vehicle_rough_trajectory);

%% 将决策的粗略轨迹进行贝塞尔曲线插值
Decision_trajectory = Bezier_interpolation(ego_vehicle_info.status,Coordinate_trajectory);

end
