classdef POMDP < handle
    %MODEL 此处显示有关此类的摘要
    %   此处显示详细说明
    
    properties
        Ts;  %采样时间
        name;  %模型名字
        max_iteration;  %最大迭代次数
        Action;
        Action_number;
        ego_vehicle_info;
        surrounding_vehicle_info;
        decision_making_tree;
        desired_speed;
        discount_factor;
        risk_at;
    end

    methods 
        function obj = POMDP(ego_vehicle,surrounding_vehicle,risk_at)
            %MODEL 构造此类的实例
            %   此处显示详细说明
            obj.name = "vehicle decision making model";
            obj.Action=["AK","CK","DK","AL","CL","DL","AR","CR","DR"];
            obj.Action_number=size(obj.Action,2);
            obj.ego_vehicle_info=ego_vehicle;
            obj.surrounding_vehicle_info=surrounding_vehicle;
            if nargin >= 3
                obj.risk_at = risk_at;
            end
        end

        set_sample_time(obj,Ts);
        next_state=transfer_model(obj,state,action);
        cost=reward_function(obj,state,last_semantic_action,next_state,next_control_action,depth);
        solve(obj);
        [control_seq,state_seq,semantic_control_seq]=action_selector(obj);
        add_configs(obj,ego_vehicle_status,surrounding_vehicle_info,last_action);
        R=simulate(obj,state,max_depth,depth);
        R=rollout(obj,state,last_semantic_action,max_depth,depth,parent);
        control_action=driver_model(obj,vehicle_state,semantic_action);
        is_available=action_evaluation(obj,vehicle_state,semantic_action);
        [Lateral_actions,Longitudinal_actions] = action_separation(obj,semantic_action);
    end
end

