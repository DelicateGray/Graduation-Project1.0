function [Lateral_actions,Longitudinal_actions] = action_separation(obj,semantic_action)
%action_Separation 将语义动作分为横向动作和纵向动作
%   SemanticAction 语义动作
%   Lateral_actions 侧向动作  Longitudinal_actions 纵向动作

if semantic_action=="AL" %加速左转
    Lateral_actions = "Left";
    Longitudinal_actions = "Acceleration";

elseif semantic_action=="CL" %匀速左转
    Lateral_actions = "Left";
    Longitudinal_actions = "Constant";

elseif semantic_action=="DL" %减速左转
    Lateral_actions = "Left";
    Longitudinal_actions = "Deceleration";

elseif semantic_action=="AK" %加速直行
    Lateral_actions = "Keep";
    Longitudinal_actions = "Acceleration";

elseif semantic_action=="CK" %匀速直行
    Lateral_actions = "Keep";
    Longitudinal_actions = "Constant";

elseif semantic_action=="DK" %减速直行
    Lateral_actions = "Keep";
    Longitudinal_actions = "Deceleration";

elseif semantic_action=="AR" %加速右转
    Lateral_actions = "Right";
    Longitudinal_actions = "Acceleration";

elseif semantic_action=="CR" %匀速右转
    Lateral_actions = "Right";
    Longitudinal_actions = "Constant";

elseif semantic_action=="DR" %减速右转
    Lateral_actions = "Right";
    Longitudinal_actions = "Deceleration";   
else
    Lateral_actions = [];
    Longitudinal_actions = [];
    print("no such semantic_action");
end

