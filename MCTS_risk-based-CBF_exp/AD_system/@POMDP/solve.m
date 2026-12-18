function [control_seq,state_seq,semantic_control_seq]=solve(obj)
%SOLVE 此处显示有关此函数的摘要
%   此处显示详细说明

depth=1;

%% 策略评估
for i=1:obj.max_iteration  
    obj.simulate(obj.decision_making_tree.root,obj.decision_making_tree.max_depth,depth);
    obj.decision_making_tree.root.N=obj.decision_making_tree.root.N+1;
end

end

