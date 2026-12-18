function selected_node = UCB_choice(children_node,semantic_action)
%UCB_CHOICE 此处显示有关此函数的摘要
%   此处显示详细说明
c=2;

children_num = size(children_node);

children_num = children_num(2);

for i=1:children_num
    if children_node(i).N == 0
        UCB(i) = inf;
        continue;
    end
    % if children_node(i).parent.N == 0
    %     UCB(i) = 0;
    %     continue;
    % end
    UCB(i)=children_node(i).V + c * sqrt(log(children_node(i).parent.N)/children_node(i).N);
end

%% 判断子节点中的孩子是否都没有访问过，如果都没有被访问过，选取与上一次的动作相同的节点。
% if all(isinf(UCB))
%     for i=1:children_num
%         if children_node(i).semantic_action == semantic_action
%             select_node_index = i;
%             break;
%         end
%     end
%     selected_node=children_node(select_node_index);
% 
% else
%     [max_value,max_index] = max(UCB);
%     selected_node=children_node(max_index);
% end


[max_value,max_index] = max(UCB);
selected_node=children_node(max_index);

end

