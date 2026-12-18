classdef state_tree < handle
    %STATE_TREE 此处显示有关此类的摘要
    %   此处显示详细说明
    
    properties
        root %根节点
        max_depth %树最大深度
        nodes %节点
        nid
        counter
    end
    
    methods
        function obj = state_tree(state,max_depth,last_action)
            %STATE_TREE 构造此类的实例
            %   此处显示详细说明
            obj.nid=0;
            root_name="root";
            root_parent=[];
            root_action=[];
            root_semantic_action=[];
            root_V=0;
            root_N=0;
            root_h=1;
            obj.root = obj.add_state_node(state,root_action,last_action,...
                                            obj.nid,root_name,root_parent,root_V,...
                                                root_N,root_h); %root节点的起始动作是上一时刻的动作
            obj.max_depth = max_depth;
            obj.counter=1;
        end
        
        function node=add_state_node(obj,state,action,semantic_action,nid,name,parent,V,N,h)
            %METHOD1 此处显示有关此方法的摘要
            %   此处显示详细说明

            node=state_node(nid,name,parent,V,N,h,state,action,semantic_action);

            if isempty(parent)
                obj.root=node;
                return
            end

            parent.add_child(node);
            obj.nodes=[obj.nodes,node];
            obj.nid=nid;
        end

    end
end

