classdef state_node < handle
    %STATE_NODE 此处显示有关此类的摘要
    %   此处显示详细说明
    
    properties
        h %深度
        V %价值
        N %访问次数
        id %节点号
        state %状态
        action %驾驶员模型根据语义动作生成的数值动作
        semantic_action %语义动作
        name %节点名字
        parent %父节点
        children %子节点
    end
    
    methods
        function obj = state_node(nid,name,parent,V,N,h,state,action,semantic_action)
            %STATE_NODE 构造此类的实例
            %   此处显示详细说明
            obj.h=h;
            obj.id=nid;
            obj.name=name;
            obj.parent=parent;
            obj.V=V;
            obj.N=N;
            obj.state=state;
            obj.action=action;
            obj.semantic_action=semantic_action;
        end
        
        function add_child(obj,node)
            %METHOD1 此处显示有关此方法的摘要
            %   此处显示详细说明
            obj.children=[obj.children,node];
        end
    end
end

