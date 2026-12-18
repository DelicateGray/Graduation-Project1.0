classdef LSTMCell
    properties
        % 权重和偏置
        Wf_h, Wi_h, Wc_h, Wo_h;  % 忘记门、输入门、候选状态、输出门的权重
        bf_h, bi_h, bc_h, bo_h;  % 忘记门、输入门、候选状态、输出门的偏置
        Wf_i, Wi_i, Wc_i, Wo_i;  % 忘记门、输入门、候选状态、输出门的权重
        bf_i, bi_i, bc_i, bo_i;  % 忘记门、输入门、候选状态、输出门的偏置
        h_prev;  % 上一时刻的隐藏状态 h(t-1)
        c_prev;  % 上一时刻的单元状态 c(t-1)
    end
    
    methods
        % 构造函数：初始化 LSTM 单元的权重和偏置
        function obj = LSTMCell(input_size, hidden_size, LSTMCell_info)
            % 输入大小和隐藏大小（单元数目）
            obj.Wi_h = LSTMCell_info.hh_weight(0*hidden_size+1:hidden_size,:);  % 输入门权重
            obj.Wf_h = LSTMCell_info.hh_weight(1*hidden_size+1:1*hidden_size+hidden_size,:);  % 忘记门权重
            obj.Wc_h = LSTMCell_info.hh_weight(2*hidden_size+1:2*hidden_size+hidden_size,:);  % 候选状态权重
            obj.Wo_h = LSTMCell_info.hh_weight(3*hidden_size+1:3*hidden_size+hidden_size,:);  % 输出门权重

            obj.Wi_i = LSTMCell_info.ih_weight(0*hidden_size+1:hidden_size,:);  % 输入门权重
            obj.Wf_i = LSTMCell_info.ih_weight(1*hidden_size+1:1*hidden_size+hidden_size,:);  % 忘记门权重
            obj.Wc_i = LSTMCell_info.ih_weight(2*hidden_size+1:2*hidden_size+hidden_size,:);  % 候选状态权重
            obj.Wo_i = LSTMCell_info.ih_weight(3*hidden_size+1:3*hidden_size+hidden_size,:);  % 输出门权重           
            
            % 偏置初始化为零
            obj.bi_h = LSTMCell_info.hh_bias(0*hidden_size+1:hidden_size);
            obj.bf_h = LSTMCell_info.hh_bias(1*hidden_size+1:1*hidden_size+hidden_size);
            obj.bc_h = LSTMCell_info.hh_bias(2*hidden_size+1:2*hidden_size+hidden_size);
            obj.bo_h = LSTMCell_info.hh_bias(3*hidden_size+1:3*hidden_size+hidden_size);
            
            % 偏置初始化为零
            obj.bi_i = LSTMCell_info.ih_bias(0*hidden_size+1:hidden_size);
            obj.bf_i = LSTMCell_info.ih_bias(1*hidden_size+1:1*hidden_size+hidden_size);
            obj.bc_i = LSTMCell_info.ih_bias(2*hidden_size+1:2*hidden_size+hidden_size);
            obj.bo_i = LSTMCell_info.ih_bias(3*hidden_size+1:3*hidden_size+hidden_size);

        end
        
        % 前向传播函数：计算一个时间步的输出
        function [h_next, c_next] = forward(obj, x, hidden)
            % x: 当前时刻的输入，大小为 (input_size, 1)
            % h: 当前时刻的隐藏状态，大小为 (hidden_size, 1)
            % c: 当前时刻的单元状态，大小为 (hidden_size, 1)
            
            h = hidden(:,1);
            c = hidden(:,2);
            % 计算忘记门、输入门、候选状态、输出门
            
            f = sigmoid(obj.Wf_h * h + obj.bf_h + obj.Wf_i * x + obj.bf_i);  % 忘记门
            i = sigmoid(obj.Wi_h * h + obj.bi_h + obj.Wi_i * x + obj.bi_i);  % 输入门
            c_tilda = tanh(obj.Wc_h * h + obj.bc_h + obj.Wc_i * x + obj.bc_i);
            o = sigmoid(obj.Wo_h * h + obj.bo_h + obj.Wo_i * x + obj.bo_i);  % 输出门

            c_next = f .* c + i .* c_tilda;           
            % 更新隐藏状态
            h_next = o .* tanh(c_next);  % LSTM的隐藏状态更新规则
            a=tanh(c_next);
        end
    end
end

function y = sigmoid(x)
    % SIGMOID Computes the sigmoid of input x
    % y = 1 / (1 + exp(-x))
    
    y = 1 ./ (1 + exp(-x));
end

function y = tanh(x)
    % TANH_FUNCTION Computes the hyperbolic tangent (tanh) of input x
    % y = (exp(x) - exp(-x)) / (exp(x) + exp(-x))

    y = (exp(x) - exp(-x)) ./ (exp(x) + exp(-x));
end


