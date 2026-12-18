classdef LSTMEncoder
    properties
        InputSize     % 输入维度
        HiddenSize    % 隐藏层维度
        embedding_size
        linear1 
        LSTMCell1
    end
    
    methods
        % 构造函数初始化
        function obj = LSTMEncoder(inputSize, embedding_size, hiddenSize, encoder_info)
            obj.InputSize = inputSize;
            obj.HiddenSize = hiddenSize;
            obj.embedding_size = embedding_size;

            % init linear layer weight and bias
            LinearLayer_info.weight = [encoder_info.module_linear1_weight];
            LinearLayer_info.bias = [encoder_info.module_linear1_bias];
            obj.linear1 = LinearLayer(inputSize, embedding_size,LinearLayer_info);

            % init LSTMCell layer weight and bias
            LSTMCell_info.hh_weight = [encoder_info.module_lstm1_weight_hh];
            LSTMCell_info.ih_weight = [encoder_info.module_lstm1_weight_ih];
            LSTMCell_info.hh_bias = [encoder_info.module_lstm1_bias_hh'];
            LSTMCell_info.ih_bias = [encoder_info.module_lstm1_bias_ih'];
            obj.LSTMCell1 = LSTMCell(embedding_size, hiddenSize, LSTMCell_info);
        end
        
        % 前向传播方法
        function hidden = forward(obj, X, hidden)
            input_length=20;
            for i=1:input_length
                output=relu(obj.linear1.forward(X(i,:)'));
                [h,c]=obj.LSTMCell1.forward(output,hidden);
                hidden=[h,c];
            end

        end
    end
end



function output = relu(input)
    % ReLU 激活函数
    % 输入：input 可以是一个标量、向量、矩阵或更高维数组
    % 输出：output 为应用 ReLU 激活后的结果
    
    output = max(0, input);  % 对每个元素执行 ReLU 操作
end