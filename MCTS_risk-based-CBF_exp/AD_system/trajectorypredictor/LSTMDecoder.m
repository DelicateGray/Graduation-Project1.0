classdef LSTMDecoder
    properties
        InputSize     % 输入维度
        HiddenSize    % 隐藏层维度
        embedding_size
        linear1 
        linear2
        LSTMCell1
    end
    
    methods
        % 构造函数初始化
        function obj = LSTMDecoder(outputSize, embedding_size, hiddenSize, decoder_info)
            obj.InputSize = outputSize;
            obj.HiddenSize = hiddenSize;
            obj.embedding_size = embedding_size;

            % init linear layer weight and bias
            LinearLayer1_info.weight = [decoder_info.module_linear1_weight];
            LinearLayer1_info.bias = [decoder_info.module_linear1_bias];
            obj.linear1 = LinearLayer(outputSize, embedding_size, LinearLayer1_info);

            % init LSTMCell layer weight and bias
            LSTMCell_info.hh_weight = [decoder_info.module_lstm1_weight_hh];
            LSTMCell_info.ih_weight = [decoder_info.module_lstm1_weight_ih];
            LSTMCell_info.hh_bias = [decoder_info.module_lstm1_bias_hh'];
            LSTMCell_info.ih_bias = [decoder_info.module_lstm1_bias_ih'];
            obj.LSTMCell1 = LSTMCell(embedding_size, hiddenSize, LSTMCell_info);

            % init linear layer weight and bias
            LinearLayer2_info.weight = [decoder_info.module_linear2_weight];
            LinearLayer2_info.bias = [decoder_info.module_linear2_bias];
            obj.linear2 = LinearLayer(hiddenSize, outputSize,LinearLayer2_info);
        end
        
        % 前向传播方法
        function final_output = forward(obj, X, hidden)
            pre_length=30;
            for i=1:pre_length
                linear_output=relu(obj.linear1.forward(X'));
                [h,c]=obj.LSTMCell1.forward(linear_output,hidden);
                hidden=[h,c];
                output=obj.linear2.forward(hidden(:,1));
                X=output';
                final_output(i,:)=output;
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

