classdef LinearLayer
    properties
        InputSize   % 输入维度
        OutputSize  % 输出维度
        Weights     % 权重矩阵
        Biases      % 偏置向量
    end
    
    methods
        % 构造函数初始化权重和偏置
        function obj = LinearLayer(inputSize, outputSize, model_info)
            obj.InputSize = inputSize;
            obj.OutputSize = outputSize;
            obj.Weights = model_info.weight;
            obj.Biases = model_info.bias';
        end
        
        % 前向传播
        function y = forward(obj, x)
            if size(x, 1) ~= obj.InputSize
                error('输入尺寸与线性层的输入尺寸不匹配');
            end
            y = obj.Weights * x + obj.Biases;  % 计算输出
        end
    end
end



