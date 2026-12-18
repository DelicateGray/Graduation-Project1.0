
model_info=load("model_size64.mat");
encoder_info=model_info.encoder_state_dict;
decoder_info=model_info.decoder_state_dict;


history_length=20;
trajectory_dim=2;



% 创建LSTM编码器对象
inputSize = 2;
embedding_size = 32;
hiddenSize = 32;
lstmEncoder = LSTMEncoder(inputSize,embedding_size, hiddenSize,encoder_info);

lstmDecoder = LSTMDecoder(inputSize,embedding_size, hiddenSize,decoder_info);
h0=zeros(hiddenSize,1);
c0=zeros(hiddenSize,1);
hidden=[h0,c0];




original_traj=csvread('test1.csv');
original_traj=original_traj(2:51,2:3);
original_traj=original_traj(1:20,:);

original_traj1 = reshape(original_traj,1,40);

a=LSTM_trajectory_predictor(original_traj1);
input_traj_info = data_preprocess(original_traj);


encoder_input=input_traj_info.traj;
decoder_input = encoder_input(20,:);

tic;
% 前向传播并获取编码结果
encodedVector = lstmEncoder.forward(encoder_input,hidden);

decodedVector = lstmDecoder.forward(decoder_input,encodedVector);

predicted_traj=data_postprocess(decodedVector,input_traj_info);
t=toc;


plot(original_traj(:,1),original_traj(:,2));
hold on;
plot(predicted_traj(:,1),predicted_traj(:,2));









