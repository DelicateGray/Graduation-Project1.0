function perception_info = fcn(obs1_info,obs2_info,obs3_info)

perception_info = zeros(32*4,1);

obs1_info(4)=obs1_info(4)-90;
obs2_info(4)=obs2_info(4)-90;
obs3_info(4)=obs3_info(4)-90;



perception_info(1:4)=obs1_info;
perception_info(5:8)=obs2_info;
perception_info(9:12)=obs3_info;






