function selectedElement = rand_choice(array)

%RAND_CHOIVE 随机选择函数，从数组中随机选择出一个元素

% 获取数组的长度
len = length(array);

% 从1到数组长度范围内随机生成一个索引
randomIndex = randi(len);

% 根据随机索引选择数组中的元素
selectedElement = array(randomIndex);
end

