# 基于MDP的自动驾驶决策系统
本系统是一个自动驾驶框架，以pipeline的方式集成了自动驾驶轨迹预测、行为决策以及轨迹规划。其中轨迹预测采用LSTM encoder decoder的方法，采用MDP的方式对行为决策进行建模并通过MCTS方法进行求解。最后采用的是MPC方法进行轨迹规划。

## 软件环境：

软件环境：matlab2021b

carsim2020

prescan2206

casadi 3.5.5（matlab版本）

acados 0.3.1

matlab编译器 mingw


## 安装：

1.安装acados、prescan、casadi、carsim等软件

2.复制casadi到acados文件夹（./external/casadi-matlab）

3.将AD_system文件夹下Carsim_cpar中的文件导入到carsim2020

4.将carsim2020工作目录以及simulink文件路径配置为对应的文件目录

5.从 PreScan 启动 MATLAB R2021b，进入本工程目录并运行 `acados_env_variables_windows.m`。若 acados 安装在用户目录外，先将环境变量 `acados_env` 设为实际安装路径。

6.运行 `pathtracking_simulink.m` 初始化道路参考线和 acados EDRF CBF-MPC，并打开 `automatic_driving_cs.slx`。控制器使用 `c_generated_code` 中随工程提供的 S-Function。

7.在 Simulink 中点击「运行」，启动 Simulink、PreScan 和 CarSim 联合仿真。再次仿真前可重新运行 `pathtracking_simulink.m` 初始化规划状态。

本工程的 `HumanView_1` 查看器在 PreScan 启动阶段发生过阻塞。`pathtracking_simulink.m` 会通过 PreScan API 清除本工程的 Viewer 自动启动分配。车辆轨迹由 MATLAB 绘图窗口显示。

## 自动驾驶决策系统

源程序都集中在AD_system文件夹，其他的文件大部分是prescan生成的文件。

## 效果



