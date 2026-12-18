function fix_plot_road_wiring()
% fix_plot_road_wiring - 修复 automatic_driving_cs 中 plot_road 的连线和接口对齐
%
% 功能：
%   1. 取消注释 plot_road 模块
%   2. 创建 Mux(2路) 合并 controller_pre_status 和 targetvehicle_traj_under_uncertainty
%   3. 创建 From 模块获取两路活动信号
%   4. 完成连线
%
% 用法：
%   在 MATLAB 命令窗口中运行:
%   >> cd('G:\risk\automated-driving-system-master');
%   >> addpath(genpath('AD_system'));
%   >> fix_plot_road_wiring

% 设置模型路径
model_dir = 'G:\risk\automated-driving-system-master';
if ~exist(model_dir, 'dir')
    error('模型目录不存在: %s', model_dir);
end

% 切换到模型目录
original_dir = pwd;
cd(model_dir);

% 确保子目录在 MATLAB 路径中（plot_road_figure 需要调用 calc_heading_kappa）
addpath(genpath(fullfile(model_dir, 'AD_system')));

model_name = 'automatic_driving_cs';

% 打开模型（如果尚未打开）
disp('正在打开模型...');
open_system(model_name);

% 获取模型中已有的 plot_road 模块句柄
try
    plot_road_h = getSimulinkBlockHandle([model_name '/plot_road'], true);
    if plot_road_h <= 0
        cd(original_dir);
        error('找不到 plot_road 模块');
    end
catch ME
    cd(original_dir);
    error('找不到 plot_road 模块，请确认模型路径正确: %s', ME.message);
end

% ======================================================================
% 步骤 1: 取消注释 plot_road 模块
% ======================================================================
disp('步骤 1: 取消注释 plot_road 模块...');
set_param(plot_road_h, 'Commented', 'off');

% ======================================================================
% 步骤 2: 删除旧的已注释的 Mux1 (SID=10580) 和旧的 From 连线（如果有）
% ======================================================================
disp('步骤 2: 清理旧的已注释模块...');

% 尝试删除旧的 Mux1 (如果存在)
try
    old_mux_h = getSimulinkBlockHandle([model_name '/Mux1'], true);
    if old_mux_h > 0
        % 检查是否已注释且连接到 plot_road
        if strcmp(get_param(old_mux_h, 'Commented'), 'on')
            delete_block(old_mux_h);
            disp('  已删除旧的 Mux1 模块');
        end
    end
catch
    disp('  旧的 Mux1 模块不存在，跳过');
end

% 清理旧的已注释 From 模块（controller_pre_status 和 targetvehicle_traj_under_uncertainty 的旧 From）
old_from_tags = {'From27', 'From25', 'From28', 'From30'};
for i = 1:length(old_from_tags)
    try
        old_h = getSimulinkBlockHandle([model_name '/' old_from_tags{i}], true);
        if old_h > 0
            if strcmp(get_param(old_h, 'Commented'), 'on')
                delete_block(old_h);
                disp(['  已删除旧的 ' old_from_tags{i} ' 模块']);
            end
        end
    catch
        % 不存在则跳过
    end
end

% ======================================================================
% 步骤 3: 创建新的 From 模块
% ======================================================================
disp('步骤 3: 创建 From 模块...');

% 先清理可能存在的旧版本（上次运行残留）
new_block_names = {'From_controller_pre_status', 'From_targetvehicle_traj', 'Mux_plot_road'};
for i = 1:length(new_block_names)
    try
        old_h = getSimulinkBlockHandle([model_name '/' new_block_names{i}], true);
        if old_h > 0
            delete_block(old_h);
            disp(['  已删除已存在的 ' new_block_names{i} ' 模块']);
        end
    catch
        % 不存在则跳过
    end
end

% From 模块位置 (在 plot_road 左侧)
plot_road_pos = get_param(plot_road_h, 'Position');
% plot_road 位置: [-485, 230, -235, 380]

% From1: controller_pre_status
from1_pos = [-700, 240, -600, 260];
from1_name = 'From_controller_pre_status';
from1_h = add_block('built-in/From', [model_name '/' from1_name], ...
    'Position', from1_pos, ...
    'GotoTag', 'controller_pre_status', ...
    'ShowName', 'on');
disp('  已创建 From_controller_pre_status (GotoTag=controller_pre_status)');

% From2: targetvehicle_traj_under_uncertainty
from2_pos = [-700, 310, -600, 330];
from2_name = 'From_targetvehicle_traj';
from2_h = add_block('built-in/From', [model_name '/' from2_name], ...
    'Position', from2_pos, ...
    'GotoTag', 'targetvehicle_traj_under_uncertainty', ...
    'ShowName', 'on');
disp('  已创建 From_targetvehicle_traj (GotoTag=targetvehicle_traj_under_uncertainty)');

% ======================================================================
% 步骤 4: 创建 Mux (2路输入)
% ======================================================================
disp('步骤 4: 创建 Mux (2路)...');

mux_pos = [-580, 235, -575, 325];
mux_name = 'Mux_plot_road';
mux_h = add_block('built-in/Mux', [model_name '/' mux_name], ...
    'Position', mux_pos, ...
    'Inputs', '2', ...
    'DisplayOption', 'bar', ...
    'ShowName', 'on');
disp('  已创建 Mux_plot_road (2路输入)');

% ======================================================================
% 步骤 5: 连线
% ======================================================================
disp('步骤 5: 连线...');

% From1 -> Mux in1
add_line(model_name, [from1_name '/1'], [mux_name '/1'], 'autorouting', 'on');
disp('  已连接: From_controller_pre_status -> Mux_plot_road(1)');

% From2 -> Mux in2
add_line(model_name, [from2_name '/1'], [mux_name '/2'], 'autorouting', 'on');
disp('  已连接: From_targetvehicle_traj -> Mux_plot_road(2)');

% Mux -> plot_road
add_line(model_name, [mux_name '/1'], 'plot_road/1', 'autorouting', 'on');
disp('  已连接: Mux_plot_road -> plot_road');

% ======================================================================
% 步骤 6: 验证和保存
% ======================================================================
disp('步骤 6: 验证和保存...');

% 检查 plot_road 输入端口是否已连接
plot_road_ph = get_param([model_name '/plot_road'], 'PortHandles');
if ~isempty(plot_road_ph.Inport)
    line_h = get_param(plot_road_ph.Inport, 'Line');
    if line_h > 0
        disp('  [OK] plot_road 输入端口已连接');
    else
        disp('  [警告] plot_road 输入端口未连接');
    end
else
    disp('  [警告] plot_road 没有输入端口');
end

% 保存模型
save_system(model_name);
disp('========================================');
disp('模型修改完成！已保存 automatic_driving_cs.slx');
disp(' ');
disp('接口说明:');
disp('  plot_road 输入 = Mux[controller_pre_status(561), targetvehicle_traj_under_uncertainty(306)]');
disp('  = 867 维向量 -> plot_road_figure(u_in)');
disp(' ');
disp('plot_road_figure.m 已同步更新:');
disp('  - u_in(1:561)    = ego_vehicle_status (自车预测状态)');
disp('  - u_in(562:867)  = obs_position (障碍物位置)');
disp('  - 参考轨迹来自全局变量 referencepath');
disp('========================================');

% 恢复原始工作目录
cd(original_dir);

end
