function exp_export_native_inputs()
%EXP_EXPORT_NATIVE_INPUTS 从第三、四章工况表导出 PreScan 路径和手动仿真配置。
project = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(project, 'exp')));
out = fullfile(fileparts(project), 'scenarios', 'native');
if ~isfolder(out), mkdir(out); end

% CarSim 坐标以自车起点为原点，PreScan 状态适配器使用原场景的 Tesla 世界位姿。
pex = xmlread(fullfile(project, 'automatic_driving.pex'));
objects = pex.getElementsByTagName('Actor');
ego = [];
for i = 0:objects.getLength()-1
    actor = objects.item(i);
    if strcmp(char(actor.getAttribute('id')), 'Tesla_Model_3_1')
        p = actor.getElementsByTagName('Location').item(0);
        ego = [str2double(char(p.getAttribute('X'))), str2double(char(p.getAttribute('Y')))];
        break
    end
end
assert(numel(ego) == 2 && all(isfinite(ego)), '原场景中未找到 Tesla 世界坐标。');

C = [exp_cases_ch3(), exp_cases_ch4()];
keys = cell(size(C));
for i = 1:numel(C)
    E = C(i);
    keys{i} = [E.chapter '_' E.scenario_id];
    if E.scenario.param_driven && any(~strcmp({E.scenario.actors.lc}, ''))
        moving_laterally = arrayfun(@(a) ~strcmp(a.lc.type, 'none'), E.scenario.actors);
        if any(moving_laterally), keys{i} = sprintf('%s_run%d', keys{i}, E.run_id); end
    end
end
scene_keys = unique(keys, 'stable');
scenes = repmat(struct('key', '', 'stop_time_s', 0, 'is_demo', false, 'actors', []), 1, numel(scene_keys));
scene_index = cell(numel(scene_keys), 7);
for k = 1:numel(scene_keys)
    key = scene_keys{k};
    rows = strcmp(keys, key);
    matching = C(rows);
    E = matching(1);
    N = struct('key', key, 'stop_time_s', max([matching.stop_time]), ...
        'is_demo', ~E.scenario.param_driven, 'case_names', {{matching.name}}, ...
        'nominal_ego_pose', ego, 'nominal_ego_speed_mps', E.scenario.ego_v0);
    N.t = (0:0.05:N.stop_time_s+5).';
    N.x = zeros(numel(N.t), 3);
    N.y = N.x;
    N.cutin_onset_s = inf(1, 3);
    N.active = false(1, 3);
    actors = repmat(struct('xy', [], 'speed_mps', 0, 'active', false), 1, 3);
    if ~N.is_demo
        for j = 1:3
            a = E.scenario.actors(j);
            coordinates = world_path(a, E, N, j);
            actors(j) = struct('xy', coordinates, 'speed_mps', a.v0, 'active', a.v0 > 0);
            N.active(j) = actors(j).active;
            if N.active(j)
                time = [0; cumsum(hypot(diff(coordinates(:,1)), diff(coordinates(:,2))))] / a.v0;
                N.x(:,j) = interp1(time, coordinates(:,1), N.t, 'linear', 'extrap');
                N.y(:,j) = interp1(time, coordinates(:,2), N.t, 'linear', 'extrap');
                offset = nominal_cutin(a, E);
                start_x = coordinates(1,1) + a.v0 * offset;
                if isfinite(offset), N.cutin_onset_s(j) = interp1(coordinates(:,1), time, start_x); end
            else
                N.x(:,j) = coordinates(1);
                N.y(:,j) = coordinates(2);
            end
        end
    end
    folder = fullfile(out, key);
    if ~isfolder(folder), mkdir(folder); end
    save(fullfile(folder, 'native_scene.mat'), 'N');
    if N.is_demo, actors = []; end
    scenes(k) = struct('key', key, 'stop_time_s', N.stop_time_s, 'is_demo', N.is_demo, 'actors', actors);
    scene_index(k,:) = {key, E.chapter, E.scenario_id, nnz(rows), N.stop_time_s, ...
        min(N.cutin_onset_s), fullfile(key, 'automatic_driving.pex')};
end

manifest = fullfile(out, 'native_paths.json');
fid = fopen(manifest, 'w', 'n', 'UTF-8');
assert(fid >= 0, '无法写入场景清单：%s', manifest);
closer = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', jsonencode(struct('scenes', scenes)));
clear closer
scene_names = {'SceneKey','Chapter','Scenario','Runs','StopTime_s','CutinOnset_s','PexFile'};
writetable(cell2table(scene_index, 'VariableNames', scene_names), fullfile(out, 'scene_index.csv'));
case_index = table({C.name}.', keys.', {C.method}.', [C.run_id].', [C.tier].', [C.mu].', ...
    'VariableNames', {'CaseName','SceneKey','Method','Repeat','Tier','CarSimMu'});
writetable(case_index, fullfile(out, 'case_index.csv'));
fprintf('场景文件输入 %d 组，运行配置 %d 项。\n', numel(scenes), numel(C));
end

function xy = world_path(a, E, N, actor_id)
assert(isempty(a.speed), '原生定速路径不支持纵向速度事件。');
start_x = N.nominal_ego_pose(1) + a.x0;
if a.v0 == 0
    % 闲置车辆保留原对象 ID，放在不同位置，避免停放车辆互相重叠。
    xy = [start_x - 12*(actor_id-1), a.y0];
    return
end
onset = nominal_cutin(a, E);
if isfinite(onset)
    duration = max(abs(a.lc.y_to - a.y0) / a.lc.vlat, 0.5);
    sample_count = ceil(duration / 0.1);
    sample = unique([0, linspace(onset, onset+duration, sample_count+1), N.t(end)+1]);
    u = min(1, max(0, (sample-onset)/duration));
    y = a.y0 + (a.lc.y_to-a.y0)*(10*u.^3 - 15*u.^4 + 6*u.^5);
else
    sample = [0 N.t(end)+1];
    y = [a.y0 a.y0];
end
xy = [start_x + a.v0*sample(:), y(:)];
end

function start = nominal_cutin(a, E)
closing_speed = E.scenario.ego_v0 - a.v0;
switch a.lc.type
    case 'none'
        start = inf;
        return
    case 'time'
        trigger = a.lc.t0;
    case 'gap'
        trigger = (a.x0 - a.lc.d0) / closing_speed;
    case 'ttc'
        bumper_gap = a.x0 - (E.dims.ego(1) + a.len)/2;
        trigger = bumper_gap / closing_speed - a.lc.ttc0;
    otherwise
        error('未知的横向触发类型 %s。', a.lc.type);
end
assert(isfinite(trigger), '原生轨迹无法确定切入时刻。');
start = max(trigger, a.lc.t_min) + a.lc.delay;
end
