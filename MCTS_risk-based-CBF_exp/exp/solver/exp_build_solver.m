function result = exp_build_solver(varargin)
%EXP_BUILD_SOLVER 在 MCTS_risk-based-CBF_exp 中按指定采样周期和步数生成 acados CBF-MPC。
%   用法（PreScan 启动的 MATLAB，工程根目录下）：
%       acados_env_variables_windows;   % 先配置 acados/CasADi 路径
%       exp_build_solver                % 默认：ERK 1 级 1 步 = 前向 Euler（与论文/专利一致）
%       exp_build_solver('sim_method','irk')   % 若 Euler 版本求解不稳定，回退为原 IRK(4 级 3 步)
%       exp_build_solver('terminal_scaled',false)  % 终端权重保持原代码 diag(1,30,1,1)
%   动作：备份原 c_generated_code → c_generated_code_bak_50ms；生成新代码；make_sfun；单步求解自检。
%   注意：不得在原工程 MCTS_risk-based-CBF 中运行本脚本。
% For the five-slot native solver with per-actor kernel headings, set
% 'obstacles',5,'footprint',true,'yaw_kernel',true.
% Add 'predictive_barrier',true for the 25 ms x 50 preview controller.
% Add 'local_radius',true instead for five per-actor compact-radius increments.
% Pass 'Ts',0.050 to reproduce the 50 ms comparison.
% Footprint solvers use a soft road-centre band in the stage and terminal
% objectives. The legacy Simulink layout retains its existing cost and ports.
opt = struct('sim_method', 'erk', 'terminal_scaled', true, 'Ts', [], 'N', 50, ...
    'obstacles', 3, 'footprint', false, 'yaw_kernel', false, 'predictive_barrier', false, 'local_radius', false);
for k = 1:2:numel(varargin), opt.(varargin{k}) = varargin{k+1}; end
if isempty(opt.Ts), opt.Ts = 0.025; end
validateattributes(opt.Ts, {'numeric'}, {'real','scalar','finite','positive'});
validateattributes(opt.N, {'numeric'}, {'real','scalar','finite','positive','integer'});
assert(ismember(opt.obstacles, [3 5]), 'Expected 3 or 5 obstacle slots.');
assert(~opt.yaw_kernel || (opt.footprint && opt.obstacles == 5), 'The yaw kernel uses the five-slot footprint layout.');
assert(~opt.predictive_barrier || opt.yaw_kernel, 'Preview CBF requires the rotated footprint layout.');
assert(~opt.local_radius || (opt.yaw_kernel && ~opt.predictive_barrier), 'Local radii require the rotated risk kernel.');

proj = fileparts(fileparts(fileparts(mfilename('fullpath'))));   % ...\MCTS_risk-based-CBF_exp
[~, pname] = fileparts(proj);
if ~endsWith(pname, '_exp')
    error('exp_build_solver:proj', '当前工程目录为 %s，只允许在 *_exp 副本中重建求解器。', proj);
end
assert(isfile(fullfile(proj, 'automatic_driving_cs.slx')), ...
    'exp_build_solver:proj', '未找到实验副本中的联合仿真模型。');
assert(any(strcmpi(opt.sim_method, {'erk','irk'})), ...
    'exp_build_solver:method', 'sim_method 必须是 erk 或 irk。');
assert(~isempty(mex.getCompilerConfigurations('C', 'Selected')), ...
    'exp_build_solver:compiler', 'MATLAB C MEX 编译器未配置。');
startDir = pwd;
startPath = path;
restore = onCleanup(@() restore_session(startDir, startPath)); %#ok<NASGU>
[~, buildId] = fileparts(tempname(fileparts(proj)));
buildRoot = fullfile(fileparts(proj), ['exp_solver_build_' buildId]);
mkdir(buildRoot);
fprintf('求解器编译目录：%s\n', buildRoot);
cd(buildRoot);

import casadi.*
global Predictive_Horizon Control_Horizon Ts N_obs
Predictive_Horizon = opt.N; Control_Horizon = opt.N; Ts = opt.Ts; N_obs = opt.obstacles;

[model, constraint] = cbf_mpc_model_unified(opt.Ts, N_obs, opt.footprint, opt.yaw_kernel, opt.predictive_barrier, opt.local_radius);
N = opt.N; T = N * opt.Ts;
nx = model.nx; nu = model.nu; np = model.np;
ny = nx + nu + 1; ny_e = nx + double(opt.footprint);
E = exp_default_config();
p0 = [repmat([E.ctl.far; E.ctl.far; 0; E.ctl.sigma_min], N_obs, 1); ...
      1; E.ctl.gamma_cbf; E.ctl.r_thr; 1 - (1-0.4)^(opt.Ts/0.05)];
if opt.footprint
    p0 = [p0; 0; 1; 0; 4.69/2; 1.85/2];
end
if opt.yaw_kernel
    p0 = [p0; zeros(N_obs,1); 2.2];  % per-actor headings and compact lateral radius (m)
end
if opt.predictive_barrier
    p0 = [p0; zeros(1 + 8*N_obs, 1)];  % mode 0 and all witnesses absent
end
if opt.local_radius
    p0 = [p0; zeros(N_obs,1)];  % zero increment retains the shared radius
end

ocp_model = acados_ocp_model();
ocp_model.set('name', model.name);
ocp_model.set('T', T);
ocp_model.set('sym_x', model.sym_x); ocp_model.set('sym_u', model.sym_u);
ocp_model.set('sym_p', model.sym_p); ocp_model.set('sym_xdot', model.sym_xdot);
if strcmpi(opt.sim_method, 'erk')
    ocp_model.set('dyn_type', 'explicit'); ocp_model.set('dyn_expr_f', model.expr_f_expl);
else
    ocp_model.set('dyn_type', 'implicit'); ocp_model.set('dyn_expr_f', model.expr_f_impl);
end

%% Tracking, control rates and either the soft lateral band or legacy raw risk
weight_track = 40; weight_smooth = 50;
Q  = diag([1, 30, 1, 1, 0, 0, 0, 0, 0, 0, 0]);
Rm = eye(nu); Rm(1,1) = 50;
terminal_weights = Q;
if opt.terminal_scaled, terminal_weights = weight_track .* Q; end
terminal_residual = model.sym_x;
if opt.footprint
    last_residual = model.center_band_excess;
    last_weight = 60000;  % weight on squared road-normal excess in metres
    terminal_residual = vertcat(terminal_residual, last_residual);
    terminal_weights = blkdiag(terminal_weights, last_weight);
else
    last_residual = model.risk;
    last_weight = 100;
end
ocp_model.set('cost_type', 'nonlinear_ls'); ocp_model.set('cost_type_e', 'nonlinear_ls');
ocp_model.set('cost_expr_y', vertcat(model.sym_x, model.sym_u, last_residual));
ocp_model.set('cost_expr_y_e', terminal_residual);
ocp_model.set('cost_W', blkdiag(weight_track .* Q, weight_smooth .* Rm, last_weight));
ocp_model.set('cost_W_e', terminal_weights);
ocp_model.set('cost_y_ref', zeros(1, ny)); ocp_model.set('cost_y_ref_e', zeros(1, ny_e));

%% 约束
ocp_model.set('constr_x0', [0, 0, 0, 10, 0, 0, 0, 0, 0, 0, 0]);
lbx = [-1e5, -6, -1e5, -1e5, -1e5, -1e5, -7, -3.05, -3.05, -3.05, -3.05];
ocp_model.set('constr_Jbx', eye(nx)); ocp_model.set('constr_lbx', lbx); ocp_model.set('constr_ubx', -lbx);
lbu = [-7, -5, -5, -5, -5];
ocp_model.set('constr_Jbu', eye(nu)); ocp_model.set('constr_lbu', lbu); ocp_model.set('constr_ubu', -lbu);
[lh, uh] = exp_apply_controller_mode('full');
lh = [lh(1:3), repmat(lh(4), 1, N_obs)];
uh = [uh(1:3), repmat(uh(4), 1, N_obs)];
if opt.footprint
    corner_limit = 5.25*ones(1,4);
    lh = [lh, -corner_limit]; uh = [uh, corner_limit];
    ocp_model.set('constr_expr_h_e', constraint.corners);
    ocp_model.set('constr_lh_e', -corner_limit);
    ocp_model.set('constr_uh_e', corner_limit);
end
ocp_model.set('constr_expr_h', constraint.expr);   ocp_model.set('constr_lh', lh);   ocp_model.set('constr_uh', uh);
ocp_model.set('constr_expr_h_0', constraint.expr); ocp_model.set('constr_lh_0', lh); ocp_model.set('constr_uh_0', uh);
nsh = numel(constraint.idx_soft);
Jsh = zeros(constraint.nh, nsh);
for j = 1:nsh, Jsh(constraint.idx_soft(j), j) = 1; end
ocp_model.set('constr_Jsh', Jsh); ocp_model.set('constr_Jsh_0', Jsh);
zl = 1e6 * ones(nsh,1); zu = 1e5 * ones(nsh,1); Zl = 1e3 * eye(nsh); Zu = 1e3 * eye(nsh);   % 同原代码：L1 1e6 / L2 1e3
ocp_model.set('cost_zl', zl); ocp_model.set('cost_zu', zu); ocp_model.set('cost_Zl', Zl); ocp_model.set('cost_Zu', Zu);
ocp_model.set('cost_zl_0', zl); ocp_model.set('cost_zu_0', zu); ocp_model.set('cost_Zl_0', Zl); ocp_model.set('cost_Zu_0', Zu);

%% 求解器选项
ocp_opts = acados_ocp_opts();
ocp_opts.set('compile_interface', 'auto');
ocp_opts.set('codgen_model', 'true');
ocp_opts.set('parameter_values', p0);
ocp_opts.set('param_scheme_N', N);
ocp_opts.set('nlp_solver', 'sqp_rti');
ocp_opts.set('nlp_solver_exact_hessian', 'false');
ocp_opts.set('regularize_method', 'no_regularize');
ocp_opts.set('qp_solver', 'partial_condensing_hpipm');
ocp_opts.set('qp_solver_cond_N', 5);
ocp_opts.set('sim_method', lower(opt.sim_method));
if strcmpi(opt.sim_method, 'erk')
    ocp_opts.set('sim_method_num_stages', 1); ocp_opts.set('sim_method_num_steps', 1);   % 前向 Euler
else
    ocp_opts.set('sim_method_num_stages', 4); ocp_opts.set('sim_method_num_steps', 3);
end
ocp_opts.set('nlp_solver_tol_stat', 1e-4); ocp_opts.set('nlp_solver_tol_eq', 1e-4);
ocp_opts.set('nlp_solver_tol_ineq', 1e-4); ocp_opts.set('nlp_solver_tol_comp', 1e-4);
ocp_opts.set('print_level', 0);

%% Simulink 端口（与原 S-Function 完全一致：14 输入、7 输出）
simulink_opts = get_acados_simulink_opts;
fo = fieldnames(simulink_opts.outputs); for k = 1:numel(fo), simulink_opts.outputs.(fo{k}) = 0; end
for f = {'u0','xtraj','solver_status','KKT_residual','x1','CPU_time','sqp_iter'}
    simulink_opts.outputs.(f{1}) = 1;
end
fi = fieldnames(simulink_opts.inputs); for k = 1:numel(fi), simulink_opts.inputs.(fi{k}) = 0; end
for f = {'lbx_0','ubx_0','parameter_traj','y_ref_0','y_ref','y_ref_e','lbx','ubx','lbu','ubu','lh','uh','lh_0','uh_0'}
    if isfield(simulink_opts.inputs, f{1}), simulink_opts.inputs.(f{1}) = 1;
    else, warning('simulink_opts.inputs 无字段 %s（acados 版本差异），请人工核对端口', f{1}); end
end
simulink_opts.samplingtime = 't0';    % T/N, shared with the OCP shooting grid.

ocp = acados_ocp(ocp_model, ocp_opts, simulink_opts);
%% 单步自检
x0 = [100; 0; 0; E.v_des; zeros(nx-4,1)];
ocp.set('constr_x0', x0);
states = repmat(x0, 1, N+1);
states(1,:) = x0(1) + E.v_des * opt.Ts * (0:N);
for k = 0:N-1
    ocp.set('cost_y_ref', [states(:,k+1); zeros(ny-nx,1)], k);
end
ocp.set('cost_y_ref_e', [states(:,end); zeros(ny_e-nx,1)]);
times = nan(1, 6);
statuses = nan(size(times));
timing_parts = nan(numel(times), 3);
for k = 1:numel(times)
    ocp.set('init_x', states);
    ocp.set('init_u', zeros(nu, N));
    ocp.solve();
    statuses(k) = ocp.get('status');
    times(k) = 1e3 * ocp.get('time_tot');
    timing_parts(k,:) = 1e3 * [ocp.get('time_lin'), ocp.get('time_sim'), ocp.get('time_qp_sol')];
    assert(ismember(statuses(k), [0 2]) && all(isfinite(ocp.get('u',0))), ...
        'exp_build_solver:solve', '第 %d 次单步求解失败，status = %d。', k, statuses(k));
end
result = struct('method',lower(opt.sim_method), 'Ts',opt.Ts, 'N',N, ...
    'terminal_scaled',opt.terminal_scaled, 'status',statuses(end), ...
    'sqp_iter',ocp.get('sqp_iter'), 'time_ms',max(times(2:end)), ...
    'cold_ms',times(1), 'sample_times_ms',times, 'sample_statuses',statuses, ...
    'linearization_ms',timing_parts(:,1), 'simulation_ms',timing_parts(:,2), ...
    'qp_ms',timing_parts(:,3), 'meets_nominal_timing',all(times < 10));
fprintf('自检：status = [%s], sqp_iter = %d，冷启动 %.2f ms，后五次最大 %.2f ms\n', ...
    num2str(statuses), result.sqp_iter, result.cold_ms, result.time_ms);
fprintf('各次求解耗时 [ms]：%s\n', num2str(times, ' %.2f'));
assert(all(isfinite(times)), 'exp_build_solver:timing', '求解器返回无效耗时。');
if ~result.meets_nominal_timing
    warning('exp_build_solver:timing', '单步求解超过 10 ms 验收限，联合仿真需复核实际实时性。');
end
clear ocp
clear acados_mex_create_cbf_mpc_model acados_mex_free_cbf_mpc_model
clear acados_mex_solve_cbf_mpc_model acados_mex_set_cbf_mpc_model
clear ocp_get ocp_get_cost ocp_eval_param_sens

generated = fullfile(buildRoot, 'c_generated_code');
cd(generated);
makeFile = fullfile(generated, 'make_sfun.m');
assert(isfile(makeFile), 'exp_build_solver:missingTemplate', 'acados 未生成 make_sfun.m。');
% 已安装的 acados 模板编译失败时进入 keyboard，批处理需要直接返回错误。
makeCode = fileread(makeFile);
batchCode = regexprep(makeCode, '(?m)^[ \t]*keyboard[ \t]*\r?$', '    rethrow(exception);');
if ~strcmp(makeCode, batchCode)
    fid = fopen(makeFile, 'w');
    assert(fid ~= -1, 'exp_build_solver:write', '无法修改 %s。', makeFile);
    fprintf(fid, '%s', batchCode);
    fclose(fid);
end
make_sfun;
f = fullfile(generated, ['acados_solver_sfunction_cbf_mpc_model.' mexext]);
assert(isfile(f), '未生成 %s', f);
txt = fileread(fullfile(generated, 'acados_solver_sfunction_cbf_mpc_model.c'));
tok = regexp(txt, '#define SAMPLINGTIME\s+([0-9.eE+-]+)', 'tokens', 'once');
assert(~isempty(tok) && abs(str2double(tok{1}) - opt.Ts) < 1e-12, ...
    'exp_build_solver:samplingTime', '生成的 S-Function 采样时间不正确。');
assert(~isempty(regexp(txt, sprintf('ssSetInputPortVectorDimension\\(S,\\s*2,\\s*\\(N\\+1\\)\\s*\\*\\s*%d\\)', np), 'once')), ...
    'exp_build_solver:parameterPort', '生成的 S-Function 参数端口维度不正确。');
for port = 10:13
    width = constraint.nh;
    if port < 12, width = width * N; end
    pat = sprintf('ssSetInputPortVectorDimension\\(S,\\s*%d,\\s*%d\\)', port, width);
    assert(~isempty(regexp(txt, pat, 'once')), ...
        'exp_build_solver:boundPort', '生成的 S-Function 第 %d 号约束端口维度不正确。', port);
end
fprintf('S-Function SAMPLINGTIME = %s，参数端口 %d，lh = %d，lh_0 = %d\n', ...
    tok{1}, np * (N+1), constraint.nh * N, constraint.nh);
result.obstacles = opt.obstacles;
result.yaw_kernel = opt.yaw_kernel;
result.predictive_barrier = opt.predictive_barrier;
result.local_radius = opt.local_radius;
result.center_band_cost = opt.footprint;
result.horizon_s = T;
header_path = fullfile(generated, 'acados_solver_cbf_mpc_model.h');
header = fileread(header_path);
anchor = '#define CBF_MPC_MODEL_NX ';
assert(isscalar(strfind(header, anchor)), ...
    'exp_build_solver:header', 'Expected one dimensions block in %s.', header_path);
definition = sprintf('#define CBF_MPC_MODEL_TS_S %.17g\n', opt.Ts);
if opt.footprint
    result.center_band_half_width_m = model.center_band_half_width_m;
    result.center_band_weight = last_weight;
    definition = [definition sprintf('#define CBF_MPC_MODEL_ROAD_COMFORT_WEIGHT %.17g\n', last_weight)];
end
header = strrep(header, anchor, [definition anchor]);
fid = fopen(header_path, 'wb');
assert(fid ~= -1, 'exp_build_solver:write', 'Cannot open %s.', header_path);
bytes_written = fwrite(fid, header, 'char');
close_status = fclose(fid);
assert(bytes_written == numel(header) && close_status == 0, ...
    'exp_build_solver:write', 'Incomplete write to %s.', header_path);
save(fullfile(generated, 'exp_solver_build_info.mat'), 'result');
cd(proj);
path(startPath);
clear acados_solver_sfunction_cbf_mpc_model
if opt.obstacles == 3 && ~opt.footprint
    publish_solver(proj, generated);
else
    % The fourth-chapter Simulink interface still uses its original 16-parameter solver.
    suffix = '';
    if opt.footprint, suffix = '_footprint'; end
    if opt.yaw_kernel, suffix = [suffix '_rotated']; end
    if opt.predictive_barrier, suffix = [suffix '_predictive']; end
    if opt.local_radius, suffix = [suffix '_local_radius']; end
    % Preserve historical native directory names for 50 x 25 ms.
    if opt.N ~= 50, suffix = [suffix sprintf('_n%d', opt.N)]; end
    if opt.Ts ~= 0.025, suffix = [suffix sprintf('_%.15gms', 1e3*opt.Ts)]; end
    target = fullfile(proj, sprintf('c_generated_code_%dobs%s', opt.obstacles, suffix));
    if ~isfolder(target), mkdir(target); end
    parts = {'*.h', 'acados_solver_cbf_mpc_model.c', 'cbf_mpc_model_constraints', ...
        'cbf_mpc_model_cost', 'cbf_mpc_model_model', 'exp_solver_build_info.mat'};
    for n = 1:numel(parts)
        src = fullfile(generated, parts{n});
        if isfolder(src)
            copyfile(src, fullfile(target, parts{n}), 'f');
        else
            copyfile(src, target, 'f');
        end
    end
    fprintf('Five-obstacle native solver installed in %s\n', target);
end
if isfolder(buildRoot) && strcmp(fileparts(buildRoot), fileparts(proj))
    [removed, message] = rmdir(buildRoot, 's');
    if ~removed
        warning('exp_build_solver:cleanup', '编译成功，临时目录清理失败：%s', message);
    end
end
end

function publish_solver(proj, generated)
active = fullfile(proj, 'c_generated_code');
backup = fullfile(proj, 'c_generated_code_bak_50ms');
previous = backup;
if isfolder(active) && isfolder(backup)
    previous = tempname(proj);
end
if isfolder(active)
    [ok, message] = movefile(active, previous);
    assert(ok, 'exp_build_solver:backup', '无法备份旧求解器：%s', message);
end
[ok, message] = movefile(generated, active);
if ~ok
    if isfolder(previous) && ~isfolder(active), movefile(previous, active); end
    error('exp_build_solver:publish', '无法安装已编译的求解器：%s', message);
end
fprintf('求解器已安装到 %s\n', active);
if ~strcmp(previous, backup)
    fprintf('上一版求解器位于 %s\n', previous);
end
end

function restore_session(startDir, startPath)
cd(startDir);
entries = strsplit(startPath, pathsep);
path(strjoin(entries(cellfun(@isfolder, entries)), pathsep));
end
