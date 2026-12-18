function scn = exp_scenario_lib(id, prm, run_id)
%EXP_SCENARIO_LIB 第三/四章参数化场景库（3 车道直道，车道中心 y = +3.5 左 / 0 中 / -3.5 右，自车在中车道）。
%   id  : 场景编号；prm : 参数结构；run_id : 重复序号（决定切入启动延迟扰动）
%   周车 1/2/3 依次对应 PreScan 中的 Audi_A8 / Lexus_LS / Volvo_XC60。
%   未用到的周车“停放”在自车后方 300 m、路外 y = -15 m（对规划和控制无影响）。
D = exp_default_config();
vd = D.v_des; kmh = 1/3.6;
park = exp_actor(-300, -15, 0);
rs = RandStream('mt19937ar', 'Seed', 7919 * run_id + numel(id));
jit = @() 0.3 * rand(rs);              % 切入启动延迟 U[0, 0.3] s（重复试验扰动，固定种子）
L = [5.27 5.09 4.69];

switch id
    %% ===================== 第三章 =====================
    case 'S1'   % 拥挤路段通行（prm.density = 'medium' | 'dense'）
        if strcmp(prm.density, 'dense')
            A = [exp_actor(30, 0, 25*kmh); exp_actor(12, 3.5, 30*kmh); exp_actor(55, -3.5, 40*kmh)];
        else
            A = [exp_actor(35, 0, 30*kmh); exp_actor(20, 3.5, 35*kmh); exp_actor(90, -3.5, 55*kmh)];
        end
    case 'S2'   % 高速跟驰：前车 45 km/h，初始车头时距 prm.thw，左右相邻车道被并行车占据
        vl = 45*kmh; gap = prm.thw * D.scenario.ego_v0 + 0.5*(D.dims.ego(1) + L(1));
        A = [exp_actor(gap, 0, vl); exp_actor(2, 3.5, vl); exp_actor(-8, -3.5, vl)];
    case 'S3'   % 换道博弈：前方慢车，右侧也慢，左侧后方来车（prm.rear_dv = NaN 表示无后车）
        A = [exp_actor(45, 0, 35*kmh); park; exp_actor(25, -3.5, 38*kmh)];
        if ~isnan(prm.rear_dv), A(2) = exp_actor(-30, 3.5, vd + prm.rear_dv*kmh); end
    case 'S4'   % 切入预警（长时域视角）：右车道慢车在 TTC = prm.ttc0 时开始切入
        lc = struct('type','ttc','ttc0',prm.ttc0,'t_min',2,'y_to',0,'vlat',0.8,'delay',jit());
        A = [exp_actor(60, -3.5, vd - 15*kmh, 'lc', lc); exp_actor(-15, 3.5, vd); park];

    %% ===================== 第四章：前车切入网格 =====================
    case 'CI'   % prm.d0 切入启动时纵向中心距 m；prm.dv 接近速度 v_ego - v_cut km/h（>0 为逼近）；prm.vlat m/s
        dv = prm.dv * kmh; vc = vd - dv;
        if abs(prm.dv) < 1e-6
            lc = struct('type','time','t0',4,'t_min',2,'y_to',0,'vlat',prm.vlat,'delay',jit());
            x0 = prm.d0;
        else
            lc = struct('type','gap','d0',prm.d0,'t_min',2,'y_to',0,'vlat',prm.vlat,'delay',jit());
            x0 = prm.d0 + dv * 4;                 % 名义上约 4 s 时到达触发间距
        end
        A = [exp_actor(x0, 3.5, vc, 'lc', lc); park; park];
    otherwise
        error('exp_scenario_lib:id', '未知场景 %s', id);
end
for i = 1:3, A(i).len = L(i); end
scn = D.scenario;
scn.param_driven = true;
scn.id = id;
scn.actors = A;
if strcmp(id, 'CI')
    scn.parameters = prm;
    scn.parameters.nominal_ttc_s = inf;
    if dv > 0, scn.parameters.nominal_ttc_s = prm.d0 / dv; end
end
end
