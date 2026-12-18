function E = exp_make_case(chapter, scen_name, method, run_id, tier, ovr)
%EXP_MAKE_CASE 由默认配置 + 覆盖项生成一个工况，并按命名规范命名：
%   <chapter>_<scen_name>_<method>_run<k>.mat   例：CH4_CI-7_full_run3、CH3_S1-dense_MCTS_run1
%   ovr : 覆盖项 struct，字段名用点路径的下划线形式无法表达嵌套，因此直接给嵌套结构：
%         struct('controller','full','noise',struct('type','iid','pos_std',0.3)) 等；
%         嵌套 struct 字段按字段合并，其余字段直接替换。
E = exp_default_config();
f = fieldnames(ovr);
for k = 1:numel(f)
    v = ovr.(f{k});
    if isstruct(v) && isscalar(v) && isfield(E, f{k}) && isstruct(E.(f{k})) && isscalar(E.(f{k})) && ~strcmp(f{k}, 'scenario')
        g = fieldnames(v);
        for j = 1:numel(g), E.(f{k}).(g{j}) = v.(g{j}); end
    else
        E.(f{k}) = v;
    end
end
E.chapter = chapter; E.scenario_id = scen_name; E.method = method; E.run_id = run_id;
E.seed = 1000 * str2double(chapter(3)) + 10 * sum(double(scen_name)) + run_id;
E.seed = mod(E.seed, 2^31 - 1);
E.name = sprintf('%s_%s_%s_run%d', chapter, scen_name, method, run_id);
E.tier = tier;
end
