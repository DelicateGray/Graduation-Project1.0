function edit_pex_variant(srcPex, outPex, opts)
%EDIT_PEX_VARIANT 复制并修改 PreScan .pex 场景文件生成参数变体
%
% 原理: .pex 是 XML 文本。支持三项参数(均可自动改):
%   ① 纵向初始间距 d0 : 平移切入车全部【绝对 X】字段
%        (Actor <Location X>、轨迹 <StartLocation X>、PathObject <Location X>、
%         PathShapes 各 Spline 的绝对 X)。<Segments> 是相对量(Length/AngleDeg)不动,
%        只平移绝对量即可保持轨迹形状不变。
%   ② 相对速度 Δv  : 修改该车 SpeedProfile 槽位速度值。
%   ③ 横向切入速度 vlat : 固定横向位移 ΔY, 通过改变"变道起点→完成点的纵向跨度 L"
%        间接控制: v_lat = ΔY * v_lon / L。
%        同时自动处理三处必须联动的内容:
%         a) 横向段 Link 的 Length 与 AngleDeg 重算(L 变 → 斜边长度与转角都变);
%         b) 后续 Link 的转角补偿(保持变道后车头回到车道方向);
%         c) PathShapes 显示样条同步重算(与 Segments 一致, 否则显示与行为不一致)。
%
% 用法:
%   edit_pex_variant('automatic_driving.pex', 'CH4_CI-2.pex', struct( ...
%       'vehicleId','Audi_A8_Sedan_1', 'd0',35, 'dv_kmh',0, 'vlat',0.8));
%   opts 字段均可省略; 缺省 vehicleId='Audi_A8_Sedan_1'
%
% 使用纪律(重要):
%   1) 先备份原 .pex;
%   2) 每个变体改完必须进 PreScan 打开一次(自动重新解析)并 Build 重建 .pb;
%   3) 先用 1 个变体端到端跑通验证(切入时机/相对速度/横向速度与预期一致)再批量;
%   4) 不要动自车(Tesla, UserSpecified)块与 Simulink 接口配置。
%
% 版本: MATLAB R2021b 兼容; 文本方式编辑, 不依赖 XML Toolbox。

if nargin < 3, opts = struct(); end
opts = set_default(opts, 'vehicleId', 'Audi_A8_Sedan_1');
opts = set_default(opts, 'd0',        []);
opts = set_default(opts, 'dv_kmh',    []);
opts = set_default(opts, 'vlat',      []);

txt = fileread(srcPex);

%% ---------- 定位结构 ----------
egoX = get_first_value(txt, 'DynamicsConfiguration="UserSpecified"', '<Location X="', '"');
if isempty(egoX), error('未找到自车(UserSpecified)初始位置, 请检查 .pex'); end

aStart = regexp(txt, ['<Actor [^>]*id="' opts.vehicleId '"'], 'once');
if isempty(aStart), error('未找到车辆 %s 的 Actor 定义', opts.vehicleId); end
i = aStart; depth = 0; aEnd = [];
while i <= numel(txt)
    if strncmp(txt(i:end), '<Actor ', 7), depth = depth + 1;
    elseif strncmp(txt(i:end), '</Actor>', 8)
        depth = depth - 1;
        if depth == 0, aEnd = i; break; end
    end
    i = i + 1;
end
if isempty(aEnd), error('无法定位 %s Actor 块结束标记', opts.vehicleId); end
aBlock = txt(aStart:aEnd+7);

pName = get_first_value(aBlock, 'ReferencePathName="', '"', 0);
sName = get_first_value(aBlock, 'SpeedProfileName="', '"', 0);
if isempty(pName) || isempty(sName)
    error('在 %s 内未找到轨迹引用(ReferencePathName/SpeedProfileName)', opts.vehicleId);
end
cutX0 = get_first_value(aBlock, '<Location X="', '"', 0);
if isempty(cutX0), error('未找到 %s 初始位置', opts.vehicleId); end

pStart = regexp(txt, ['<Path [^>]*id="' regexptranslate('escape', pName) '"'], 'once');
if isempty(pStart), error('未找到路径 %s', pName); end
pBlock = txt(pStart : pStart + find_matching_end(txt, pStart, '<Path ', '</Path>'));

sStart = regexp(txt, ['<SpeedProfileBase [^>]*id="' regexptranslate('escape', sName) '"'], 'once');
if isempty(sStart), error('未找到速度剖面 %s', sName); end
sBlock = txt(sStart : sStart + find_matching_end(txt, sStart, '<SpeedProfileBase ', '</SpeedProfileBase>'));

fprintf('定位成功: 车辆=%s, 路径=%s, 速度剖面=%s, 自车X=%.3f, 切入车X=%.3f\n', ...
    opts.vehicleId, pName, sName, egoX, cutX0);

%% ---------- ① d0 ----------
if ~isempty(opts.d0)
    d0_orig = cutX0 - egoX;
    deltaX = opts.d0 - d0_orig;
    fprintf('  改 d0: %.1f -> %.1f m (平移 X = %+.1f m)\n', d0_orig, opts.d0, deltaX);
    txt = replace_first_in_block(txt, aStart, aEnd+7, ...
        '<Location X="', '"', cutX0, cutX0 + deltaX);
    tLoc = regexp(aBlock, '<StartLocation X="([\d.]+)"', 'tokens', 'once');
    if isempty(tLoc), error('%s 内未找到 StartLocation', opts.vehicleId); end
    s0 = str2double(tLoc{1});
    txt = replace_first_in_block(txt, aStart, aEnd+7, ...
        '<StartLocation X="', '"', s0, s0 + deltaX);
    pLoc = regexp(pBlock, '<Location X="([\d.]+)"', 'tokens', 'once');
    if ~isempty(pLoc)
        p0 = str2double(pLoc{1});
        txt = replace_first_in_block(txt, pStart, pStart+numel(pBlock)-1, ...
            '<Location X="', '"', p0, p0 + deltaX);
    end
    for f = {'StartPointX','StartControlPointX','EndControlPointX','EndPointX'}
        idx = regexp(pBlock, [f{1} '="(-?[\d.]+)"'], 'tokens');
        vals = str2double([idx{:}]);
        if ~isempty(vals)
            blockEnd = pStart + numel(pBlock) - 1;
            for k = 1:numel(vals)
                txt = replace_first_in_block(txt, pStart, blockEnd, ...
                    [f{1} '="'], '"', vals(k), vals(k) + deltaX);
            end
        end
    end
    cutX0 = cutX0 + deltaX;
end

%% ---------- ② Δv ----------
if ~isempty(opts.dv_kmh)
    st = regexp(sBlock, 'Speed="([\d.]+)"', 'tokens', 'once');
    v0 = str2double(st{1});
    vNew = max(1, v0 + opts.dv_kmh / 3.6);
    fprintf('  改 Δv: %+g km/h (车速 %.2f -> %.2f m/s)\n', opts.dv_kmh, v0, vNew);
    [txt, nSpeed] = replace_speeds_in_block(txt, sStart, sStart+numel(sBlock)-1, v0, vNew);
    [txt, nCalc]  = replace_calcvalue_in_block(txt, sStart, sStart+numel(sBlock)-1, v0, vNew);
    if nSpeed == 0 && nCalc == 0
        warning('速度剖面内未匹配到速度值, 请检查 SpeedProfile %s', sName);
    else
        fprintf('    已替换 %d 处 Speed 值, %d 处 CalculationValue1\n', nSpeed, nCalc);
    end
end

%% ---------- ③ vlat (纵向跨度法, 自动联动) ----------
if ~isempty(opts.vlat)
    txt = apply_vlat(txt, pName, sName, opts.vlat);
end

%% ---------- 保存 ----------
desc = sprintf('%s|d0=%s|dv=%s|vlat=%s', srcPex, ...
    num2str_or(opts.d0,'-'), num2str_or(opts.dv_kmh,'-'), num2str_or(opts.vlat,'-'));
txt = regexprep(txt, 'Description=""', ['Description="' desc '"'], 'once');
fid = fopen(outPex, 'w', 'utf-8');
fprintf(fid, '%s', txt);
fclose(fid);
fprintf('已写出: %s\n', outPex);
fprintf(['下一步(用户操作): ① PreScan 打开 %s 检查并保存; ② Build 重建 .pb; ', ...
    '③ 跑 1 个变体验证切入时机/相对速度/横向速度; ④ 确认后批量。\n'], outPex);
end

%% ================== vlat 实现 ==================
function txt = apply_vlat(txt, pName, sName, vlatTarget)
% 定位路径块
pStart = regexp(txt, ['<Path [^>]*id="' regexptranslate('escape', pName) '"'], 'once');
pEnd   = pStart + find_matching_end(txt, pStart, '<Path ', '</Path>');
pBlock = txt(pStart:pEnd);

% 路径起始位置与航向
pLoc = regexp(pBlock, '<Location X="(-?[\d.]+)" Y="(-?[\d.]+)"', 'tokens', 'once');
pX0 = str2double(pLoc{1}); pY0 = str2double(pLoc{2});
h0  = get_attr(pBlock, 'StartHeading', 'deg');
if isempty(h0), h0 = 0; end

% 解析所有 Segment(按出现顺序)
[segIds, segLen, segAng] = parse_segments(pBlock);
if isempty(segIds), error('路径 %s 内没有 Segment', pName); end

% 横向段 = |AngleDeg| > 2° 的段; 必须恰好 1 段(多段机动请用 GUI)
latIdx = find(abs(segAng) > 2);
if numel(latIdx) ~= 1
    error('横向机动段数量为 %d(要求恰为1)。多段路径请改用 PreScan GUI 修改。', numel(latIdx));
end
k = latIdx(1);

% 纵向速度: 从 SpeedProfile 取起始速度
sStart = regexp(txt, ['<SpeedProfileBase [^>]*id="' regexptranslate('escape', sName) '"'], 'once');
sEnd   = sStart + find_matching_end(txt, sStart, '<SpeedProfileBase ', '</SpeedProfileBase>');
vSt = regexp(txt(sStart:sEnd), 'Speed="([\d.]+)"', 'tokens', 'once');
vLon = str2double(vSt{1});

% 现几何: 横向位移 ΔY 与纵向跨度 L
dY = segLen(k) * sind(segAng(k));
L_cur = segLen(k) * cosd(segAng(k));
vLatCur = abs(dY) * vLon / max(L_cur, 1e-3);

L_new = abs(dY) * vLon / vlatTarget;
newLen = hypot(L_new, dY);
newAng = atan2d(dY, L_new);
vLatNew = abs(dY) * vLon / L_new;

fprintf('  vlat: 当前 %.2f m/s -> 目标 %.2f m/s\n', vLatCur, vlatTarget);
fprintf('    横向段 %s: Length %.2f -> %.2f m, AngleDeg %.3f -> %.3f deg, 纵向跨度 %.2f -> %.2f m\n', ...
    segIds{k}, segLen(k), newLen, segAng(k), newAng, L_cur, L_new);

% ① 改横向段 Link 的 Length/AngleDeg
txt = set_segment_geom(txt, segIds{k}, newLen, newAng);

% ② 补偿下一段转角, 保持变道后车头回正
if k < numel(segIds)
    comp = (segAng(k) - newAng);                 % 需要补回的转角
    nxtAng = segAng(k+1) + comp;
    % 归一化到 (-180,180]
    nxtAng = mod(nxtAng + 180, 360) - 180;
    if nxtAng <= -180, nxtAng = nxtAng + 360; end
    fprintf('    补偿后续段 %s: AngleDeg %.3f -> %.3f deg (保持终点航向不变)\n', ...
        segIds{k+1}, segAng(k+1), nxtAng);
    txt = set_segment_geom(txt, segIds{k+1}, segLen(k+1), nxtAng);
end

% ③ 重算 PathShapes 显示样条(与 Segments 保持一致)
txt = resync_pathshapes(txt, pStart, pEnd, pX0, pY0, h0, segIds, k, L_cur, L_new, dY);
end

function [ids, len, ang] = parse_segments(pBlock)
    segs = regexp(pBlock, '<Segment [^>]*/>', 'match');
    ids = {}; len = []; ang = [];
    for i = 1:numel(segs)
        s = segs{i};
        idv  = regexp(s, 'ID="([^"]+)"', 'tokens', 'once');
        lv   = regexp(s, 'Length="([\d.]+)"', 'tokens', 'once');
        av   = regexp(s, 'AngleDeg="(-?[\d.]+)"', 'tokens', 'once');
        if isempty(idv) || isempty(lv) || isempty(av), continue; end
        ids{end+1} = idv{1}; len(end+1) = str2double(lv{1}); ang(end+1) = str2double(av{1}); %#ok<AGROW>
    end
end

function txt = set_segment_geom(txt, segId, newLen, newAng)
    % 定位该 Segment 标签并整体替换 Length/AngleDeg
    pat = ['<Segment [^>]*ID="' segId '"[^>]*/>'];
    [s, e] = regexp(txt, pat, 'once');
    if isempty(s), error('未找到 Segment %s', segId); end
    seg = txt(s:e);
    seg = regexprep(seg, 'Length="[\d.]+"', sprintf('Length="%.10g"', newLen));
    seg = regexprep(seg, 'AngleDeg="-?[\d.]+"', sprintf('AngleDeg="%.10g"', newAng));
    txt = [txt(1:s-1), seg, txt(e+1:end)];
end

function txt = resync_pathshapes(txt, pStart, pEnd, pX0, pY0, h0, segIds, k, L_cur, L_new, dY)
    % 依据 Segments 重算机动样条: 起点=横向段起点, 终点=起点+(L_new, dY), 控制点取 1/3-2/3 直线型
    % 先算机动起点(前 k-1 段相对位移累加)
    pBlock = txt(pStart:pEnd);
    [~, len, ang] = parse_segments(pBlock);
    x = pX0; y = pY0; h = h0;
    for i = 1:k-1
        h = h + ang(i);
        x = x + len(i) * cosd(h);
        y = y + len(i) * sind(h);
    end
    xs = x; ys = y;                     % 机动起点
    xe = xs + L_new; ye = ys + dY;      % 机动终点
    % PathShapes 段(在 PathOrientations 之前)
    shpS = strfind(pBlock, '<PathShapes>');
    shpE = strfind(pBlock, '<PathOrientations>');
    if isempty(shpS) || isempty(shpE), return; end
    shpBlock = pBlock(shpS(1):shpE(1)-1);
    splines = regexp(shpBlock, '<Spline [^>]*/>', 'match');
    if numel(splines) < 2, return; end
    % 机动样条 = Y 变化最大的那个
    dYall = zeros(numel(splines), 1);
    for i = 1:numel(splines)
        t = regexp(splines{i}, 'StartPointY="(-?[\d.]+)"[^>]*EndPointY="(-?[\d.]+)"', 'tokens', 'once');
        if ~isempty(t), dYall(i) = str2double(t{2}) - str2double(t{1}); end
    end
    [~, mi] = max(abs(dYall));
    % 重写机动样条与其后一个样条的起点(保证链式连接)
    splines{mi} = make_spline(xs, ys, xe, ye);
    if mi < numel(splines)
        t = regexp(splines{mi+1}, 'EndPointX="(-?[\d.]+)" EndPointY="(-?[\d.]+)"', 'tokens', 'once');
        if ~isempty(t)
            ex = str2double(t{1}); ey = str2double(t{2});
            splines{mi+1} = make_spline(xe, ye, ex, ey);
        end
    end
    newShp = strjoin(splines, '');
    pBlock = [pBlock(1:shpS(1)-1), '<PathShapes>', newShp, pBlock(shpE(1):end)];
    txt = [txt(1:pStart-1), pBlock, txt(pEnd+1:end)];
    fprintf('    显示样条已同步(机动段 %.1f→%.1f m)\n', L_cur, L_new);
end

function sp = make_spline(x1, y1, x2, y2)
    % 直线型三次贝塞尔(控制点取 1/3 与 2/3 处), 显示用途
    c1x = x1 + (x2-x1)/3; c1y = y1 + (y2-y1)/3;
    c2x = x1 + 2*(x2-x1)/3; c2y = y1 + 2*(y2-y1)/3;
    sp = sprintf('<Spline StartPointX="%.10g" StartPointY="%.10g" StartPointZ="0" StartControlPointX="%.10g" StartControlPointY="%.10g" StartControlPointZ="0" EndControlPointX="%.10g" EndControlPointY="%.10g" EndControlPointZ="0" EndPointX="%.10g" EndPointY="%.10g" EndPointZ="0" />', ...
        x1, y1, c1x, c1y, c2x, c2y, x2, y2);
end

%% ================== 通用内部函数 ==================
function opts = set_default(opts, field, val)
    if ~isfield(opts, field) || isempty(opts.(field)), opts.(field) = val; end
end

function s = num2str_or(v, alt)
    if isempty(v), s = alt; else, s = num2str(v); end
end

function v = get_first_value(txt, anchor, prefix, suffix, off)
    if nargin < 5, off = 1; end
    a = regexp(txt, [anchor], 'once');
    if isempty(a), v = []; return; end
    b = a + length(anchor) - 1;
    v = parse_after(txt, b+1, prefix, suffix);
end

function v = parse_after(txt, i0, prefix, suffix)
    p = strfind(txt(i0:end), prefix);
    if isempty(p), v = []; return; end
    s = i0 + p(1) + numel(prefix) - 1;
    e = strfind(txt(s+1:end), suffix);
    if isempty(e), v = []; return; end
    v = str2double(txt(s+1 : s+e(1)-1));
end

function v = get_attr(blk, attr, unit)
    t = regexp(blk, [attr '="(-?[\d.]+)"'], 'tokens', 'once');
    if isempty(t), v = []; return; end
    v = str2double(t{1});
end

function e = find_matching_end(txt, s, openTag, closeTag)
    i = s; depth = 0; e = [];
    while i <= numel(txt)
        if strncmp(txt(i:end), openTag, length(openTag)), depth = depth + 1;
        elseif strncmp(txt(i:end), closeTag, length(closeTag))
            depth = depth - 1;
            if depth == 0, e = i; break; end
        end
        i = i + 1;
    end
    if isempty(e), e = numel(txt) - s; end
end

function txt = replace_first_in_block(txt, bStart, bEnd, prefix, suffix, oldV, newV)
    blk = txt(bStart:bEnd);
    p = strfind(blk, prefix);
    if isempty(p), return; end
    for k = 1:numel(p)
        s = p(k) + numel(prefix) - 1;
        e = strfind(blk(s+1:end), suffix);
        if isempty(e), continue; end
        valStr = blk(s+1 : s+e(1)-1);
        v = str2double(valStr);
        if abs(v - oldV) < 1e-6 * max(1, abs(oldV))
            newStr = sprintf('%.10g', newV);
            gStart = bStart + s;
            txt = [txt(1:gStart-1), newStr, txt(gStart+numel(valStr):end)];
            return;
        end
    end
end

function [txt, n] = replace_speeds_in_block(txt, bStart, bEnd, oldV, newV)
    n = 0;
    blk = txt(bStart:bEnd);
    [mStarts, mEnds] = regexp(blk, 'Speed="[\d.]+"');
    if isempty(mStarts), return; end
    for k = numel(mStarts):-1:1
        valStr = blk(mStarts(k)+6 : mEnds(k)-1);
        v = str2double(valStr);
        if abs(v - oldV) < 1e-6 * max(1, abs(oldV))
            newStr = sprintf('Speed="%.10g"', newV);
            gS = bStart + mStarts(k) - 1;
            gE = bStart + mEnds(k) - 1;
            txt = [txt(1:gS-1), newStr, txt(gE+1:end)];
            n = n + 1;
        end
    end
end

function [txt, n] = replace_calcvalue_in_block(txt, bStart, bEnd, oldV, newV)
    n = 0;
    blk = txt(bStart:bEnd);
    [mStarts, mEnds] = regexp(blk, '<CalculationValue1>[\d.]+</CalculationValue1>');
    if isempty(mStarts), return; end
    for k = numel(mStarts):-1:1
        valStr = blk(mStarts(k)+18 : mEnds(k)-19);
        v = str2double(valStr);
        if abs(v - oldV) < 1e-6 * max(1, abs(oldV))
            newStr = sprintf('<CalculationValue1>%.10g</CalculationValue1>', newV);
            gS = bStart + mStarts(k) - 1;
            gE = bStart + mEnds(k) - 1;
            txt = [txt(1:gS-1), newStr, txt(gE+1:end)];
            n = n + 1;
        end
    end
end
