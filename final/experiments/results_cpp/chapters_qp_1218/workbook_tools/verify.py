"""Check exported tables against the authoritative records, repairing only lost pane serialization."""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
import json,sys,math,csv
from lxml import etree as E
book=Path(sys.argv[1]);n='{http://schemas.openxmlformats.org/spreadsheetml/2006/main}'
xml=lambda a:E.tostring(a,encoding='UTF-8',xml_declaration=True,standalone=True)
def col(i):
    if not i:return ''
    return col((i-1)//26)+chr((i-1)%26+65)
with ZipFile(book) as f:
    d={p:f.read(p) for p in f.namelist()}
names=[s.get('name') for s in E.fromstring(d['xl/workbook.xml']).find(n+'sheets')]
assert names==['三章对比','方法汇总','逐种配对','逐次结果','第三章复核']
panes=(0,3,5,4,3);changed=[]
for i,freeze in enumerate(panes,1):
    if not freeze:continue
    key=f'xl/worksheets/sheet{i}.xml'
    doc=E.fromstring(d[key]);v=doc.find(n+'sheetViews')
    if v is None:
        v=E.Element(n+'sheetViews')
        doc.insert(sum(doc.find(n+k) is not None for k in ('sheetPr','dimension')),v)
    view=v.find(n+'sheetView')
    if view is None:view=E.SubElement(v,n+'sheetView',workbookViewId='0',showGridLines='0')
    pane=view.find(n+'pane');addr=col(freeze+1)+'9'
    target=dict(xSplit=str(freeze),ySplit='8',topLeftCell=addr,activePane='bottomRight',state='frozen')
    if pane is None or any(pane.get(k)!=val for k,val in target.items()):
        if pane is not None:view.remove(pane)
        for item in view.findall(n+'selection'):view.remove(item)
        view.insert(0,E.Element(n+'pane',**target))
        for j,(p,c) in enumerate([('topRight',addr[:-1]+'1'),('bottomLeft','A9'),('bottomRight',addr)],1):
            view.insert(j,E.Element(n+'selection',pane=p,activeCell=c,sqref=c))
        d[key]=xml(doc);changed.append(i)
if changed:
    with ZipFile(book,'w',ZIP_DEFLATED) as f:
        for k,b in d.items():f.writestr(k,b)
    print('Restored panes',changed)
if '--panes-only' in sys.argv:sys.exit(0)
with ZipFile(book) as f:
    assert not f.testzip()
    sst=[''.join(x.itertext()) for x in E.fromstring(f.read('xl/sharedStrings.xml'))]
    saved=[]
    nt=[k for k in f.namelist() if k.startswith('xl/tables/') and k.endswith('.xml')]
    assert len(nt)==2
    for k in nt:
        e=E.fromstring(f.read(k))
        assert e.find(n+'autoFilter') is not None
        assert e.find(n+'autoFilter').get('ref')==e.get('ref'),k
        assert e.get('ref').startswith('B8:')
    for i,name in enumerate(names,1):
        doc=E.fromstring(f.read(f'xl/worksheets/sheet{i}.xml'))
        if i>1:assert doc.find('.//'+n+'pane').get('topLeftCell')==col(panes[i-1]+1)+'9'
        values={}
        for c in doc.iter(n+'c'):
            key=c.get('r'); kind=c.get('t'); val=c.findtext(n+'v')
            assert kind!='e',(name,key,val)
            if c.find(n+'f') is not None:assert val is not None,(name,key,'missing')
            if val is None:continue
            values[key]=sst[int(val)] if kind=='s' else val if kind=='str' else float(val)
        saved.append(values)
summary,groups,pairs,raw,history=saved
data=json.loads(Path(__file__).with_name('checks.json').read_text(encoding='utf8'))
def eq(v,w,tag):
    if isinstance(v,(int,float)) and isinstance(w,(int,float)):
        assert math.isclose(v,w,abs_tol=1e-9,rel_tol=1e-10),(tag,v,w)
    else:assert (v or None)==(w or None),(tag,v,w)
for p,sheet in enumerate(saved):
    for key,w in data[p].items():eq(sheet.get(key),w,(names[p],key))
root=Path(__file__).resolve().parents[1]
idx=json.loads((root/'index.json').read_text(encoding='utf-8'))
runs=[json.loads((root/'audit'/(q['case']+'.json')).read_text(encoding='utf8'))['metrics'] for q in idx]
assert len(runs)==180
for j,m in enumerate(runs,9):
    assert int(raw['C'+str(j)])==m['seed']
    assert int(raw['E'+str(j)])==m['run_id']
    for a,k in [('H','success'),('I','collision_obb'),('L','min_gap_m'),('M','min_ttc_s'),('N','tet_s'),('O','v_mean_kmh'),('P','jerk_rms')]:
        eq(raw[a+str(j)],m[k],(j,k))
for j,a in enumerate(['ch3only','ch4only','joint_k2']):
    group=[r for r in runs if r['arm']==a]
    assert len(group)==60
    eq(summary[col(4+j)+'9'],sum(x['success'] for x in group),a)
    eq(summary[col(7+j)+'9'],sum(x['min_gap_m'] for x in group)/60,a)
def headers(sheet):
    return {v:k[:-1] for k,v in sheet.items() if k.rstrip('0123456789')+'8'==k}
rh=headers(raw); gh=headers(groups); ph=headers(pairs)
by_case={m['case']:m for m in runs}
matched_keys=set()
for row in range(9,189):
    a,b=[by_case[pairs[ph[h]+str(row)]] for h in ('基准用例','对照用例')]
    key=a['scene'],a['seed'],a['run_id'],a['arm'],b['arm']
    assert key[:3]==(b['scene'],b['seed'],b['run_id'])
    assert key[:3]==(pairs['B'+str(row)],pairs['C'+str(row)],pairs['F'+str(row)])
    assert key not in matched_keys and key[3:] in (('ch3only','joint_k2'),('ch4only','joint_k2'),('ch3only','ch4only'))
    matched_keys.add(key)
    for h,k in [('成功差','success'),('净距差 m','min_gap_m'),('最低 TTC 差 s','min_ttc_s'),('TET 差 s','tet_s'),('均速差 km/h','v_mean_kmh'),('加加速度 RMS 差 m/s³','jerk_rms'),('碰撞差','collision_obb'),('故障停车差','fault'),('最终非零帧差','final_failed')]:
        eq(pairs[ph[h]+str(row)],b[k]-a[k],(row,k))
    eq(pairs['P'+str(row)],(b['min_gap_m']-a['min_gap_m'])/a['min_gap_m'] if a['min_gap_m'] else 'n.a.',(row,'gap ratio'))
assert len(matched_keys)==180
def csv_data(file):
    with (root/file).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
details={m['用例名']:m for m in csv_data('三章逐次明细.csv')}
summary_csv={(q['范围'],q['批次'],q['方法']):q for q in csv_data('分层指标及离散度.csv')}
assert len(details)==180 and len(summary_csv)==117
mnames={'第三章':'第三章单独','第四章':'第四章单独','第五章联合':'第五章联合'}
prev=root.parent/'mgs_lateral_6seed'/'audit'
qprev={'旧三章成功':'success','旧三章碰撞':'collision_obb','旧三章故障停车':'fault','旧三章净距 m':'min_gap_m','旧三章 QP 次数':'qp_total','旧三章内层非零':'inner_nonzero','旧三章接受异常帧':'accepted_inner','旧三章重试次数':'qp_retries','旧三章最终非零帧':'final_failed'}
for j,m in enumerate(runs,9):
    q=details[m['case']]
    assert q['来源']==raw['G'+str(j)]
    assert mnames[raw['D'+str(j)]]==q['方法']
    assert q['场景']==raw['B'+str(j)]
    assert q['用例名']==raw[rh['用例名']+str(j)]
    for cn,name in [('原生 QP 次数','原生QP调用'),('QP 内层非零','内层非零'),('最终非零帧','最终非零帧'),('最小净距 m','最小净距_m'),('最低 TTC s','最低TTC_s'),('均速 km/h','均速_kmh'),('TET s','TET_s'),('加加速度 RMS m/s³','纵向加加速度RMS_mps3')]:
        eq(raw[rh[cn]+str(j)],float(q[name]),(j,name))
    if m['arm']=='ch3only':
        old=json.loads((prev/(m['case']+'.json')).read_text(encoding='utf8'))['metrics']
        for h,k in qprev.items():eq(raw[rh[h]+str(j)],old[k],(j,h))
    else:assert all(raw.get(rh[h]+str(j)) is None for h in qprev)
for j in range(9,54):
    g=groups['B'+str(j)]
    scope={'原3组':'全部','新3组':'全部','重点':'重点四场景','常规':'常规六场景'}.get(g,g)
    key=scope,g if g.endswith('3组') else '全部六组',mnames[groups['C'+str(j)]]
    m=summary_csv[key]
    for h,name in [('样本数','试验数'),('成功数','成功数'),('碰撞数','车体碰撞数'),('故障停车数','故障停车数'),('越界数','越界数'),('净距 m','最小净距_m'),('最低 TTC s','最低TTC_s'),('TET s','TET_s'),('均速 km/h','均速_kmh'),('加加速度 RMS m/s³','纵向加加速度RMS_mps3'),('原生 QP 总次数','原生QP调用合计'),('内层非零总次','内层非零合计'),('最终非零总帧','最终非零帧合计')]:
        eq(groups[gh[h]+str(j)],float(m[name]),(*key,name))
print('Verified five sheets, 180 runs, 180 pairs, 45 groups and 60 historical records.')
print('Current third chapter and previous results',[[history[col(c)+str(r)] for c in range(2,15)] for r in (10,9)])
