"""Build a self-contained Chinese results viewer from verified simulations."""
from analyze import *
def series(row):
    q=read(ROOT/row['path']/'scenario.json')
    actors=[(f"a{a['slot']}_",a['length'],a['width']) for a in q['actors'] if a['active']]
    samples=[]
    for z in trace(ROOT/row['path']):
        ego=Box(float(z['ego_x']),float(z['ego_y']),float(z['ego_yaw']),*EGO_DIMENSIONS)
        g=math.inf
        for p,l,w in actors:
            if z[p+'valid']!='1':continue
            x,y=float(z[p+'x']),float(z[p+'y'])
            if math.hypot(x-ego.x,y-ego.y)-.5*(math.hypot(*EGO_DIMENSIONS)+math.hypot(l,w))>g:continue
            g=min(g,obb_separation(ego,Box(x,y,float(z[p+'yaw']),l,w))[1])
        samples.append([round(g,4),round(float(z['ego_vx'])*3.6,3),ego.y])
    return samples
if __name__=='__main__':
    payload=[]
    for r in read(HERE/'rows.json'):
        slim={k:r[k] for k in ('arm','scene','run','seed','min_gap_m','success','offroad','collision_obb','solver_nonzero',
              'fault_stop_frames','v_mean_kmh','jerk_rms','v_end_kmh','min_ttc_s','closest_slot','closest_t_s','ay_max','stopped_early','tire_warning')}
        slim['curve']=series(r)
        payload.append(slim)
    info=dict(rows=payload,names=NAMES,labels=LABEL,main=MAIN,four=FOUR)
    src=(HERE/'explore_template.html').read_text(encoding='utf8')
    (HERE/'逐帧对比.html').write_text(src.replace('DATA_HERE',json.dumps(info,ensure_ascii=False,allow_nan=False,separators=(',',':'))),encoding='utf8')
