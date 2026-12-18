"""Select the original target-lane follower 44 frames before entry, not at crossing."""
from extract_train import (HERE,TRAIN,SEEN,source,read,sha,require,savecsv,split,np,pd)
import json

def extract(r,events):
    m=source(r,"tracksMeta")
    f=source(r,"tracks","id frame x y width height xVelocity yVelocity xAcceleration laneId followingId precedingId".split())
    birth=np.r_[0,m.initialFrame.to_numpy()]
    last=np.r_[0,m.finalFrame.to_numpy()]
    starts=np.r_[0,m.numFrames.to_numpy().cumsum()-m.numFrames.to_numpy()]
    direction=np.r_[0,m.drivingDirection.to_numpy()]
    sign=np.where(direction==1,-1,1)
    ids=f.id.to_numpy()
    frames=f.frame.to_numpy()
    require(np.array_equal(np.arange(len(ids)),starts[ids]+frames-birth[ids]),"Contiguity")
    lane=f.laneId.to_numpy()
    width=f.width.to_numpy()
    x=f.x.to_numpy()+.5*width
    y=f.y.to_numpy()+.5*f.height.to_numpy()
    v=f.xVelocity.to_numpy()*sign[ids]
    a=f.xAcceleration.to_numpy()*sign[ids]
    lateral=f.yVelocity.to_numpy()
    out=[]
    for event in events.itertuples():
        c=event.cutter
        t=event.frame
        if birth[c]>t-44 or last[c]<t+44:continue
        j=starts[c]+t-birth[c]
        if not ((lane[j-44:j]==event.lane_from).all() and (lane[j:j+45]==event.lane_to).all()):continue
        i=j-44
        d=dict(record=r,location=event.location,frame=t,cutter=c,move=event.move,
               cutter_type=event.cutter_type,c_pre_kmh=round(v[i]*3.6,4),c_cross_kmh=round(v[j]*3.6,4),
               c_post_kmh=round(v[j+44]*3.6,4),c_dv44_mps=round(v[j+44]-v[i],2),
               c_dv25_mps=event.c_dv_mps,c_span44_mps=round(np.ptp(v[i:j+45]),2),
               c_ay_signfree_peak_vlat_mps=round(abs(lateral[i:j+45]).max(),2),
               c_lat_travel_m=round(abs(y[i]-y[j+44]),4),
               c_min_ax44_mps2=a[i:j+45].min(),c_max_ax44_mps2=a[i:j+45].max(),
               c_min_speed_step44_mps=round(np.diff(v[i:j+45]).min(),2),
               rear_pre_id=0,rear_cross_id=event.rear_id,confirmed_pair=event.pair)
        out.append(d)
        # All then-visible vehicles behind in the target lane are candidates,
        # even those that later pass, change lanes or leave the field of view.
        idx=np.flatnonzero((birth<=t-44)&(last>=t-44)&(direction==direction[c]))
        where=starts[idx]+t-44-birth[idx]
        center=(x[i]-x[where])*sign[c]
        usable=np.flatnonzero((lane[where]==event.lane_to)&(center>0))
        if not usable.size:continue
        u=usable[np.argmin(center[usable])]
        b,k=idx[u],where[u]
        require(ids[k]==b and frames[k]==t-44 and b!=c,"Lookup")
        d.update(rear_pre_id=b,rear_type=m["class"].iat[b-1],b_pre_kmh=round(v[k]*3.6,4),
                 closing_pre_kmh=round((v[k]-v[i])*3.6,4),pre_center_m=round(center[u],4),
                 pre_clearance_m=round(center[u]-(width[i]+width[k])*.5,4),
                 pre_lateral_m=round(abs(y[i]-y[k]),4),same_rear_at_cross=int(b==event.rear_id))
        if last[b]<t:continue
        d.update(b_cross_kmh=round(v[k+44]*3.6,4),
                 cross_center_m=round((x[j]-x[k+44])*sign[c],4),
                 b_changed_lane_pre=int((lane[k:k+45]!=event.lane_to).any()))
        if last[b]<t+44:continue
        d.update(b_post_kmh=round(v[k+88]*3.6,4),b_dv44_mps=round(v[k+88]-v[k],2),
                 b_changed_lane=int((lane[k:k+89]!=event.lane_to).any()))
    return out

def main():
    evidence=read(HERE/"train_sources.json")
    require(evidence["train"]==TRAIN and evidence["events_sha256"]==sha((HERE/"train_events.csv").read_bytes()),"Event provenance")
    events=pd.read_csv(HERE/"train_events.csv")
    require(set(events.record)==set(TRAIN),"Unexpected recordings")
    rows=[]
    for r in TRAIN:
        rows.extend(extract(r,events[events.record==r]))
        print(r,len(rows),flush=True)
    require(all(evidence["inputs"][k]==v for k,v in SEEN.items()),"Source provenance")
    savecsv("pre_entry.csv",rows)
    new=dict(script_sha256=sha((HERE/"pre_entry.py").read_bytes()),
             events_sha256=sha((HERE/"pre_entry.csv").read_bytes()),
             train_sources_sha256=sha((HERE/"train_sources.json").read_bytes()))
    (HERE/"pre_entry_sources.json").write_text(json.dumps(new,indent=2),encoding="utf8")

if __name__=="__main__":main()
