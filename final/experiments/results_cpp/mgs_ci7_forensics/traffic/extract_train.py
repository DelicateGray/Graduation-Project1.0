"""Extract lane-entry events from the 48 train recordings. No val/test trajectories."""
from pathlib import Path
import os
for k in ("OMP_NUM_THREADS","NUMEXPR_NUM_THREADS","MKL_NUM_THREADS","OPENBLAS_NUM_THREADS"):
    os.environ[k]="1"
import csv, hashlib, io, json
from collections import Counter
import numpy as np
import pandas as pd

HERE=Path(__file__).resolve().parent
DATA=HERE.parents[3]/"highD/data"
RUN=HERE.parents[4]/"MGS-Traj-HighD/runs/hd_causal_v1_s42"
SPLIT=RUN/"evidence/split.json"
HASH="18520a725f2110bda80c88d7702aeb0028b5be4a7abf77715de094d6d0ba064f"
def require(ok,msg):
    if not ok:raise ValueError(msg)
def sha(raw):return hashlib.sha256(raw).hexdigest()
def read(p):return json.loads(p.read_text("utf-8-sig"))
def savecsv(name,samples):
    fields=list(dict.fromkeys(k for r in samples for k in r))
    with (HERE/name).open("w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=fields)
        w.writeheader()
        w.writerows(samples)

def split():
    require(sha(SPLIT.read_bytes())==HASH,"Unexpected training split")
    q=read(SPLIT)
    tr=sorted(set(q["train"]))
    require(len(tr)==48 and set(tr).isdisjoint(q["val"]+q["test"]),"Unclear train membership")
    return tr

TRAIN=split()
EXPECTED=read(RUN/"evidence/raw_sha256.json")
SEEN={}
def source(r,part,cols=None):
    require(r in TRAIN,"Not train")
    path=DATA/f"{r:02d}_{part}.csv"
    raw=path.read_bytes()
    require(sha(raw)==EXPECTED[path.name],path)
    SEEN[path.name]=EXPECTED[path.name]
    return pd.read_csv(io.BytesIO(raw),usecols=cols)

def dynamics(v,a,j,tag):
    # Speed is positive in the travel direction, including negative-x traffic.
    w=v[j-25:j+26]
    acc=a[j-25:j+26]
    return {tag+"_"+k:float(x) for k,x in {
        "pre_mps":w[0],"cross_mps":w[25],"post_mps":w[-1],
        "dv_mps":round(w[-1]-w[0],2),"dv_pre_mps":round(w[25]-w[0],2),
        "dv_post_mps":round(w[-1]-w[25],2),"ax0_mps2":acc[25],
        "min_ax_mps2":acc.min(),"max_ax_mps2":acc.max(),
        "min_step_mps":round(np.diff(w).min(),2),"speed_span_mps":round(w.max()-w.min(),2),
        "max_speed_drop_mps":round((np.maximum.accumulate(w)-w).max(),2),
        "dv_smoothed_mps":round(w[-5:].mean()-w[:5].mean(),4),
        "speed_0_mps":w[25]}.items()}

def process(r):
    rec=source(r,"recordingMeta").iloc[0]
    require(rec.frameRate==25 and rec.id==r,"Unexpected fps")
    up=len(rec.upperLaneMarkings.split(";"))
    low=len(rec.lowerLaneMarkings.split(";"))
    # Use only lanes bounded by two markings, excluding shoulder codes.
    lanes={1:set(range(2,up+1)),2:set(range(up+2,up+low+1))}
    meta=source(r,"tracksMeta")
    cols="id frame x y width height xVelocity yVelocity xAcceleration followingId precedingId laneId".split()
    f=source(r,"tracks",cols)
    require(np.array_equal(meta.id,np.arange(1,len(meta)+1)),r)
    birth=np.r_[0,meta.initialFrame.to_numpy()]
    last=np.r_[0,meta.finalFrame.to_numpy()]
    starts=np.r_[0,meta.numFrames.to_numpy().cumsum()-meta.numFrames.to_numpy()]
    direction=np.r_[0,meta.drivingDirection.to_numpy()]
    kind=[""]+list(meta["class"])
    ids=f.id.to_numpy()
    ts=f.frame.to_numpy()
    require(np.array_equal(np.arange(len(f)),starts[ids]+ts-birth[ids]),"Non-contiguous track")
    sign=np.where(direction==1,-1,1)
    v=sign[ids]*f.xVelocity.to_numpy()
    ay=f.yVelocity.to_numpy()
    ax=sign[ids]*f.xAcceleration.to_numpy()
    x=f.x.to_numpy()+f.width.to_numpy()*.5
    y=f.y.to_numpy()+f.height.to_numpy()*.5
    length=f.width.to_numpy()
    lane=f.laneId.to_numpy()
    after=f.followingId.to_numpy()
    before=f.precedingId.to_numpy()
    events=np.flatnonzero((np.diff(ids)==0)&(np.diff(lane)!=0))+1
    stats=Counter(record=r,vehicles=len(meta),transitions=len(events))
    rows=[]
    for j in events:
        c,frame=ids[j],ts[j]
        old,new=lane[j-1],lane[j]
        d=direction[c]
        if abs(old-new)!=1 or not {old,new}.issubset(lanes[d]):continue
        stats["adjacent"]+=1
        if birth[c]>frame-25 or last[c]<frame+25:continue
        if not ((lane[j-25:j]==old).all() and (lane[j:j+26]==new).all()):continue
        stats["stable_entry"]+=1
        side="right" if (new-old)*sign[c]>0 else "left"
        row=dict(record=r,location=int(rec.locationId),frame=frame,cutter=c,cutter_type=kind[c],
                 sign_x=sign[c],lane_from=old,lane_to=new,move=side,
                 pre_leader=before[j-1],post_leader=before[j],rear_id=after[j],
                 pair=0,persistent=0,full44=0,c_vlat_peak_mps=abs(ay[j-25:j+26]).max(),
                 **dynamics(v,ax,j,"c"))
        rows.append(row)
        b=after[j]
        if b<=0 or b==c or direction[b]!=d:continue
        stats["has_rear"]+=1
        l=starts[b]+frame-birth[b]
        if birth[b]>frame-25 or last[b]<frame+25:continue
        if not (lane[l-25:l+26]==new).all():continue
        stats["stable_rear"]+=1
        if before[l]!=c or before[l-1]==c:continue
        stats["mutual"]+=1
        gap=lambda offset:sign[c]*(x[j+offset]-x[l+offset])
        center=gap(0)
        nominal=center-.5*(length[j]+length[l])
        if nominal<=0 or (v[j-25:j+26]<0).any() or (v[l-25:l+26]<0).any():continue
        stats["pair"]+=1
        persist=(before[l:l+11]==c).all() and (after[j:j+11]==b).all()
        stats["persistent"]+=int(persist)
        row.update(pair=1,persistent=int(persist),rear_type=kind[b],
                   cross_center_m=round(center,4),cross_clearance_m=round(nominal,4),
                   pre_center_m=round(gap(-25),4),pre_lat_sep_m=round(abs(y[j-25]-y[l-25]),4),
                   closing_pre_kmh=round((v[l-25]-v[j-25])*3.6,4),
                   closing_cross_kmh=round((v[l]-v[j])*3.6,4),
                   **dynamics(v,ax,l,"b"))
        # Optional longer support close to CI-7's 3.5 s lane-change duration.
        if max(birth[b],birth[c])>frame-44 or min(last[b],last[c])<frame+44:continue
        if not ((lane[j-44:j]==old).all() and (lane[j:j+45]==new).all() and
                (lane[l-44:l+45]==new).all()):continue
        stats["full44"]+=1
        row.update(full44=1,c_dv44_mps=round(v[j+44]-v[j-44],2),
                   b_dv44_mps=round(v[l+44]-v[l-44],2),c_pre44_kmh=round(v[j-44]*3.6,4),
                   b_pre44_kmh=round(v[l-44]*3.6,4),closing_pre44_kmh=round((v[l-44]-v[j-44])*3.6,4),
                   pre44_center_m=round(gap(-44),4),pre44_lat_sep_m=round(abs(y[j-44]-y[l-44]),4),
                   c_pre44_vlat_mps=abs(ay[j-44]),c_post44_vlat_mps=abs(ay[j+44]),
                   c_min_ax44_mps2=ax[j-44:j+45].min(),c_peak_vlat44_mps=abs(ay[j-44:j+45]).max(),
                   c_span44_mps=round(np.ptp(v[j-44:j+45]),2))
    return rows,stats

def main():
    allrows=[];funnel=[]
    for r in TRAIN:
        rows,s=process(r)
        allrows.extend(rows)
        funnel.append(dict(s))
        print(f"{r:02d} events {s['stable_entry']} cutins {s['pair']} total {sum(k['pair'] for k in allrows)}",flush=True)
    require(len(SEEN)==3*len(TRAIN),"Source count")
    savecsv("train_events.csv",allrows)
    savecsv("train_counts.csv",[{k:d.get(k,0) for k in dict.fromkeys(key for s in funnel for key in s)} for d in funnel])
    audit=dict(script_sha256=sha(Path(__file__).read_bytes()),split_sha256=HASH,train=TRAIN,inputs=SEEN,
               events_sha256=sha((HERE/"train_events.csv").read_bytes()),
               counts_sha256=sha((HERE/"train_counts.csv").read_bytes()))
    (HERE/"train_sources.json").write_text(json.dumps(audit,indent=2),encoding="utf8")

if __name__=="__main__":main()
