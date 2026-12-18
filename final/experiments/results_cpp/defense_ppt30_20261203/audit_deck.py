"""Read back native PPT and Excel values directly against the signed 30 s runs."""
import csv
import hashlib
import io
import json
import math
import posixpath
import sys
from pathlib import Path
from statistics import mean, stdev
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parent
WORK = ROOT / "ppt_work"
sys.path.insert(0, str(ROOT.parent / "defense_ppt15_speed5_20261203"))
from audit_ppt_charts import RID, agree, clearance, label, rectangle, related, shapes, slidepart, worksheet, xml

TIMES = [i / 40 for i in range(1201)]
SCENES = ("CI-01", "CO-01", "LC-01", "DN-01", "BS-01", "CH-01")
SIGNATURE = json.loads((ROOT / "model.json").read_text(encoding="utf-8"))["signature"]


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def signed_body_gap(row, actors):
    """Only penetration needs reconstructed coordinates; separated OBB gap is logged."""
    def project(axis):
        return abs((ox-x)*math.cos(axis) + (oy-y)*math.sin(axis)) - (
            4.69*abs(math.cos(axis-yaw)) + 1.85*abs(math.sin(axis-yaw))
            + length*abs(math.cos(axis-angle)) + width*abs(math.sin(axis-angle))) / 2
    x,y,yaw = (float(row["ego_"+k]) for k in ("x","y","yaw"))
    gaps = []
    for prefix,length,width in actors:
        if row[prefix+"valid"] != "1":
            continue
        ox,oy,angle = (float(row[prefix+k]) for k in ("x","y","yaw"))
        gaps.append(max(project(a) for a in (yaw,yaw+math.pi/2,angle,angle+math.pi/2)))
    return min(gaps)


def dimensions(meta):
    actors = [spec.split("@")[0].split(":") for spec in meta["actors"].split("|")]
    return [("a"+a[0]+"_",float(a[5]),float(a[6])) for a in actors]


def inputs(suite):
    out = []
    for meta in rows(ROOT / "manifests" / (suite+".csv")):
        name = meta["name"]
        folder = ROOT / "runs" / suite / name
        stamp = json.loads((folder/"execution.json").read_text(encoding="utf-8"))
        assert stamp["verified"] and stamp["signature"] == SIGNATURE and stamp["name"] == name
        m, = rows(folder / f"metrics_{suite}_carsim.csv")
        assert m["name"] == name and m["metrics_valid"] == "1" and m["error"] == "0"
        assert float(m["t_end"]) == float(meta["stop_time_s"]) == 30
        gap = float(m["min_gap_m"])
        if suite == "v2ch3" and m["collision_obb"] == "1":
            actors = dimensions(meta)
            tr = rows(folder/"traj"/(name+".csv"))
            assert len(tr) == len(TIMES)
            gap = min([0.] + [signed_body_gap(r,actors) for r in tr])
        out.append(dict(m,signed=gap))
    return out


def cell_values():
    third, external = inputs("v2ch3"), inputs("v2base")
    def vals(records, method, column, scene=None):
        group = [float(r[column]) for r in records if r["method"]==method and (not scene or r["scenario"]==scene)]
        n = (3 if scene else 18) if records is third else 30
        assert len(group) == n
        return group
    p27 = []
    for scene in (*SCENES,None):
        p27.append([f"{mean(vals(third,m,key,scene)):.2f}"
                    for key in ("signed","v_mean_kmh","jerk_rms") for m in ("MCTS","DP")])
    p28 = []
    for m in ("mcts","dp","idm_mobil","frenet"):
        gaps = vals(external,m,"min_gap_m")
        p28.append([f"{mean(gaps):.2f} ± {stdev(gaps):.2f}"] +
                   [f"{mean(vals(external,m,key)):.2f}" for key in ("v_mean_kmh","jerk_rms","dx_m","plan_ms_mean")])
    return {27:p27,28:p28}


def tables(file, reference, expected):
    def read(z,page):
        node, = xml(z,slidepart(z,page)).findall(".//{*}tbl")
        return [["".join(n.text or "" for n in cell.findall(".//{*}t")).strip().replace("−","-")
                 for cell in row.findall("./{*}tc")] for row in node.findall("./{*}tr")]
    result = {}
    for page, values in expected.items():
        table = read(file,page)
        before = read(reference,page)
        assert table[0] == before[0] and [r[0] for r in table] == [r[0] for r in before]
        assert [r[1:] for r in table[1:]] == values, (page,table,values)
        result[page] = sum(map(len,values))
    return result


def co_curve(method):
    name = f"CH3_CO-01_{method}_run3"
    case = ROOT/"runs/v2ch3"/name
    trace = rows(case/"traj"/(name+".csv"))
    agree([r["t"] for r in trace], TIMES, name)
    meta, = [m for m in rows(ROOT/"manifests/v2ch3.csv") if m["name"] == name]
    actors = dimensions(meta)
    result = []
    for r in trace:
        ego = rectangle(*(float(r["ego_"+k]) for k in ("x","y","yaw")),4.69,1.85)
        result.append(min(clearance(ego,rectangle(*(float(r[p+k]) for k in ("x","y","yaw")),length,width))
                          for p,length,width in actors if r[p+"valid"] == "1"))
    return result


def check_chart(chart,sheet,series):
    axes = {ax.find("./{*}axPos").get("val"):ax for ax in chart.findall(".//{*}valAx")}
    for side, lower, upper in (("b",0,30),("l",0,max(max(data) for _,_,_,data in series))):
        scale = axes[side].find("./{*}scaling")
        lo,hi = [float(scale.find("./{*}"+s).get("val")) for s in ("min","max")]
        assert lo <= lower and hi >= upper
        if side == "b":
            assert (lo,hi) == (0,30)
    actual = chart.findall(".//{*}scatterChart/{*}ser")
    assert len(actual) == len(series)
    for ser,(label,xcol,ycol,data) in zip(actual,series):
        assert ser.findtext("./{*}tx/{*}strRef/{*}strCache/{*}pt/{*}v") == label
        for role,col,src in (("xVal",xcol,TIMES),("yVal",ycol,data)):
            ref=ser.find("./{*}"+role+"/{*}numRef")
            assert ref.findtext("./{*}f").replace("'","") == f"{sheet}!${col}$2:${col}$1202"
            cache=ref.find("./{*}numCache")
            points=cache.findall("./{*}pt")
            assert cache.find("./{*}ptCount").get("val") == "1201"
            assert [int(p.get("idx")) for p in points] == list(range(1201))
            agree([p.findtext("./{*}v") for p in points],src,(label,role))


def co_chart(z, check_callouts=True):
    slide = slidepart(z,30)
    obj, = xml(z,slide).findall(".//{*}graphicData/{*}chart")
    chartpart = related(z,slide,obj.get(RID+"id"))
    chart=xml(z,chartpart)
    embed=related(z,chartpart,chart.find("./{*}externalData").get(RID+"id"))
    data = [("MCTS","A","B",co_curve("MCTS")),("DP","C","D",co_curve("DP"))]
    with ZipFile(io.BytesIO(z.read(embed))) as wb:
        assert wb.testzip() is None
        sheet,cells,inner=worksheet(wb)
    for series_name,xcol,ycol,values in data:
        assert cells[ycol+"1"] == series_name
        for col, expected in ((xcol,TIMES),(ycol,values)):
            agree([cells[col+str(i)] for i in range(2,1203)],expected,("xlsx",series_name,col))
    for c in (chart,inner):
        check_chart(c,sheet,data)
    if check_callouts:
        objects=shapes(xml(z,slide))
        speeds=[]
        for i,(name,_,_,values) in enumerate(data):
            smallest=min(values)
            first=TIMES[values.index(smallest)]
            callout=label(objects[105+i])
            assert f"{smallest:.2f} m" in callout and f"{first:g} s" in callout, (name,callout)
            metrics,=rows(ROOT/"runs/v2ch3"/f"CH3_CO-01_{name}_run3"/"metrics_v2ch3_carsim.csv")
            speeds.append(float(metrics["v_mean_kmh"]))
        assert all(f"{v:.2f}" in label(objects[107]) for v in speeds)
    return chartpart,embed


def scene25(z):
    part = xml(z,slidepart(z,25))
    byname = {p.find("./{*}nvSpPr/{*}cNvPr").get("name"):p for p in part.findall(".//{*}sp")}
    annotations = {k for k in byname if k.endswith("净距与纵向速度")}
    count = 0
    for meta in rows(ROOT/"manifests/v2ch3.csv"):
        if meta["method"]!="MCTS" or meta["run_id"]!="1":
            continue
        name,scene = meta["name"],meta["scenario"]
        with (ROOT/"runs/v2ch3"/name/"traj"/(name+".csv")).open(encoding="utf-8-sig",newline="") as f:
            first = next(csv.DictReader(f))
        assert float(first["t"]) == 0
        for prefix,length,width in dimensions(meta):
            actor=prefix[:-1]
            key=f"{scene} {actor} 净距与纵向速度"
            annotations.remove(key)
            psi = float(first[prefix+"yaw"])
            ego_yaw = float(first["ego_yaw"])
            dx = float(first[prefix+"x"])-float(first["ego_x"])
            projected = (4.69*abs(math.cos(ego_yaw)) + 1.85*abs(math.sin(ego_yaw)) +
                         length*abs(math.cos(psi)) + width*abs(math.sin(psi))) / 2
            gap = math.copysign(max(0,abs(dx)-projected),dx)
            speed = float(first[prefix+"vx"])*3.6
            expected = f"{round(gap,8):+.1f} / {round(speed,8):.1f}".replace("-","−")
            assert label(byname[key]) == expected, (key,expected,label(byname[key]))
            def box(element):
                tr=element.find("./{*}spPr/{*}xfrm")
                a,b=tr.find("./{*}off"),tr.find("./{*}ext")
                return [int(a.get("x")),int(a.get("y")),int(b.get("cx")),int(b.get("cy"))]
            tx,ty,tw,th=box(byname[key])
            x,y,w,h=box(byname[f"{scene} {actor} 车身"])
            assert abs(tx + tw/2 - x - w/2) < 2 and 0 < (ty-y-h)/12700 < 2
            count += 1
    assert not annotations and count==22
    return count


def relationships(z,part):
    folder,name=posixpath.split(part)
    location=posixpath.join(folder,"_rels",name+".rels")
    if location not in z.namelist():
        return []
    return [(r.get("Type").split("/")[-1], related(z,part,r.get("Id")))
            for r in xml(z,location) if r.get("TargetMode")!="External"]


def preservation(before,after,chartparts):
    assert before.namelist() == after.namelist()
    changed = {p for p in after.namelist() if before.read(p)!=after.read(p)}
    pages = len(xml(after,"ppt/presentation.xml").findall("./{*}sldIdLst/{*}sldId"))
    chapter = set(range(15,31))
    allowed = set(chartparts)
    for i in chapter:
        part = slidepart(after,i)
        allowed.add(part)
        allowed.update(loc for typ,loc in relationships(after,part) if typ=="notesSlide")
    dn = slidepart(after,29)
    allowed.update(loc for typ,loc in relationships(after,dn) if typ=="image")
    assert not changed-allowed, changed-allowed
    for i in set(range(1,pages+1))-chapter:
        assert slidepart(before,i)==slidepart(after,i)
        pending=[slidepart(after,i)]
        seen=set()
        while pending:
            part=pending.pop()
            if part in seen:
                continue
            assert part not in changed, (i,part)
            seen.add(part)
            pending.extend(loc for typ,loc in relationships(after,part) if typ not in ("slide","hyperlink"))
    return {"non_chapter_slides":pages-len(chapter),"changed_parts":sorted(changed),
            "unchanged_parts":len(after.namelist())-len(changed)}


def main():
    deck=WORK/"updated.pptx"
    expected=cell_values()
    with ZipFile(WORK/"source.pptx") as before, ZipFile(deck) as after:
        assert after.testzip() is None
        cells=tables(after,before,expected)
        vehicle_labels=scene25(after)
        chartparts=co_chart(after)
        for ext in ("png","svg"):
            asset="academic_dn_pairs."+ext
            assert after.read("ppt/media/"+asset) == (ROOT/"figures"/asset).read_bytes()
        audit=preservation(before,after,chartparts)
    result={"deck_sha256":hashlib.sha256(deck.read_bytes()).hexdigest(),"native_table_numeric_cells":cells,
            "vehicle_labels_with_distance_and_speed":vehicle_labels,
            "co_gap_series":2,"points_per_series":1201,"x_axis_seconds":[0,30],
            "chart_caches_checked":["PowerPoint","embedded Excel"],"editable_sheet_cells_checked":4804,**audit}
    (ROOT/"deck_qa.json").write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(result,ensure_ascii=False))


if __name__=="__main__":
    main()
