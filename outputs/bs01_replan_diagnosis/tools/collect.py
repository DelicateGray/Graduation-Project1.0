"""Build isolated MCTS-only early-map instrumentation, replay two live CarSim cases and check the traces."""
import argparse
import csv
import json
import os
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
EXP = ROOT.parents[1]
CPP = EXP / "cpp_port"
BASE = EXP / "out/build/typical20_release"
WORK = ROOT / "probe" / "build"
SEEDS = (1, 2)
ACTIONS = ("AK","CK","DK","AL","CL","DL","AR","CR","DR")


def one(src, old, new):
    if src.count(old) != 1:
        raise ValueError("Missing or ambiguous instrumentation site " + old)
    return src.replace(old, new)


def build(counterfactual=False):
    build_dir=ROOT/("counterfactual" if counterfactual else "probe")/"build"
    build_dir.mkdir(parents=True, exist_ok=True)
    src = CPP / "src"
    code = (src / "long_horizon_planner.cpp").read_text(encoding="utf8")
    code = one(code, '#include "long_horizon_planner.hpp"', '''#include "long_horizon_planner.hpp"
#include <fstream>
#include <iomanip>
#include <stdexcept>
extern "C" rp_status __wrap_rp_risk_build_grid(const rp_risk_params *, const rp_polyline *, int, double, double *, double *, double *);
''')
    if "auto build_grid = rp_risk_build_grid;" in code:
        code=one(code,"auto build_grid = rp_risk_build_grid;",
                 "auto build_grid = cfg_.planner_mode == RP_PLANNER_MCTS ? __wrap_rp_risk_build_grid : rp_risk_build_grid;")
    else:
        code = one(code, "const rp_status rst = rp_risk_build_grid(", """const auto map_builder = cfg_.planner_mode == RP_PLANNER_MCTS ? __wrap_rp_risk_build_grid : rp_risk_build_grid;
    const rp_status rst = map_builder(""")
    code = one(code, "    auto edge = [&]", "    std::array<double,5> audit_terms{}; int audit_step=0;\n    auto edge = [&]")
    code = one(code, "                mlast = m;", "                mlast = m; audit_step=g;")
    code = one(code, "        return Rs + Rc + Re + Rf + Rlane;",
               "        audit_terms={Rs,Rc,Re,Rf,Rlane};\n        return Rs + Rc + Re + Rf + Rlane;")
    anchor = "        if (!feasible) return result.infeasible"
    diagnostic=(HERE / "audit_roots.inc").read_text(encoding="utf8")
    if counterfactual:
        code=one(code,"    std::array<double,5> audit_terms{};", "    bool audit_nearest=false;\n    std::array<double,5> audit_terms{};")
        code=one(code, "const double dd = smp_d[m] - cfg_.ref_lane_y;", """
                const int nearest_lane=std::max(-1,std::min(1,static_cast<int>(std::llround(smp_d[m]/LW))));
                const double dd = smp_d[m] - (audit_nearest ? nearest_lane*LW : cfg_.ref_lane_y);""")
        diagnostic=one(diagnostic,"            using State", "            audit_nearest=true;\n            using State")
        diagnostic=one(diagnostic, "                    best.value=result.root_lower[root];", """
                    State current=start;
                    double ret=0.,disc=1.;
                    int previous=ctx.last_action;
                    for (int k=0;k<H;++k) {
                        bool failed=false;
                        ret+=disc*edge(current.data(),best.path[k],previous,k+1,current.data(),failed);
                        if(failed) throw std::runtime_error("Changed geometry in counterfactual");
                        previous=best.path[k];
                        disc*=C.gamma;
                    }
                    best.value=ret;""")
        diagnostic+="\n        audit_nearest=false;\n"
    code = one(code, anchor, diagnostic + "\n" + anchor)
    (build_dir / "planner.cpp").write_text(code, encoding="utf8")
    search = (src / "bounded_search.hpp").read_text(encoding="utf8")
    search = one(search, "    std::vector<int> actions;", "    std::array<std::vector<int>,9> audit_witness;\n    std::vector<int> actions;")
    anchor = "            result.root_lower[a] = tree[c].lower;"
    search = one(search, anchor, anchor + """
            if (tree[c].best_leaf >= 0) {
                result.audit_witness[a].resize(horizon);
                int id=tree[c].best_leaf;
                for(int d=horizon-1;d>=0;--d) {
                    result.audit_witness[a][d]=tree[id].action;
                    id=tree[id].parent;
                }
            }""")
    (build_dir / "bounded_search.hpp").write_text(search, encoding="utf8")
    proof = (src / "depth_first_proof.hpp").read_text(encoding="utf8")
    anchor = "        result.root_lower[result.actions.front()] = best;"
    proof = one(proof, anchor, anchor+"\n        result.audit_witness[result.actions.front()]=result.actions;")
    (build_dir / "depth_first_proof.hpp").write_text(proof, encoding="utf8")
    cache = (BASE/"CMakeCache.txt").read_text(encoding="utf8").splitlines()
    compiler = Path(next(s.split("=",1)[1] for s in cache if s.startswith("CMAKE_CXX_COMPILER:")))
    env = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ["PATH"])
    target = BASE / "CMakeFiles/rp_sim_runner.dir"
    binary = build_dir / "rp_sim_runner.exe"
    subprocess.run([compiler, "-O3","-DNDEBUG","-std=c++1z","-static","-static-libgcc","-static-libstdc++",
                    "-I"+str(CPP/"include"),"-I"+str(src),build_dir/"planner.cpp",
                    EXP/"scripts/cutin_early_map/early_grid.cpp", "-Wl,--whole-archive",target/"objects.a",
                    "-Wl,--no-whole-archive","@"+str(target/"linkLibs.rsp"),"-o",binary],
                   cwd=BASE, env=env, check=True)
    return binary


def load_csv(path):
    with path.open(encoding="utf-8-sig",newline="") as file:
        return list(csv.DictReader(file))


def run(seed, exe, counterfactual=False):
    case=f"CH3_BS-01_MCTS_run{seed}"
    work=ROOT/("counterfactual" if counterfactual else "probe")/case
    work.mkdir(exist_ok=True)
    stage_dir=tempfile.TemporaryDirectory(prefix="bs01_diag_")
    staged=Path(stage_dir.name)/"rp_sim_runner.exe"
    shutil.copyfile(exe,staged)
    rows_file=work/"roots.csv"
    rows_file.write_text("",encoding="utf8")
    env=dict(os.environ,RP_MCTS_PROOF="1",RP_MCTS_PROOF_EDGES="720",RP_SAFETY_STAGE="3",RP_MCTS_TRACE="1",
             RP_AUDIT_ROWS=str(rows_file))
    if seed==1: env["RP_AUDIT_TERMINAL"]="1"
    cmd=[staged,"--typical","--suite","v2ch3","--case",case,"--plant","carsim","--sim-template",
         EXP/"MCTS_risk-based-CBF_exp","--out",work,"--keep-erd","--viewer","--save-traj"]
    with stage_dir, (work/"runner.log").open("wb") as out, (work/"search.log").open("wb") as err:
        subprocess.run(cmd,env=env,stdout=out,stderr=err,check=True)
    gold=EXP/"results_cpp/cutin_map_ab_20s/carsim/early/runs/v2ch3"/case
    rows=load_csv(work/"traj"/(case+".csv"))
    reference=load_csv(gold/"traj"/(case+".csv"))
    if len(rows)!=801 or len(reference)!=801: raise AssertionError("Incomplete trajectory")
    for a,b in zip(rows,reference):
        if any(a[k]!=b[k] for k in a if k!="solve_ms"):
            raise AssertionError([(k,a[k],b[k]) for k in a if a[k]!=b[k]])
    if (gold/(case+".jsonl")).read_bytes() != (work/(case+".jsonl")).read_bytes():
        raise AssertionError("Published planning/reference/agent/MPC visualization frames differ")
    costs=load_csv(rows_file)
    stamps={round(float(r["t_s"]),2) for r in costs}
    if len(stamps)!=41 or {k*.5 for k in range(41)}!=stamps: raise AssertionError(stamps)
    for t in stamps:
        current=[r for r in costs if round(float(r["t_s"]),2)==t]
        for kind in ("retained","exact","constant"):
            assert sorted(int(r["first"]) for r in current if r["kind"]==kind)==list(range(9))
        for r in current:
            if r["status"]!="feasible": continue
            total=sum(float(r[k]) for k in ("Jrisk","Jcollision","Jspeed","Jswitch","Jlane"))
            assert abs(total-float(r["Jtotal"]))<1e-7
            if r["kind"]=="retained":
                if not counterfactual: assert abs(total-float(r["online_root_cost_ub"]))<1e-7
                exact=next(s for s in current if s["kind"]=="exact" and s["first"]==r["first"])
                assert float(exact["Jtotal"])<=total+1e-7
    proof=dict(case=case,trajectory_rows=len(rows),identical_trajectory_columns=[k for k in rows[0] if k!="solve_ms"],
               identical_viewer_jsonl=True,identical_viewer_frames=201,frames=len(stamps),root_rows=len(costs))
    (work/"checks.json").write_text(json.dumps(proof,indent=2),encoding="utf8")
    print(case,proof["root_rows"],"rows verified",flush=True)


def combine(counterfactual=False):
    combined=[]
    for seed in SEEDS:
        case=f"CH3_BS-01_MCTS_run{seed}"
        for row in load_csv(ROOT/("counterfactual" if counterfactual else "probe")/case/"roots.csv"):
            row["first"]=ACTIONS[int(row["first"])]
            row["chosen"]=ACTIONS[int(row["chosen"])]
            previous=int(row["previous"])
            row["previous"]=ACTIONS[previous] if previous>=0 else ""
            row["sequence"]=" ".join(ACTIONS[int(a)] for a in row["sequence"].split())
            row["t_s"]=round(float(row["t_s"]),3)
            if counterfactual:
                for key in ("chosen","certificate","online_root_cost_lb","online_root_cost_ub"):
                    row["original_"+key]=row.pop(key)
            combined.append(dict(run=seed,**row))
    target="counterfactual_nearest_lane.csv" if counterfactual else "candidate_costs.csv"
    with (ROOT/target).open("w",encoding="utf-8-sig",newline="") as file:
        writer=csv.DictWriter(file,fieldnames=combined[0].keys())
        writer.writeheader()
        writer.writerows(combined)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--combine",action="store_true")
    parser.add_argument("--nearest-lane",action="store_true", help="Only the audit DFS uses the nearest-lane penalty")
    args=parser.parse_args()
    if not args.combine:
        binary=build(args.nearest_lane)
        with ThreadPoolExecutor(max_workers=2) as pool:
            list(pool.map(lambda seed:run(seed,binary,args.nearest_lane),SEEDS))
    combine(args.nearest_lane)
