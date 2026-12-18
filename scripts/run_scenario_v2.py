"""Run the typical CarSim experiments; use --historical to reproduce the archived matrix."""
import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

EXP = Path(__file__).resolve().parents[1]
SUITES = {"v2ch3": 120, "v2ch4": 216, "v2ch5": 84, "v2base": 140}
HIGHWAY = {"v2ch3": 96, "v2ch4": 189, "v2ch5": 72, "v2base": 120}
TEMPLATE = EXP / "MCTS_risk-based-CBF_exp"
QUANTILES = EXP / "scenarios/scenario_quantiles.csv"
HISTORICAL = EXP / "results_cpp/scenario_v2/batch"


def regression_case(suite, row):
    scenario, method = row["scenario"], row["method"]
    family = scenario.split("-")[0]
    return ((suite == "v2ch3" and method == "MCTS" and family in ("LC", "CO")) or
            (suite == "v2ch4" and method == "full" and (family == "BR" or scenario == "CI-7")) or
            (suite == "v2ch5" and method == "joint" and family in ("CO", "DN")))


def match_archived_inputs(cases, reference):
    archived = {(suite, r["name"]): r for suite in SUITES
                for r in records(reference / "manifests" / (suite + ".csv"))}
    for suite, row in cases:
        if archived.get((suite, row["name"])) != row:
            raise ValueError(f"Archived experiment inputs differ: {row['name']}")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def records(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def audit_vehicle(root):
    """Match the full parameter deck archived by CarSim against the chapter template for each case."""
    model=json.loads((root/"model.json").read_text(encoding="utf-8"))
    template=(TEMPLATE/"carsim_input/Run_all.par").read_bytes().splitlines()
    cases=0
    loaded_decks=set()
    counts = model.get("suite_counts") if model.get("scenario_scope") == "engineering_typical" else (
        HIGHWAY if model.get("scenario_scope") == "highway" else SUITES)
    for suite,expected_count in counts.items():
        rows=records(root/"manifests"/(suite+".csv"))
        if len(rows)!=expected_count:
            raise ValueError(f"Missing cases in {suite}")
        for row in rows:
            if model.get("regression_only") and not regression_case(suite, row):
                continue
            name=row["name"]
            case=root/"runs"/suite/name
            stamp=json.loads((case/"execution.json").read_text(encoding="utf-8"))
            if not stamp["verified"] or stamp["signature"]!=model["signature"]:
                raise ValueError(f"Missing verified run with matching inputs: {name}")
            loaded=case/"carsim_tmp"/name/"out/LastRun_all.par"
            raw=loaded.read_bytes()
            actual=raw.splitlines()
            if len(actual)!=len(template):
                raise ValueError(f"Parameter deck length differs in {name}")
            settings={b"SPEED_TARGET_CONSTANT":3.6*float(row["ego_v_mps"]),
                      b"MU_ROAD_CONSTANT":float(row["mu"]), b"TSTOP":max(float(row["stop_time_s"])+2,50)}
            found=set()
            for baseline,line in zip(template,actual):
                key=baseline.partition(b" ")[0]
                if key in settings:
                    label,_,value=line.partition(b" ")
                    if label!=key or abs(float(value)-settings[key])>1e-6:
                        raise ValueError(f"Incorrect runtime setting {key!r} in {name}")
                    found.add(key)
                elif line!=baseline:
                    raise ValueError(f"CarSim archived a different model in {name}")
            if found!=settings.keys():
                raise ValueError(f"Runtime settings missing in {name}")
            loaded_decks.add(hashlib.sha256(raw).hexdigest())
            cases+=1
    audit=dict(verified_parameter_decks=cases,lines_per_deck=len(template),
               loaded_deck_sha256=sorted(loaded_decks),template_sha256=sha(TEMPLATE/"carsim_input/Run_all.par"),
               batch_signature=model["signature"],variable_run_fields=["TSTOP","SPEED_TARGET_CONSTANT","MU_ROAD_CONSTANT"])
    write_json(root/"vehicle_audit.json",audit)
    print(f"Checked {cases} CarSim-archived parameter decks against the chapter template.",flush=True)


def get_manifests(exe, root, include_ramp=False):
    cases = []
    folder = root / "manifests"
    folder.mkdir(parents=True, exist_ok=True)
    for suite, expected in SUITES.items():
        path = folder / (suite + ".csv")
        with tempfile.TemporaryDirectory(dir=folder) as temp:
            catalog = Path(temp) / path.name
            subprocess.run([exe, "--suite", suite, "--plant", "carsim", "--quantiles", QUANTILES,
                            "--manifest", catalog], check=True)
            rows = records(catalog)
        if len(rows) != expected or len({r["name"] for r in rows}) != expected:
            raise ValueError(f"{suite} case count or duplicate ID")
        if not include_ramp:
            rows = [r for r in rows if r["scenario"].split("-")[0] != "MG"]
            if len(rows) != HIGHWAY[suite]:
                raise ValueError(f"Unexpected highway case count in {suite}: {len(rows)}")
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        paired = {}
        for r in rows:
            key = (r["scenario"], r["run_id"])
            scene = tuple(r[k] for k in ("ego_x_m","ego_y_m","ego_v_mps","mu","n_actors",
                                        "route","actors","stop_time_s"))
            if paired.setdefault(key, scene) != scene:
                raise ValueError(f"unpaired scenario parameters: {suite} {key}")
            cases.append((suite,r))
    return cases


def license_manager():
    existing = subprocess.check_output(["tasklist", "/FI", "IMAGENAME eq cslm.exe", "/NH"],
                                       creationflags=subprocess.CREATE_NO_WINDOW)
    if b"cslm.exe" in existing.lower():
        return None
    manager = subprocess.Popen([r"G:\Carsim2020\Programs\cslm.exe", "-min"],
                               creationflags=subprocess.CREATE_NO_WINDOW)
    time.sleep(3)
    return manager


def execute(job, root, exe, signature, stage=None, engineering_typical=False, save_viewer=False):
    suite, case = job
    name = case["name"]
    work = root / "runs" / suite / name
    work.mkdir(parents=True, exist_ok=True)
    stamp = work / "execution.json"
    if stamp.exists():
        prior = json.loads(stamp.read_text(encoding="utf-8"))
        if prior["signature"] != signature:
            raise ValueError(f"run settings changed, use a fresh --output directory: {work}")
        if prior["verified"] and (work / "traj" / (name+".csv")).is_file():
            return prior
    log = work / "runner.log"
    cmd = [exe,"--plant","carsim","--suite",suite,"--case",name,"--out",work,
           "--sim-template",TEMPLATE,"--save-traj","--keep-erd"]
    cmd += ["--typical"] if engineering_typical else ["--quantiles", QUANTILES]
    if save_viewer:
        cmd.append("--viewer")
    with log.open("wb") as f:
        env = os.environ.copy()
        if stage is not None:
            env["RP_SAFETY_STAGE"] = str(stage)
        rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=env).returncode
    return verify_run(work, suite, name, signature, rc, stage)


def verify_run(work, suite, name, signature, rc, stage):
    """Validate on-disk vehicle and trajectory evidence, also for already completed runs."""
    log = work / "runner.log"
    stamp = work / "execution.json"
    reason = ""
    try:
        if rc:
            raise ValueError(f"runner exit {rc}: " + log.read_text(encoding="utf-8",errors="replace")[-750:])
        # stdout and diagnostic stderr share one file. A buffered stdout line can
        # follow a partial stderr line when detailed planner tracing is enabled.
        if stage and not any(
            line.endswith(f"[safety] stage={stage}")
            for line in log.read_text(encoding="utf-8", errors="replace").splitlines()
        ):
            raise ValueError("The running program did not confirm the requested safety stage.")
        metrics = records(work / ("metrics_"+suite+"_carsim.csv"))
        if len(metrics)!=1 or metrics[0]["name"]!=name or metrics[0]["plant"]!="carsim":
            raise ValueError("wrong case or plant")
        if metrics[0]["error"]!="0" or metrics[0]["metrics_valid"]!="1":
            raise ValueError(metrics[0]["error_message"] or "invalid metrics")
        plantlog = work / "carsim_tmp" / name / "out/LastRun_log.txt"
        history = plantlog.read_text(encoding="latin1")
        if "Run made by CarSim 2020.0" not in history or "Vehicle: Assembly; { GPH } dongfeng" not in history:
            raise ValueError("CarSim version or vehicle assembly not verified")
        traj = work / "traj" / (name+".csv")
        with traj.open(encoding="utf-8") as t:
            samples = csv.DictReader(t)
            first = next(samples)
            last = first
            for last in samples:
                pass
            if abs(float(first["t"]))>1e-6 or not float(last["t"])>0:
                raise ValueError("empty trajectory")
            if abs(float(last["t"])-float(metrics[0]["t_end"]))>0.001:
                raise ValueError("trajectory/metrics end times differ")
    except (OSError,ValueError,KeyError,StopIteration) as exc:
        reason = str(exc)
    result = dict(name=name, suite=suite, signature=signature, returncode=rc,
                  verified=not reason, reason=reason)
    write_json(stamp,result)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=4,choices=range(1,9))
    parser.add_argument("--exe",type=Path)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--include-ramp",action="store_true",help="Reproduce the historical highway and ramp matrix")
    parser.add_argument("--pilot",action="store_true",help="Run CI-7 regression and 5-actor DN only")
    parser.add_argument("--stage",type=int,choices=range(4),
                        help="Use archived original (0), footprint (1), early braking (2), or solver fallback (3)")
    parser.add_argument("--regression",action="store_true",help="Run all original seeds of the 33 targeted core-method cases")
    parser.add_argument("--audit-only",action="store_true",help="Verify parameter decks already archived by CarSim")
    args=parser.parse_args()
    if args.regression and (args.pilot or args.include_ramp):
        parser.error("--regression is a separate highway suite selection")
    if args.regression and args.stage is None:
        parser.error("--regression requires an explicit --stage")
    build_name = "v2_carsim" if args.stage == 0 or args.include_ramp else "highway_revised"
    exe=(args.exe or EXP/"out/build"/build_name/"rp_sim_runner.exe").resolve()
    batch_dir = EXP / "results_cpp/scenario_v2"
    root = (args.output or batch_dir / ("batch" if args.audit_only or args.include_ramp else "batch_highway")).resolve()
    if args.audit_only:
        audit_vehicle(root)
        return 0
    root.mkdir(parents=True,exist_ok=True)
    if args.stage is None and not args.include_ramp:
        args.stage = 3
    generated = TEMPLATE/("c_generated_code_5obs_footprint" if args.stage else "c_generated_code_5obs")
    evidence={str(p):sha(p) for p in [exe,TEMPLATE/"simfile.sim",TEMPLATE/"carsim_input/Run_all.par",QUANTILES,
                                      generated/"acados_solver_cbf_mpc_model.h"]}
    signature=hashlib.sha256(json.dumps(evidence,sort_keys=True).encode()).hexdigest()
    metadata=root/"model.json"
    scope = "all" if args.include_ramp else "highway"
    if args.stage is not None:
        settings = dict(safety_stage=args.stage,regression_only=args.regression)
        signature=hashlib.sha256((signature+json.dumps(settings,sort_keys=True)).encode()).hexdigest()
        archive=json.loads((HISTORICAL/"model.json").read_text(encoding="utf8"))
        baseline_sha=next(v for k,v in archive["sha256"].items() if k.endswith("rp_sim_runner.exe"))
        if (sha(exe)==baseline_sha) != (args.stage==0):
            raise SystemExit("Stage 0 requires the archived executable; stages 1–3 require a rebuilt executable.")
    else:
        settings = {}
    if metadata.exists():
        previous = json.loads(metadata.read_text(encoding="utf-8"))
        if previous["signature"] != signature or previous.get("scenario_scope", "all") != scope:
            raise SystemExit("Model inputs or scenario scope differ. Use a separate batch directory.")
    write_json(metadata,dict(signature=signature,sha256=evidence,plant="CarSim 2020.0",
                             assembly="dongfeng",dynamics_step_s=0.001,controller_step_s=0.025,
                             mcts_hold_speed="speed at entry to each CK/CL/CR action",
                             max_parallel_cases=args.workers,scenario_scope=scope,**settings))
    cases=get_manifests(exe,root,args.include_ramp)
    if args.stage is not None:
        match_archived_inputs(cases,HISTORICAL)
    if args.regression:
        cases=[job for job in cases if regression_case(*job)]
        if len(cases) != 33:
            raise ValueError(f"Expected 33 paired targeted cases, got {len(cases)}")
    priority={"CH4_CI-7_full_run1":0,"CH3_DN-01_DP_run1":1,"CH4_MG-01_full_run1":2}
    cases.sort(key=lambda item:(priority.get(item[1]["name"],3),int(item[1]["run_id"]),
                                item[1]["scenario"].split("-")[0],item[0],item[1]["name"]))
    if args.pilot:
        cases=[job for job in cases if job[1]["name"] in priority][:2]
    print(f"Scheduled {len(cases)} CarSim cases; isolated output per case",flush=True)
    manager=license_manager()
    try:
        # A per-invocation staging directory avoids low-integrity project-volume DLL loading.
        with tempfile.TemporaryDirectory(prefix="rp_v2_carsim_") as folder:
            staged=Path(folder)/"rp_sim_runner.exe"
            shutil.copy2(exe,staged)
            def run(job):
                return execute(job,root,staged,signature,args.stage)
            first=run(cases[0])
            print(f"Preflight {first['name']}: {first['verified']} {first['reason']}",flush=True)
            if not first["verified"]:
                return 2
            errors=[]
            workers=args.workers
            probes=cases[1:1+workers]
            with ThreadPoolExecutor(max_workers=workers) as pool:
                trials=list(pool.map(run,probes))
            for probe,result in zip(probes,trials):
                if not result["verified"]:
                    errors.append(probe)
                    workers=1
                    print(f"Parallel probe failed, retry serially: {result['reason']}",flush=True)
            print(f"Concurrent verification complete, {workers} worker(s)",flush=True)
            with ThreadPoolExecutor(max_workers=workers) as pool:
                tasks={pool.submit(run,job):job for job in cases[1+len(probes):]}
                for i,future in enumerate(as_completed(tasks),2+len(probes)):
                    result=future.result()
                    if not result["verified"]:
                        errors.append(tasks[future])
                    if not result["verified"] or i%20==0 or i==len(cases):
                        print(f"{i}/{len(cases)} {result['name']} verified={result['verified']} {result['reason']}",flush=True)
            failures=[job[1]["name"] for job in errors if not run(job)["verified"]]
            print(f"Verified {len(cases)-len(failures)}/{len(cases)}. Failed: {failures}",flush=True)
            if not failures and not args.pilot:
                audit_vehicle(root)
            return int(bool(failures))
    finally:
        if manager and manager.poll() is None:
            manager.terminate()
            manager.wait(timeout=15)

if __name__=="__main__":
    if "--historical" in sys.argv[1:]:
        sys.argv.remove("--historical")
        raise SystemExit(main())
    from run_typical_defense import main as run_typical
    if "--help" in sys.argv[1:] or "-h" in sys.argv[1:]:
        print("Historical reproduction options: run_scenario_v2.py --historical --help\n")
    run_typical()
