"""Record first-cycle MCTS actions from both map variants, without moving the ego vehicle."""
import csv
import json
import os
from pathlib import Path
import subprocess
import tempfile

from build_and_check import BASE, EARLY, PARITY


ACTIONS = ("AK", "CK", "DK", "AL", "CL", "DL", "AR", "CR", "DR")
CUT_INS = {"CI-01", "BS-01", "CH-01", "CI-6", "CI-7", "S5-mixed"}


def main():
    cache = (BASE/"CMakeCache.txt").read_text(encoding="utf8").splitlines()
    compiler = Path(next(s.split("=", 1)[1] for s in cache if s.startswith("CMAKE_CXX_COMPILER:")))
    experiments = BASE.parents[2]
    cpp = experiments/"cpp_port"
    objects = BASE/"CMakeFiles/rp_sim_runner.dir"
    env = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ["PATH"])
    with tempfile.TemporaryDirectory(dir=EARLY) as tmp:
        probes = {}
        for label in ("current", "early"):
            probe = Path(tmp)/(label+".exe")
            flags = ["-Wl,--wrap=rp_risk_build_grid", EARLY/"early_grid.obj"] if label=="early" else []
            cmd = [compiler, "-std=c++1z", "-O3", "-DNDEBUG", "-static", "-I"+str(cpp/"include"),
                   "-I"+str(cpp/"sim"), *flags, PARITY.parent/"first_frame_inputs.cpp",
                   objects/"sim/scenarios/scenario_engine.cpp.obj", objects/"sim/scenarios/v2_scenarios.cpp.obj",
                   "@"+str(objects/"linkLibs.rsp"), "-o", probe]
            subprocess.run(cmd, cwd=BASE, env=env, check=True)
            probes[label] = probe
        records = []
        for suite in ("v2ch3", "v2ch5", "v2base", "ch5"):
            with (BASE/"manifests"/(suite+".csv")).open(encoding="utf-8-sig",newline="") as f:
                candidates = list(csv.DictReader(f))
            settings = dict(env, RP_MCTS_PROOF="0" if suite=="ch5" else "1", RP_MCTS_PROOF_EDGES="720",
                            RP_SAFETY_STAGE="3")
            for case in candidates:
                if case["scenario"] not in CUT_INS or case["planner_mode"] != "0":
                    continue
                row = {k:case[k] for k in ("name","scenario","method","run_id","planner_seed","prediction_mode")}
                row.update(suite=suite, proof_enabled=settings["RP_MCTS_PROOF"])
                for label, probe in probes.items():
                    result = subprocess.run([probe,suite,case["name"],"actual"], env=settings,
                                            capture_output=True, text=True, check=True)
                    line = next(l for l in result.stdout.splitlines() if l.startswith("CHOSEN,"))
                    _,name,_,status,n,*fields = line.split(",")
                    if name != case["name"] or len(fields) != int(n):
                        raise ValueError(line)
                    seq = [ACTIONS[int(v)] for v in fields]
                    row[label+"_status"] = int(status)
                    row[label+"_first"] = seq[0] if seq else ""
                    row[label+"_sequence"] = " ".join(seq)
                records.append(row)
    dest = experiments/"results_cpp/cutin_map_ab_20s"/"opening_action_pairs.csv"
    with dest.open("w",newline="",encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f,fieldnames=records[0].keys()); writer.writeheader(); writer.writerows(records)
    counts = {}
    for row in records:
        key = row["suite"]+"/"+row["scenario"]
        counts.setdefault(key, {})
        action = row["current_first"]+" -> "+row["early_first"]
        counts[key][action] = counts[key].get(action,0)+1
    print(json.dumps(counts, indent=2))


if __name__ == "__main__":
    main()
