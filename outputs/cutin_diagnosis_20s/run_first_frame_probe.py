"""Audit first-frame cost and action selection without advancing a plant."""
import csv
import os
from pathlib import Path
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
EXPERIMENTS = HERE.parents[1]
CPP = EXPERIMENTS / "cpp_port"
BUILD = EXPERIMENTS / "out/build/typical20_release"
ACTIONS = ("AK", "CK", "DK", "AL", "CL", "DL", "AR", "CR", "DR")


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError("Expected exactly one instrumentation site for " + old)
    return source.replace(old, new)


def compile_probe(temp, grid_reader=None):
    code = (CPP / "src/long_horizon_planner.cpp").read_text(encoding="utf8")
    code = replace_once(code, "    auto edge = [&]", "    double edge_terms[5]{};\n    auto edge = [&]")
    code = replace_once(code, "        return Rs + Rc + Re + Rf + Rlane;",
                        "        edge_terms[0]=Rs; edge_terms[1]=Rc; edge_terms[2]=Re;\n"
                        "        edge_terms[3]=Rf; edge_terms[4]=Rlane;\n"
                        "        return Rs + Rc + Re + Rf + Rlane;")
    anchor = "    BoundedSearchResult result;"
    code = replace_once(code, anchor, (HERE / "exact_first_frame.inc").read_text(encoding="utf8") + "\n" + anchor)
    # Mask only this actor's spatial soft-field input. Timed collision boxes use osx/osy from the full inputs.
    risk = """    auto soft_trajectories = trajs;
    if (const char *setting = std::getenv("PROBE_MASK_SOFT")) {
        const int slot = std::atoi(setting) - 1;
        if (slot >= 0 && slot < nv_use_) soft_trajectories[slot].n = 0;
    }
    const rp_status rst = rp_risk_build_grid(&cfg_.prisk, soft_trajectories.data()"""
    code = replace_once(code, "    const rp_status rst = rp_risk_build_grid(&cfg_.prisk, trajs.data()", risk)
    if grid_reader is not None:
        marker = "    if (rst != RP_OK) return rst;"
        code = replace_once(code, marker, marker + "\n" + grid_reader.read_text(encoding="utf8"))
    clone = temp / "long_horizon_instrumented.cpp"
    clone.write_text(code, encoding="utf-8")
    cache = (BUILD / "CMakeCache.txt").read_text(encoding="utf8").splitlines()
    def setting(key):
        return next(line.split("=", 1)[1] for line in cache if line.startswith(key + ":"))
    compiler = Path(setting("CMAKE_CXX_COMPILER"))
    libs = Path(setting("ACADOS_ROOT")) / "lib"
    objects = BUILD / "CMakeFiles/rp_sim_runner.dir/sim/scenarios"
    binary = temp / "first_frame_probe.exe"
    command = [compiler, "-O3", "-std=c++1z", "-DNDEBUG", "-static", "-static-libgcc", "-static-libstdc++",
               *["-I" + str(CPP / name) for name in ("sim", "include", "src")],
               HERE / "first_frame_inputs.cpp", clone, objects / "scenario_engine.cpp.obj",
               objects / "v2_scenarios.cpp.obj", BUILD / "librisk_planner.a",
               *[libs / (name + ".lib") for name in ("acados", "hpipm", "blasfeo")], "-o", binary]
    environment = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ["PATH"])
    subprocess.run(command, check=True, env=environment)
    return binary


def write(name, rows):
    with (HERE / name).open("w", newline="", encoding="utf-8-sig") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def evaluate(executable, scene, seed, change):
    name = f"CH3_{scene}_MCTS_run{seed}"
    env = dict(os.environ, RP_MCTS_PROOF="1", RP_MCTS_PROOF_EDGES="720", RP_SAFETY_STAGE="3", PROBE_EXACT="1")
    if change.startswith("mask_soft"):
        env["PROBE_MASK_SOFT"] = change[len("mask_soft"):]
    else:
        env.pop("PROBE_MASK_SOFT", None)
    run = subprocess.run([executable, "v2ch3", name, change], env=env, capture_output=True, text=True, check=True)
    rows = []
    for line in run.stdout.splitlines():
        fields = line.split(",")
        if fields[0] == "CHOSEN":
            assert fields[3:5] == ["0", "6"], line
            chosen = " ".join(ACTIONS[int(code)] for code in fields[5:])
        elif fields[0] == "FULL":
            costs = [float(v) for v in fields[9:14]]
            rows.append(dict(case=name, condition=change, comparison=fields[1], root=ACTIONS[int(fields[2])],
                             sequence=" ".join(ACTIONS[int(v)] for v in fields[3:9]),
                             risk=costs[0], collision=costs[1], speed=costs[2], switch=costs[3],
                             centerline=costs[4], total=round(sum(costs), 8),
                             stage_endpoint_y_m=" ".join(fields[14:20])))
    best = min((r for r in rows if r["comparison"] == "best"), key=lambda r: r["total"])
    actual = next(r for r in rows if r["comparison"] == "best" and r["sequence"] == chosen)
    assert abs(actual["total"] - best["total"]) < 1e-6, (name, change, actual, best)
    return rows, dict(case=name, condition=change, chosen=chosen, total=actual["total"])


def main():
    decisions, costs = [], []
    with tempfile.TemporaryDirectory(prefix="risk_cutin_cost_") as work:
        probe = compile_probe(Path(work))
        for scene, slots in (("CI-01", 3), ("BS-01", 4), ("CH-01", 4)):
            for seed in (1, 2, 3):
                changes = ["actual", "no_event", "no_risk"]
                for i in range(1, slots + 1):
                    changes.extend((f"drop{i}", f"mask_soft{i}", f"only{i}"))
                for change in changes:
                    data, decision = evaluate(probe, scene, seed, change)
                    costs.extend(data)
                    decisions.append(decision)
    write("first_frame_decisions.csv", decisions)
    write("first_frame_costs.csv", costs)
    print(f"{len(decisions)} first-frame comparisons; {len(costs)} feasible cost records")


if __name__ == "__main__":
    main()
