"""Build and verify the isolated runner with early planning risk for MCTS only."""
import csv
import json
import os
import subprocess
import tempfile
from pathlib import Path

from build_and_check import BASE, EXPERIMENTS, HERE, PARITY, digest


OUTPUT = EXPERIMENTS / "out/build/cutin_mcts_early_dp_current"
MCTS_GRID = "rp_mcts_early_risk_build_grid"
NATIVE_GRID = "rp_risk_build_grid"


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    cpp = EXPERIMENTS / "cpp_port"
    app = BASE / "CMakeFiles/rp_sim_runner.dir"
    core = BASE / "CMakeFiles/risk_planner.dir"
    cache = (BASE / "CMakeCache.txt").read_text(encoding="utf8").splitlines()
    compiler = Path(next(s.split("=", 1)[1] for s in cache if s.startswith("CMAKE_CXX_COMPILER:")))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ["PATH"])
    flags = ["-O3", "-DNDEBUG", "-std=c++1z", "@" + str(core / "includes_CXX.rsp"), "-I" + str(cpp / "sim")]
    libs = "@" + str(app / "linkLibs.rsp")
    static = ["-static", "-static-libgcc", "-static-libstdc++"]
    def run(*args, **kwargs):
        return subprocess.run([compiler, *args], cwd=BASE, env=env, check=True, **kwargs)

    planner = OUTPUT / "long_horizon_planner.obj"
    early = OUTPUT / "early_grid.obj"
    run(*flags, "-DRP_MCTS_EARLY_MAP", "-c", cpp / "src/long_horizon_planner.cpp", "-o", planner)
    run(*flags, "-D__wrap_rp_risk_build_grid=" + MCTS_GRID, "-c", HERE / "early_grid.cpp", "-o", early)
    verified = OUTPUT / "rp_sim_runner.verified.exe"
    run(*static, planner, early, "-Wl,--whole-archive", app / "objects.a", "-Wl,--no-whole-archive",
        libs, "-o", verified)

    references = {"MCTS": ("early_mcts_grid.csv", MCTS_GRID), "DP": ("experiment_matlab_grid.csv", NATIVE_GRID)}
    audit = {}
    with tempfile.TemporaryDirectory(dir=OUTPUT) as temp:
        temp = Path(temp)
        probe = temp / "probe.exe"
        source = (PARITY / "export_grid.cpp").read_text(encoding="utf8")
        wrappers = []
        for name in (MCTS_GRID, NATIVE_GRID):
            capture = temp / (name + ".cpp")
            capture.write_text(source.replace(NATIVE_GRID, name), encoding="utf8")
            wrappers.append(capture)
        run(*flags, *static, "-Wl,--wrap=" + MCTS_GRID, "-Wl,--wrap=" + NATIVE_GRID,
            *wrappers, PARITY.parent / "first_frame_inputs.cpp", planner, early,
            app / "sim/scenarios/scenario_engine.cpp.obj", app / "sim/scenarios/v2_scenarios.cpp.obj",
            libs, "-o", probe)
        for method, (matlab, symbol) in references.items():
            capture = temp / method
            capture.mkdir()
            environment = dict(env, PARITY_TMP=str(capture), RP_SAFETY_STAGE="3",
                               RP_MCTS_PROOF="1", RP_MCTS_PROOF_EDGES="720")
            case = "CH3_CI-01_" + method + "_run1"
            cmd = subprocess.run([probe, "v2ch3", case, "actual"], cwd=BASE, env=environment,
                                 capture_output=True, text=True, check=True)
            if (capture / "predictions.csv").read_bytes() != (PARITY / "shared_predictions.csv").read_bytes():
                raise ValueError("Predicted actors differ from the MATLAB input for " + case)
            with (PARITY / matlab).open(encoding="utf8", newline="") as file:
                expected = [[float(s) for s in row] for row in csv.reader(file)]
            with (capture / "nodes.csv").open(encoding="utf8", newline="") as file:
                grid = [float(r["all"]) for r in csv.DictReader(file)]
            if len(expected) != 60 or not all(len(row) == 150 for row in expected) or len(grid) != 9000:
                raise ValueError("Incorrect capture dimensions")
            err = max(abs(grid[j*60+i] - expected[i][j]) for j in range(150) for i in range(60))
            if err > 1e-12:
                raise ValueError(f"{method} MATLAB reference differs: max abs error {err}")
            audit[method] = dict(symbol=symbol, case=case, matlab=str(PARITY / matlab), grid_nodes=len(grid),
                                 grid_max_abs_error=err, opening=cmd.stdout.strip())
    exe = OUTPUT / "rp_sim_runner.exe"
    verified.replace(exe)
    evidence = dict(binary=str(exe), sha256=digest(exe), production_sha256=digest(BASE / "rp_sim_runner.exe"),
                    planner_source_sha256=digest(cpp / "src/long_horizon_planner.cpp"),
                    core_archive_sha256=digest(BASE / "librisk_planner.a"),
                    application_sha256=digest(app / "objects.a"), maps=audit)
    (OUTPUT / "map_routing_audit.json").write_text(json.dumps(evidence, indent=2), encoding="utf8")
    print(json.dumps(evidence, indent=2))


if __name__ == "__main__":
    main()
