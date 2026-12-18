"""Relink the unchanged 20 s runner objects with the early-map implementation and check it."""
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
EXPERIMENTS = HERE.parents[1]
BASE = EXPERIMENTS / "out/build/typical20_release"
EARLY = EXPERIMENTS / "out/build/cutin_early_map_ab"
PARITY = EXPERIMENTS / "outputs/cutin_diagnosis_20s/matlab_parity"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    EARLY.mkdir(exist_ok=True, parents=True)
    cache = (BASE / "CMakeCache.txt").read_text(encoding="utf8").splitlines()
    compiler = Path(next(s.split("=", 1)[1] for s in cache if s.startswith("CMAKE_CXX_COMPILER:")))
    environment = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ["PATH"])
    cpp = EXPERIMENTS / "cpp_port"
    flags = ["-O3", "-DNDEBUG", "-std=c++1z", "-I"+str(cpp/"include"), "-I"+str(cpp/"sim")]
    obj = EARLY / "early_grid.obj"
    wrapped = "-Wl,--wrap=rp_risk_build_grid"
    target_dir = BASE / "CMakeFiles/rp_sim_runner.dir"
    libs = ["@"+str(target_dir/"linkLibs.rsp")]
    static = ["-static", "-static-libgcc", "-static-libstdc++"]
    def run(command, **kwargs):
        return subprocess.run(command, cwd=BASE, env=environment, check=True, **kwargs)
    run([compiler, *flags, "-c", HERE/"early_grid.cpp", "-o", obj])
    staged = EARLY / "rp_sim_runner.verified.exe"
    run([compiler, *static, wrapped, obj, "-Wl,--whole-archive", target_dir/"objects.a",
         "-Wl,--no-whole-archive", *libs, "-o", staged])
    with tempfile.TemporaryDirectory(dir=EARLY) as temp:
        work = Path(temp)
        # Capture the actual planning input and output of the same compiled map object.
        # Rename only its exported symbol in the probe so the capture shim can delegate to it.
        kernel = work / "kernel_probe.obj"
        run([compiler.parent/"objcopy.exe", "--redefine-sym",
             "__wrap_rp_risk_build_grid=rp_early_kernel", obj, kernel])
        capture = (PARITY/"export_grid.cpp").read_text(encoding="utf8")
        (work/"capture.cpp").write_text(capture.replace("__real_rp_risk_build_grid", "rp_early_kernel"),
                                         encoding="utf8")
        run([compiler, *flags, *static, wrapped, work/"capture.cpp",
             PARITY.parent/"first_frame_inputs.cpp", kernel,
             target_dir/"sim/scenarios/scenario_engine.cpp.obj", target_dir/"sim/scenarios/v2_scenarios.cpp.obj",
             *libs, "-o", work/"opening.exe"])
        environment.update(RP_MCTS_PROOF="1", RP_MCTS_PROOF_EDGES="720", RP_SAFETY_STAGE="3", PARITY_TMP=temp)
        case = "CH3_CI-01_MCTS_run1"
        chosen = run([work/"opening.exe", "v2ch3", case, "actual"], capture_output=True, text=True).stdout
        if f"CHOSEN,{case},actual,0,6,1,1,1,1,1,1" not in chosen:
            raise RuntimeError(chosen)
        if (work/"predictions.csv").read_bytes() != (PARITY/"shared_predictions.csv").read_bytes():
            raise ValueError("Initial input differs from the MATLAB parity test")
        with (PARITY/"early_mcts_grid.csv").open(encoding="utf8",newline="") as src:
            expected = [[float(s) for s in row] for row in csv.reader(src)]
        with (work/"nodes.csv").open(encoding="utf8",newline="") as src:
            grid = [float(r["all"]) for r in csv.DictReader(src)]
        assert len(expected) == 60 and all(len(row) == 150 for row in expected) and len(grid) == 9000
        err = max(abs(grid[j*60+i] - expected[i][j]) for j in range(150) for i in range(60))
        if err > 1e-12: raise ValueError(f"MATLAB early-grid mismatch: {err}")
    exe = EARLY / "rp_sim_runner.exe"
    staged.replace(exe)
    evidence = dict(baseline=str(BASE/"rp_sim_runner.exe"), baseline_sha256=digest(BASE/"rp_sim_runner.exe"),
                    early=str(exe), early_sha256=digest(exe), core_library_sha256=digest(BASE/"librisk_planner.a"),
                    app_objects_sha256=digest(target_dir/"objects.a"), map_source_sha256=digest(HERE/"early_grid.cpp"),
                    matlab_grid=str(PARITY/"early_mcts_grid.csv"), grid_points=len(grid), max_abs_grid_error=err,
                    seed1_CI01_actions=[1]*6)
    (EARLY/"map_build_audit.json").write_text(json.dumps(evidence,indent=2),encoding="utf8")
    print(json.dumps(evidence,indent=2))


if __name__ == "__main__":
    main()
