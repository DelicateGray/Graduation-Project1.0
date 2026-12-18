"""Compare two original MATLAB maps with the production C++ map at one actual root."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
EXP = HERE.parents[2]
BUILD = EXP / "out/build/typical20_release"
CPP = EXP / "cpp_port"


def run():
    cache = (BUILD / "CMakeCache.txt").read_text(encoding="utf8").splitlines()
    def setting(key):
        return next(line.split("=", 1)[1] for line in cache if line.startswith(key + ":"))
    compiler = Path(setting("CMAKE_CXX_COMPILER"))
    libs = Path(setting("ACADOS_ROOT")) / "lib"
    objects = BUILD / "CMakeFiles/rp_sim_runner.dir/sim/scenarios"
    with tempfile.TemporaryDirectory(dir=HERE, prefix="paired_") as tmp:
        temp = Path(tmp)
        command = [compiler, "-O3", "-std=c++1z", "-static", "-static-libgcc", "-static-libstdc++",
                   "-Wl,--wrap=rp_risk_build_grid", "-I"+str(CPP/"sim"), "-I"+str(CPP/"include"),
                   HERE.parent/"first_frame_inputs.cpp", HERE/"export_grid.cpp",
                   objects/"scenario_engine.cpp.obj", objects/"v2_scenarios.cpp.obj",
                   BUILD/"librisk_planner.a",
                   *[libs/(k+".lib") for k in ("acados","hpipm","blasfeo")], "-o", temp/"map_pair.exe"]
        env = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ["PATH"],
                   PARITY_TMP=tmp, RP_MCTS_PROOF="1", RP_MCTS_PROOF_EDGES="720", RP_SAFETY_STAGE="3")
        subprocess.run(command, check=True, env=env)
        subprocess.run([temp/"map_pair.exe","v2ch3","CH3_CI-01_MCTS_run1","actual"],check=True,env=env)
        shutil.copyfile(temp/"predictions.csv", HERE/"shared_predictions.csv")
        project_matlab = Path("G:/MATLAB/R2021b/bin/matlab.exe")
        matlab = os.getenv("MATLAB_EXE") or (project_matlab if project_matlab.is_file() else shutil.which("matlab"))
        command = f"compare_original_maps('{temp.as_posix()}','{HERE.as_posix()}')"
        subprocess.run([matlab,"-sd",HERE,"-batch",command],check=True)


if __name__ == "__main__":
    run()
