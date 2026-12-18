"""Launch a VS Code batch with the solver and output directory for its suite."""
import argparse
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "viewer"))
from cases import CHAPTERS, ROOT, locate_runner, recording_category


def batch_command(plant, suite):
    runner = locate_runner(suite)
    build = recording_category(suite) if suite in ("v2ch5", "ch4kernel", "ch5kernel") else "typical20"
    out = ROOT / "results_cpp/vscode" / plant / build / "road_comfort" / "batch"
    if plant == "carsim":
        return ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                str(ROOT / "cpp_port/scripts/run_carsim.ps1"), "-ExePath", str(runner),
                "-Typical", "-Suite", suite, "-Resume", "-OutDir", str(out)]
    return [str(runner), "--plant", "bicycle", "--typical", "--suite", suite, "--resume", "--out", str(out)]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plant", choices=("bicycle", "carsim"))
    parser.add_argument("suite", choices=[suite for suites in CHAPTERS.values() for suite in suites])
    args = parser.parse_args()
    sys.exit(subprocess.run(batch_command(args.plant, args.suite)).returncode)
