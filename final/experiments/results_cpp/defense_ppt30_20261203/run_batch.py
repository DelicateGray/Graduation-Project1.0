"""Run the chapter 3 engineering scenarios and external baselines from the 30 s Release build."""
from collections import Counter
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
EXP = ROOT.parents[1]
BUILD = EXP / "out/build/ch3_defense30_release"
sys.path.insert(0, str(EXP / "scripts"))
import run_typical_defense as driver


def run():
    for key in list(os.environ):
        if key.startswith("RP_"):
            del os.environ[key]
    os.environ["RP_MCTS_TRACE"] = "1"
    driver.SUITES = {k: driver.SUITES[k] for k in ("v2ch3", "v2base")}
    driver.TRACES = tuple("CH3_" + s + "_MCTS_run1" for s in driver.TRAFFIC) + (
        "CH3_CO-01_MCTS_run3", "CH3_CO-01_DP_run3")
    driver.proof_settings = lambda env: dict(enabled=True, mode="certified_feasible_sequence",
            iterations=150, time_tau_s=0.6, speed_weight=20, node_reference_weight=1,
            node_period_s=0.5, legacy_mean_output=0)
    execute = driver.batch.execute
    def capture(job, root, exe, signature, stage, engineering_typical):
        return execute(job, root, exe, signature, stage, engineering_typical, save_viewer=job[0]=="v2ch3")
    driver.batch.execute = capture
    generate = driver.cases_for_run
    def compare_inputs(root, exe):
        cases = generate(root, exe)
        assert Counter(s for s, _ in cases) == {"v2ch3":36, "v2base":120}
        original = ROOT.parent / "dn_lead_forward10_20261203/manifests"
        diff = []
        for suite in driver.SUITES:
            prior = {r["name"]:r for r in driver.batch.records(original / (suite+".csv"))}
            for s, row in cases:
                if s != suite:
                    continue
                assert row["stop_time_s"] == "30"
                previous = prior[row["name"]]
                fields = [k for k in row if row[k] != previous[k]]
                assert set(fields) <= {"stop_time_s", "parameter_source", "actors"}
                diff.append(dict(suite=s, name=row["name"], changed_fields="|".join(fields)))
        driver.write_csv(ROOT/"input_diff.csv",diff)
        return cases
    driver.cases_for_run = compare_inputs
    if len(sys.argv) == 1:
        sys.argv.extend(["--workers","8","--output",str(ROOT),"--exe",str(BUILD/"rp_sim_runner.exe")])
    driver.main()


if __name__ == "__main__":
    run()
