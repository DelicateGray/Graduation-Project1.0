"""Verify trajectory timestamps and sign the original 30 s recordings and measurements."""
import csv
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parent


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def audit():
    model = json.loads((ROOT / "model.json").read_text())
    sources = json.loads((ROOT / "build_inputs.json").read_text())
    binary = Path(sources["build_dir"]) / "rp_sim_runner.exe"
    assert digest(binary) == sources["fresh_rp_sim_runner_sha256"] == model["sha256"][str(binary)]
    entries = []
    for suite in ("v2ch3", "v2base"):
        for case in rows(ROOT / "manifests" / (suite + ".csv")):
            name = case["name"]
            folder = ROOT / "runs" / suite / name
            signature = json.loads((folder / "execution.json").read_text())
            assert signature["verified"] and not signature["returncode"] and signature["signature"] == model["signature"]
            assert signature["name"] == name and signature["suite"] == suite
            metric = folder / f"metrics_{suite}_carsim.csv"
            value, = rows(metric)
            assert value["name"] == name and value["metrics_valid"] == "1" and value["error"] == "0"
            assert float(case["stop_time_s"]) == float(value["t_end"]) == 30., name
            trajectory = folder / "traj" / (name + ".csv")
            raw = rows(trajectory)
            assert len(raw) == 1201 and all(abs(float(r["t"]) - k*.025) < 1.e-8 for k,r in enumerate(raw)), name
            item = dict(suite=suite, name=name, samples=len(raw), end_s=value["t_end"],
                        signature=model["signature"], traj_sha256=digest(trajectory), metrics_sha256=digest(metric),
                        search_sha256=digest(folder/"runner.log"), viewer_frames=0, viewer_sha256="")
            if suite == "v2ch3":
                viewer = folder / (name+".jsonl")
                times = [json.loads(line)["t"] for line in viewer.read_text(encoding="utf-8-sig").splitlines()]
                assert len(times) == 301 and all(abs(t-k*.1) < 1.e-8 for k,t in enumerate(times)), name
                item.update(viewer_frames=len(times),viewer_sha256=digest(viewer))
            entries.append(item)
    assert len(entries) == 156 == len(rows(ROOT/"metrics.csv"))
    assert json.loads((ROOT/"vehicle_audit.json").read_text())["verified_parameter_decks"] == len(entries)
    with (ROOT/"run_integrity.csv").open("w",encoding="utf-8",newline="") as f:
        out=csv.DictWriter(f,fieldnames=list(entries[0]))
        out.writeheader()
        out.writerows(entries)
    print("156 runs, 187356 trajectory frames, 36 viewer recordings: verified.")


if __name__ == "__main__":
    audit()
