"""Replay the CI-01 seed 1 opening search with each measured MATLAB grid."""
import csv
import os
from pathlib import Path
import sys
import tempfile


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from run_first_frame_probe import compile_probe, evaluate


def main():
    grids = {"early_matlab": "early_mcts_grid.csv", "experiment_matlab": "experiment_matlab_grid.csv",
             "experiment_zero_floor": "exp_zero_base_grid.csv", "experiment_peak_normalized": "exp_maxnorm_grid.csv"}
    rows = []
    with tempfile.TemporaryDirectory(prefix="cutin_grid_comparison_") as work:
        probe = compile_probe(Path(work), HERE / "read_matlab_grid.inc")
        for label, filename in grids.items():
            grid = HERE / filename
            if not grid.is_file():
                raise FileNotFoundError(grid)
            os.environ["PROBE_GRID_FILE"] = str(grid)
            costs, decision = evaluate(probe, "CI-01", 1, "actual")
            for candidate in costs:
                rows.append(dict(grid=label, selected=int(candidate["sequence"] == decision["chosen"]),
                                 **candidate))
                if candidate["comparison"] in ("straight", "left3_right3"):
                    print(label, candidate["comparison"], candidate["risk"], candidate["total"])
            print(label, decision)
    with (HERE / "first_actions_by_grid.csv").open("w", newline="", encoding="utf-8-sig") as out:
        w = csv.DictWriter(out, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
