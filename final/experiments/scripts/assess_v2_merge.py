"""Compute engineering-ramp task completion from a CarSim world-coordinate trace."""

import argparse
import csv
import math
from pathlib import Path


def footprint(x, y, yaw, length=4.69, width=1.85):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + u*c - v*s, y + u*s + v*c)
            for u in (-length/2, length/2) for v in (-width/2, width/2)]


def upper_edge(x):
    """Ramp-only approach through x=35, opening onto the chapter-4 road by x=105."""
    u = min(1.0, max(0.0, (x - 35.0) / 70.0))
    blend = u**3 * (10.0 - 15.0*u + 6.0*u*u)
    return -1.75 + 7.0 * blend


def assess_merge(trace_csv, safety_ok, expected_end=15.0):
    """safety_ok should mean no OBB collision and no chapter-4 road departure."""
    target_since = merge_time = None
    first_t = last_t = None
    departed = False
    with open(trace_csv, encoding="utf-8-sig", newline="") as source:
        for row in csv.DictReader(source):
            t, x, y, yaw = (float(row[key]) for key in ("t", "ego_x", "ego_y", "ego_yaw"))
            if not all(math.isfinite(v) for v in (t, x, y, yaw)):
                raise ValueError(f"non-finite pose in {trace_csv}")
            if first_t is None:
                first_t = t
            elif t <= last_t or t - last_t > 0.05 + 1e-6:
                raise ValueError(f"non-monotonic or missing trace samples in {trace_csv}")
            last_t = t
            corners = footprint(x, y, yaw)
            departed |= any(cy < -5.25 or cy > upper_edge(cx) for cx, cy in corners)
            in_target = x >= 105 and all(abs(cy) <= 1.75 for _, cy in corners)
            if in_target:
                if target_since is None:
                    target_since = t
                if t - target_since >= 1.0 - 1e-6 and merge_time is None:
                    merge_time = t
            else:
                target_since = merge_time = None
    if last_t is None:
        raise ValueError(f"empty trajectory {trace_csv}")
    complete = abs(first_t) <= 1e-6 and abs(last_t - expected_end) <= 1e-4
    success = bool(complete and safety_ok and not departed and merge_time is not None)
    return {"merge_success": int(success), "merge_time_s": merge_time if success else None,
            "route_departure": int(departed), "complete_horizon": int(complete)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metrics", required=True, type=Path)
    parser.add_argument("--traj-dir", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    with args.metrics.open(encoding="utf-8-sig", newline="") as source, args.out.open("w", newline="", encoding="utf-8") as dest:
        writer = csv.DictWriter(dest, fieldnames=["name", "merge_success", "merge_time_s", "route_departure", "complete_horizon"])
        writer.writeheader()
        for row in csv.DictReader(source):
            if not row["scenario"].startswith("MG-") or row["metrics_valid"] != "1":
                continue
            valid = row["collision_obb"] == "0" and row["offroad"] == "0"
            result = assess_merge(args.traj_dir / (row["name"] + ".csv"), valid)
            writer.writerow({"name": row["name"], **result})


if __name__ == "__main__":
    main()
