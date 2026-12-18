"""Read-only cache checks. Test labels are never opened. Prints a JSON report."""
import csv
import hashlib
import itertools
import json
import pickle
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(2**20), b""):
            h.update(block)
    return h.hexdigest()


def audit(run):
    evidence, cache = run/"evidence", run/"cache"
    manifest = json.loads((cache/"cache_manifest.json").read_text())
    split = json.loads((evidence/"split.json").read_text())
    assert manifest["split_sha256"] == sha(evidence/"split.json")
    assert manifest["raw_sha256"] == sha(evidence/"raw_sha256.json")
    names = ["sample_index.csv", "pred/norm_stats.json", "pred/val_history.npy",
             "pred/val_future.npy", "pred/val_loader.pkl", "pred/val_meta.pkl",
             "rebuild/val_loader.pkl"]
    for name in names:
        assert sha(cache/name) == manifest["files"][name], name
    targets, agents, keys = defaultdict(set), defaultdict(set), defaultdict(set)
    recordings, locations = defaultdict(set), defaultdict(set)
    index_val = []
    counts = Counter()
    with (cache/"sample_index.csv").open(newline="") as f:
        for m in csv.DictReader(f):
            part = m["split"]
            rid, tid, frame = int(m["recordID"]), int(m["trackID"]), int(m["f"])
            assert rid in split[part] and frame == int(m["frame_first"]) + 75
            key = (rid,tid,frame)
            assert key not in keys[part]
            keys[part].add(key)
            recordings[part].add(rid)
            locations[part].add(int(m["locationID"]))
            counts[part] += 1
            targets[part].add((rid,tid))
            agents[part].add((rid,tid))
            neighbors = [int(s) for s in m["neighbor_ids"].split()]
            assert tid not in neighbors and len(set(neighbors)) == len(neighbors) <= 10
            agents[part].update((rid,uid) for uid in neighbors)
            if part == "val":
                index_val.append((key,neighbors))
    assert counts == manifest["counts"]
    for part, ids in split.items():
        assert recordings[part] == set(ids)
    for a, b in itertools.combinations(split,2):
        for table in (agents, targets, recordings, keys):
            assert table[a].isdisjoint(table[b])
    stats = json.loads((cache/"pred/norm_stats.json").read_text())
    assert stats["sample_count"] == counts["train"]
    assert stats["valid_points"] == manifest["audit"]["train"]["valid_history"]
    mu, sd = [np.array(sum((stats[f"{k}_{field}"] for k in ("pos","vel","acc")),[]))
              for field in ("mean","std")]
    with (cache/"pred/val_loader.pkl").open("rb") as f:
        x,m = [z.numpy() for z in pickle.load(f).tensors]
    with (cache/"rebuild/val_loader.pkl").open("rb") as f:
        h,hm = [z.numpy() for z in pickle.load(f).tensors]
    with (cache/"pred/val_meta.pkl").open("rb") as f:
        metas = pickle.load(f)
    raw = np.load(cache/"pred/val_history.npy",allow_pickle=False)
    future = np.load(cache/"pred/val_future.npy",allow_pickle=False)
    assert np.isfinite(x).all() and not m[:,0].any() and m[:,1:,15:].all()
    assert np.array_equal(h,x[:,:,:15]) and np.array_equal(hm,m[:,:,:15])
    assert not x[m].any() and not x[:,0,15:,2:].any()
    assert not raw[:,0,-1,:2].any()
    assert len(metas) == len(index_val) == len(h) == counts["val"]
    for row, ((rid,tid,frame),ids) in enumerate(index_val):
        meta = metas[row]
        assert [meta["recordID"],meta["trackID"],meta["f"]] == [rid,tid,frame]
        assert meta["neighbor_ids"] == ids
        assert meta["history_frames"] == list(range(frame-70,frame+1,5))
        assert meta["future_frames"] == list(range(frame+5,frame+126,5))
        assert not hm[row,:len(ids)+1].all(-1).any() and hm[row,len(ids)+1:].all()
    h_error = np.abs(h[~hm]*sd + mu - raw[~hm]).max(0)
    f_error = np.abs(x[:,0,15:,:2]*sd[:2] + mu[:2] - future[:,4::5]).max()
    assert max(h_error.max(), f_error) < 1e-3
    return dict(cache_manifest_sha256=sha(cache/"cache_manifest.json"),
                files_checked=names, counts=counts,
                locations={k:sorted(v) for k,v in locations.items()},
                recording_count={k:len(v) for k,v in recordings.items()},
                unique_target_count={k:len(v) for k,v in targets.items()},
                unique_vehicle_count={k:len(v) for k,v in agents.items()},
                overlaps=dict(records=0,targets=0,vehicles=0,window_keys=0),
                val_history_max_abs_error=dict(zip(stats["feature_order"],h_error.tolist())),
                val_label_max_abs_error_m=float(f_error), val_anchor_zero=True,
                val_time_grid_correct=True, val_rebuild_history_equals_pred_history=True,
                test_labels_read=False)


if __name__ == "__main__":
    run = Path(__file__).resolve().parents[1]
    print(json.dumps({"smoke":audit(run/"smoke"), "full":audit(run)},indent=2))
