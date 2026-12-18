"""Extract event-level highD calibration statistics for scenario library V2."""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd


EXPERIMENTS = Path(__file__).resolve().parents[1]
ID_COLUMNS = ("frame", "id", "laneId", "precedingId", "followingId",
              "leftFollowingId", "rightFollowingId")
FLOAT_COLUMNS = ("x", "y", "width", "height", "xVelocity", "yVelocity",
                 "xAcceleration")
DEFINITIONS = {
    "cut_in": "Subset of cut_in_following with observed longitudinal bounding-box "
              "overlap with the same follower in the entered lane within 3 s. "
              "The projections alone are tested, not lateral contact.",
    "cut_in_following": "Crossing to an adjacent lane, with the changer becoming "
                        "the direct leader of an observed target-lane follower "
                        "at the crossing sample, at nonnegative bumper gap. "
                        "No overlap requirement.",
    "cut_out": "At the old leader's lane crossing, the original follower stays "
               "in the old lane and has a different, visible direct leader. "
               "Exposed gap and closing speed refer to this new pair.",
    "hard_brake": "A vehicle's signed forward acceleration is below -3 m/s^2 "
                  "continuously for >0.5 s from first to last sample. Each "
                  "physical episode counts once, with or without a recorded follower.",
    "fast_rear": "Adjacent follower is 10 to 20 km/h faster than ego with a "
                 "positive bumper gap <40 m. One event per uninterrupted "
                 "ego, follower and lane pair, sampled at its midpoint.",
    "dense_following": "Three consecutive vehicles in one lane, both positive "
                       "bumper headways <1.5 s. One event per uninterrupted "
                       "ordered triple, sampled at its midpoint.",
}
METRICS = {
    "cut_in": ("gap_m", "closing_speed_mps", "ttc_s", "thw_s",
               "lateral_speed_mps", "duration_s"),
    "cut_out": ("exposed_gap_m", "closing_speed_mps", "follower_decel_mps2"),
    "hard_brake": ("decel_mps2", "peak_abs_jerk_mps3", "initial_thw_s",
                   "min_ttc_s", "duration_s"),
    "fast_rear": ("gap_m", "closing_speed_mps", "ttc_s"),
    "dense_following": ("min_gap_m", "speed_std_mps", "density_veh_per_km"),
}
METRICS["cut_in_following"] = METRICS["cut_in"]


def headway(gap, speed):
    if gap >= 0 and speed > 0:
        return gap / speed
    return np.nan


def intervals(rows, *keys):
    """Index ranges in filtered rows, split on source gaps or changing IDs."""
    if len(rows) == 0:
        return
    breaks = np.diff(rows) != 1
    for key in keys:
        breaks |= key[1:] != key[:-1]
    starts = np.r_[0, np.flatnonzero(breaks) + 1]
    stops = np.r_[starts[1:] - 1, len(rows) - 1]
    yield from zip(starts, stops)


class Recording:
    def __init__(self, folder, rec):
        prefix = folder / f"{rec:02d}"
        meta = pd.read_csv(str(prefix) + "_tracksMeta.csv")
        info = pd.read_csv(str(prefix) + "_recordingMeta.csv").iloc[0]
        self.rec = rec
        self.fps = int(info.frameRate)
        self.location = int(info.locationId)
        self.markings = np.asarray([float(x) for x in
            (info.upperLaneMarkings + ";" + info.lowerLaneMarkings).split(";")])
        dtypes = dict.fromkeys(ID_COLUMNS, "int32")
        dtypes.update(dict.fromkeys(FLOAT_COLUMNS, "float32"))
        df = pd.read_csv(str(prefix) + "_tracks.csv", usecols=list(dtypes),
                         dtype=dtypes)
        self.a = {c: df[c].to_numpy() for c in dtypes}
        self.id = self.a["id"]
        self.frame = self.a["frame"]
        self.lane = self.a["laneId"]
        self.length = self.a["width"]
        self.starts = np.r_[0, np.flatnonzero(np.diff(self.id)) + 1]
        self.stops = np.r_[self.starts[1:] - 1, len(df) - 1]
        ordered = meta.set_index("id").loc[self.id[self.starts]]
        if (len(ordered) != len(meta) or not ordered.index.is_unique
                or not np.array_equal(self.frame[self.starts], ordered.initialFrame)
                or not np.array_equal(self.frame[self.stops], ordered.finalFrame)
                or not np.array_equal(self.stops-self.starts+1, ordered.numFrames)
                or np.any((self.id[1:] == self.id[:-1]) & (np.diff(self.frame) != 1))):
            raise ValueError(f"Non-contiguous vehicle/frame rows in {prefix}_tracks.csv")
        max_id = int(max(self.id)) + 1
        self.offset = np.full(max_id, -1, "int64")
        self.last = np.full(max_id, -1, "int64")
        self.first = np.full(max_id, -1, "int64")
        self.offset[ordered.index] = self.starts - ordered.initialFrame.to_numpy()
        self.last[ordered.index] = ordered.finalFrame
        self.first[ordered.index] = ordered.initialFrame
        self.direction = np.zeros(max_id, "int8")
        self.direction[ordered.index] = np.where(ordered.drivingDirection == 1, -1, 1)
        sign = self.direction[self.id]
        self.pos = (self.a["x"] + self.length / 2) * sign
        self.speed = self.a["xVelocity"] * sign
        self.accel = self.a["xAcceleration"] * sign
        self.events = []

    def lookup(self, ids, frames):
        # Zero means unobserved in the source annotations.
        good = (ids > 0) & (frames >= self.first[ids]) & (frames <= self.last[ids])
        return np.where(good, self.offset[ids] + frames, -1)

    def gap(self, rear, front):
        return self.pos[front] - self.pos[rear] - (self.length[front] + self.length[rear]) / 2

    def event(self, family, actor, ego, start, end, sample, third=0, **metrics):
        self.events.append(dict(family=family, recording=self.rec, location=self.location,
            actor_id=int(actor), ego_id=int(ego), third_id=int(third),
            start_frame=int(self.frame[start]), end_frame=int(self.frame[end]),
            sample_frame=int(self.frame[sample]), tracks_csv_line=int(sample + 2),
            direction=int(self.direction[actor]), **metrics))

    def crossing_duration(self, row):
        lane_low = min(self.lane[row], self.lane[row-1])
        boundary = self.markings[lane_low - 1]
        car = self.id[row]
        entries = row + self.first[car] - self.frame[row]
        end = row + self.last[car] - self.frame[row]
        y, height = self.a["y"], self.a["height"]
        lo = hi = row
        if not (y[row] <= boundary <= y[row] + height[row]):
            return np.nan
        while lo > entries and y[lo-1] <= boundary <= y[lo-1] + height[lo-1]:
            lo -= 1
        while hi < end and y[hi+1] <= boundary <= y[hi+1] + height[hi+1]:
            hi += 1
        if lo == entries or hi == end:
            return np.nan
        return (hi - lo + 1) / self.fps

    def lane_changes(self):
        crossings = np.flatnonzero((self.id[:-1] == self.id[1:]) &
                                   (abs(np.diff(self.lane)) == 1)) + 1
        for row in crossings:
            actor, frame = self.id[row], self.frame[row]
            ego = self.a["followingId"][row]
            rear = int(self.lookup(ego, frame))
            if (rear >= 0 and self.lane[rear] == self.lane[row]
                    and self.a["precedingId"][rear] == actor):
                gap = self.gap(rear, row)
                if gap >= 0:
                    closing = self.speed[rear] - self.speed[row]
                    values = dict(gap_m=gap, closing_speed_mps=closing,
                                  ttc_s=headway(gap, closing),
                                  thw_s=headway(gap, self.speed[rear]),
                                  lateral_speed_mps=abs(self.a["yVelocity"][row]),
                                  duration_s=self.crossing_duration(row))
                    self.event("cut_in_following", actor, ego, row, row, row, **values)
                    look = min(int(3*self.fps), self.last[actor]-frame, self.last[ego]-frame)
                    ahead = np.arange(row, row + look + 1)
                    behind = ahead - row + rear
                    same_lane = ((self.lane[ahead] == self.lane[row]) &
                                 (self.lane[behind] == self.lane[row]))
                    # Stop at either participant's next lane change.
                    same_lane = np.logical_and.accumulate(same_lane)
                    overlap = same_lane & (self.gap(behind, ahead) <= 0) & (self.gap(ahead, behind) <= 0)
                    if np.any(overlap):
                        self.event("cut_in", actor, ego, row, ahead[np.flatnonzero(overlap)[0]],
                                   row, **values)
            ego = self.a["followingId"][row-1]
            rear = int(self.lookup(ego, frame))
            if (rear < 0 or self.lane[rear] != self.lane[row-1]
                    or self.a["precedingId"][rear-1] != actor
                    or self.id[rear-1] != ego):
                continue
            leader = self.a["precedingId"][rear]
            front = int(self.lookup(leader, frame))
            if (front >= 0 and leader != actor and self.lane[front] == self.lane[rear]
                    and self.gap(rear, front) >= 0):
                self.event("cut_out", actor, ego, row, row, row, third=leader,
                           exposed_gap_m=self.gap(rear, front),
                           closing_speed_mps=self.speed[rear] - self.speed[front],
                           follower_decel_mps2=max(0, -self.accel[rear]))

    def braking(self):
        rows = np.flatnonzero(self.accel < -3)
        for first, last in intervals(rows, self.id[rows]):
            start, end = rows[first], rows[last]
            duration = (end - start) / self.fps
            if duration <= .5:
                continue
            actor, ego = self.id[start], self.a["followingId"][start]
            frames = self.frame[start:end+1]
            rear = self.lookup(ego, frames)
            front = rows[first:last+1]
            valid = ((rear >= 0) & (self.a["precedingId"][rear] == actor)
                     & (self.lane[rear] == self.lane[front]))
            thw = np.nan
            if valid[0]:
                thw = headway(self.gap(rear[0], start), self.speed[rear[0]])
            rear, front = rear[valid], front[valid]
            gaps = self.gap(rear, front)
            closing = self.speed[rear] - self.speed[front]
            valid = (gaps >= 0) & (closing > 0)
            ttc = np.min(gaps[valid] / closing[valid]) if valid.any() else np.nan
            self.event("hard_brake", actor, ego, start, end, start,
                       decel_mps2=-np.min(self.accel[start:end+1]),
                       peak_abs_jerk_mps3=np.max(abs(np.diff(self.accel[start:end+1])))*self.fps,
                       initial_thw_s=thw, min_ttc_s=ttc, duration_s=duration)

    def adjacent(self, relation):
        ids = self.a[relation]
        rows = np.flatnonzero(ids > 0)
        rear = self.lookup(ids[rows], self.frame[rows])
        gap = self.gap(rear, rows)
        closing = self.speed[rear] - self.speed[rows]
        good = ((rear >= 0) & (self.direction[self.id[rear]] == self.direction[self.id[rows]])
                & (abs(self.lane[rows] - self.lane[rear]) == 1)
                & (gap > 0) & (gap < 40) & (closing >= 10/3.6) & (closing <= 20/3.6))
        rows, rear, gap, closing = rows[good], rear[good], gap[good], closing[good]
        for first, last in intervals(rows, self.id[rows], self.id[rear], self.lane[rows], self.lane[rear]):
            mid = (first+last) // 2
            # Sample and CSV line refer to the ego track for this family.
            self.event("fast_rear", self.id[rear[mid]], self.id[rows[mid]], rows[first], rows[last],
                       rows[mid], gap_m=gap[mid], closing_speed_mps=closing[mid],
                       ttc_s=gap[mid]/closing[mid])

    def dense(self):
        leaders = self.a["precedingId"]
        rows = np.flatnonzero(leaders > 0)
        middle = self.lookup(leaders[rows], self.frame[rows])
        first = self.lookup(leaders[middle], self.frame[rows])
        gap1, gap2 = self.gap(rows, middle), self.gap(middle, first)
        good = ((middle >= 0) & (first >= 0) & (self.lane[rows] == self.lane[middle])
                & (self.lane[rows] == self.lane[first]) & (gap1 > 0) & (gap2 > 0)
                & (gap1 < 1.5*self.speed[rows]) & (gap2 < 1.5*self.speed[middle]))
        rows, middle, first = rows[good], middle[good], first[good]
        gap1, gap2 = gap1[good], gap2[good]
        for lo, hi in intervals(rows, self.id[rows], self.id[middle], self.id[first], self.lane[rows]):
            mid = (lo + hi) // 2
            row = rows[mid]
            self.event("dense_following", self.id[middle[mid]], self.id[row], rows[lo], rows[hi],
                       row, third=self.id[first[mid]], min_gap_m=min(gap1[mid], gap2[mid]),
                       speed_std_mps=np.std(self.speed[rows[lo]:rows[hi]+1]),
                       density_veh_per_km=2000/(self.pos[first[mid]] - self.pos[row]))

    def extract(self):
        self.lane_changes()
        self.braking()
        self.adjacent("leftFollowingId")
        self.adjacent("rightFollowingId")
        self.dense()
        return self.events


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=EXPERIMENTS.parent / "highD" / "data")
    parser.add_argument("--out", type=Path, default=EXPERIMENTS / "scenarios")
    parser.add_argument("--recordings", type=int, nargs="+", default=list(range(1, 61)))
    args = parser.parse_args()
    records = sorted(set(args.recordings))
    events, inventories = [], []
    for number in records:
        recording = Recording(args.data, number)
        events.extend(recording.extract())
        inventories.append(dict(recording=number, location=recording.location,
                                frames_per_second=recording.fps, rows=len(recording.id),
                                tracks=len(recording.starts), events=len(recording.events)))
        print(f"{number:02d}: {len(recording.id):,} rows, {len(recording.events):,} events", flush=True)
        del recording
    df = pd.DataFrame.from_records(events)
    report = dict(dataset="highD", version=2, definitions=DEFINITIONS,
        source_files=dict(events="highd_events.csv.gz", tracks="{recording:02d}_tracks.csv",
                          vehicle_metadata="{recording:02d}_tracksMeta.csv",
                          recording_metadata="{recording:02d}_recordingMeta.csv"),
        conventions=dict(gap="Forward center separation minus both vehicle half-lengths. "
                             "Direction 1 points toward decreasing X, direction 2 toward increasing X.",
            closing_speed="Signed rear forward speed minus front forward speed; TTC only for positive closing.",
            lane_crossing="First sample with new laneId, lane change by one lane.",
            crossing_duration="Observed full duration of box straddling the lane marking. Left- and right-censored crossings omitted from duration statistics.",
            brake_jerk="Peak absolute forward acceleration difference times recording frame rate, within episode.",
            dense="Minimum of the two bumper gaps at midpoint; ego speed temporal population SD during the episode; density=2000/(first-to-third center span in metres).",
            locator="1-based tracks CSV line, including header; points to ego at sample_frame for fast_rear and dense_following, actor for other families.",
            aggregation="Every event has unit weight. Non-finite values omitted per metric. Quantiles use linear interpolation. cut_in is a subset of cut_in_following."),
        recordings=inventories, families={})
    quantiles = []
    metadata = ["family","recording","location","actor_id","ego_id","third_id",
                "start_frame","end_frame","sample_frame","tracks_csv_line","direction"]
    for family, metrics in METRICS.items():
        part = df[df.family == family] if len(df) else df
        entry = dict(events=len(part), recordings=int(part.recording.nunique()) if len(part) else 0,
                     locations=int(part.location.nunique()) if len(part) else 0, metrics={})
        for metric in metrics:
            values = part[metric].dropna().to_numpy() if metric in part else np.array([])
            values = values[np.isfinite(values)]
            percentiles = np.quantile(values, [.1, .5, .9]).tolist() if len(values) else [None]*3
            summary = dict(n=len(values), **dict(zip(("p10","p50","p90"), percentiles)))
            entry["metrics"][metric] = summary
            quantiles.append(dict(family=family, metric=metric, **summary))
        report["families"][family] = entry
    args.out.mkdir(parents=True, exist_ok=True)
    fields = metadata + sorted(set(m for metrics in METRICS.values() for m in metrics))
    df.reindex(columns=fields).to_csv(args.out/"highd_events.csv.gz", index=False,
                                     compression="gzip", float_format="%.8g")
    pd.DataFrame(quantiles).to_csv(args.out/"scenario_quantiles.csv", index=False,
                                   float_format="%.10g")
    (args.out/"scenario_params.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n",
                                                 encoding="utf-8")


if __name__ == "__main__":
    main()
