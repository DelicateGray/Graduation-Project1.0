"""典型仿真算例的选择与已核验结果定位。"""

import csv
import json
import os
import re
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
LEGACY_RESULTS = ROOT / "results_cpp/typical_defense"
PROOF_RESULTS = ROOT / "results_cpp/typical_defense_proof720_20261203"
MANUAL_RUNNER = ROOT / "out/build/typical20_release/rp_sim_runner.exe"
KERNEL_RUNNER = ROOT / "out/build/ch4_rotated_release/rp_sim_runner.exe"
CH4_PREVIEW_RUNNER = ROOT / "out/build/ch4_preview_25ms_release/rp_sim_runner.exe"
CUTIN_TAIL_RUNNER = ROOT / "out/build/ch4_ci_tail_release/rp_sim_runner.exe"
CUTIN_LOCAL_CAP_M = 2.80
MANUAL_OUTPUT = ROOT / "results_cpp/vscode/viewer"
CH3_RESULTS = ROOT / "results_cpp/ch3_distance_lane/final"
CH3_30_RESULTS = ROOT / "results_cpp/defense_ppt30_20261203"
ALIGNED_RESULTS = ROOT / "results_cpp/ch5_ch3_aligned_20261208"
HIDDEN = getattr(subprocess, "CREATE_NO_WINDOW", 0)
CHAPTERS = {"第三章": ("v2ch3", "v2base"), "第四章": ("v2ch4", "ch4kernel"), "第四章 · CBF 核验证": ("ch4kernel",),
            "第五章": ("ch5kernel",), "第五章 · 六工况对照": ("v2ch5",),
            "第五章 · 历史双模型补充": ("ch5",)}
CH5_SUITES = ("ch5kernel", "v2ch5", "ch5")
SCENES = {"CI": "前车切入", "CO": "前车切出", "LC": "相邻车道后方快车",
          "DN": "密集跟驰", "BR": "前车急刹", "BS": "双侧切入", "CH": "连锁切入",
          "FOLLOW": "同速稳定跟驰", "SIDE": "邻道同速并行", "S1": "三车道慢车", "S5": "慢车与切入混合"}
CI_FIELDS = (("ci_d0_m", "触发中心距 (m)", "--ci-d0", "-CiD0"),
             ("ci_dv_kmh", "自车减周车速度 (km/h)", "--ci-dv", "-CiDv"),
             ("ci_tlc_s", "变道时长 (s)", "--ci-tlc", "-CiTlc"),
             ("ci_delay_s", "驾驶延迟 (s)", "--ci-delay", "-CiDelay"))
METHODS = {"MCTS": "MCTS", "DP": "DP", "full": "跟踪 + 原 CBF", "cbf_only": "跟踪 + CBF",
           "tracking": "仅跟踪", "risk_cost_only": "跟踪 + 风险代价", "ellipse": "椭圆约束",
           "joint": "规划与控制联合 · 原 CBF", "joint_rotated": "规划与控制联合 · 仅前方车旋转核",
           "joint_k2": "规划与控制联合 · CBF 核 v2",
           "joint_cbf": "联合（仅 CBF）",
           "ch3only": "仅第三章规划", "ch4only": "仅第四章控制",
           "full_rotated": "跟踪 + CBF · 仅前方车旋转核",
           "full_k2": "CBF 核 v2 · 切入与急刹",
           "full_preview": "预测车体屏障",
           "full_conflict": "完整控制 · 冲突度幅值",
           "mcts": "MCTS", "dp": "DP", "idm_mobil": "IDM + MOBIL", "frenet": "Frenet"}


def selected_results(proof=PROOF_RESULTS, fallback=LEGACY_RESULTS):
    """Use the new catalog once a verified run matches the batch signature."""
    try:
        model = json.loads((proof / "model.json").read_text(encoding="utf-8"))
        settings = json.loads((proof / "proof-settings.json").read_text(encoding="utf-8"))
        signatures = {digest.lower() for path, digest in model["sha256"].items()
                      if Path(path).name == "rp_sim_runner.exe"}
        if (settings["sha256"].lower() not in signatures or model["scenario_scope"] != "engineering_typical"
                or (settings["RP_MCTS_PROOF"], settings["RP_MCTS_PROOF_EDGES"],
                    settings["RP_SAFETY_STAGE"], settings["RP_MCTS_TRACE"]) != (1, 720, 3, 1)):
            return fallback
        for record in (proof / "runs").glob("*/*/execution.json"):
            try:
                stamp = json.loads(record.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if stamp.get("verified") is True and stamp.get("signature") == model["signature"]:
                return proof
    except (OSError, KeyError, TypeError, ValueError, csv.Error):
        pass
    return fallback


RESULTS = selected_results()


def joint_case(case):
    return bool(case and re.search(r"_joint(?:_rotated|_k2)?_run\d+$", case))


def uses_cutin_tail(suite, case):
    if not case:
        return False
    method = case.rsplit("_run", 1)[0].split("_", 2)[-1]
    return ((suite == "ch4kernel" and method == "full_k2") or
            (suite in CH5_SUITES and method == "joint_k2") or
            (suite == "ch5kernel" and method == "ch4only"))


def controller_options(suite, case, plant):
    if not uses_cutin_tail(suite, case):
        return []
    return ["-CiLocalRadius" if plant == "carsim" else "--ci-local-radius", str(CUTIN_LOCAL_CAP_M)]


def suite_runner(suite, case=None):
    if uses_cutin_tail(suite, case) or (suite == "ch5kernel" and
            (case is None or re.search(r"_ch3only_run\d+$", case))):
        return CUTIN_TAIL_RUNNER
    if suite == "ch4kernel":
        return CH4_PREVIEW_RUNNER
    if suite == "ch5kernel" or (suite in CH5_SUITES and (case is None or joint_case(case))):
        return KERNEL_RUNNER
    return MANUAL_RUNNER


def locate_runner(suite=None, case=None):
    runner = suite_runner(suite, case)
    if runner.is_file():
        return runner
    raise FileNotFoundError(f"缺少 {runner}。请运行 VS Code 任务「CMake · 构建可视化仿真器」。")


def runner_environment(suite, case=None):
    if suite_runner(suite, case) == CUTIN_TAIL_RUNNER:
        env = {key: value for key, value in os.environ.items() if not key.startswith("RP_")}
        env.update(RP_SAFETY_STAGE="3", RP_MCTS_TRACE="1", RP_CI_AMP_TRACE="1")
        return env
    if not suite.startswith("v2") and suite != "ch5kernel" and not (suite == "ch5" and joint_case(case)):
        return None
    return dict(os.environ, RP_SAFETY_STAGE="3", RP_MCTS_TRACE="1")


def load_cases(runner, chapter, results=RESULTS, durations=None, ci_defaults=None):
    scenes = {}
    for suite in CHAPTERS[chapter]:
        manifest = results / "manifests" / (suite + ".csv")
        manifest_runner = runner or suite_runner(suite)
        if runner or manifest_runner.is_file():
            # The workspace runner can write here even with a Windows low-integrity label.
            scratch = ROOT.parents[1] / "work" / "viewer"
            scratch.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=scratch) as temp:
                live_manifest = Path(temp) / (suite + ".csv")
                subprocess.run([str(manifest_runner), "--suite", suite, "--typical",
                                "--manifest", str(live_manifest)], check=True, creationflags=HIDDEN)
                with live_manifest.open(encoding="utf-8-sig", newline="") as stream:
                    rows = list(csv.DictReader(stream))
        elif suite in ("v2ch4", "ch4kernel", *CH5_SUITES):
            raise FileNotFoundError(f"工况及方法需从当前构建加载，请运行「CMake · 构建可视化仿真器」：{manifest_runner}")
        elif manifest.is_file():
            with manifest.open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream))
        else:
            raise FileNotFoundError("缺少所选章节的工况目录，请构建 20 s 仿真器。")
        if suite in ("ch5kernel", "v2ch5"):
            rows.sort(key=lambda row: row["method"] != "joint_k2")
        elif suite == "ch4kernel":
            rows.sort(key=lambda row: row["method"] != "full_k2")
        for row in rows:
            if chapter == "第四章" and suite == "ch4kernel" and row["method"] != "full_k2":
                continue
            name = row["name"]
            if durations is not None and row.get("stop_time_s"):
                durations[(suite, name)] = float(row["stop_time_s"])
            if ci_defaults is not None and suite == "ch4kernel" and row.get("ci_d0_m"):
                ci_defaults[(suite, name)] = {key: row[key] for key, *_ in CI_FIELDS}
            match = re.fullmatch(r"(?:CH[345]|BASE)_([A-Za-z\d-]+)_(\w+)_run(\d+)", name)
            if not match:
                raise ValueError("无效算例名称：" + name)
            scene, method, run = match.groups()
            if method in ("risk_cost_only", "cbf_only", "joint_cbf", "full_conflict"):
                continue
            if suite == "ch5":
                titles = {"S1-dense": "三车道慢车", "S5-mixed": "慢车与切入混合",
                          "CI-6": "35 m 触发切入", "CI-7": "20 m 触发切入"}
                label = titles[scene] + "  " + scene
            else:
                label = SCENES[scene.split("-")[0]] + "  " + scene
            if chapter == "第四章" and suite == "ch4kernel" and label not in scenes:
                continue
            method_label = ("外部对照 · " if suite == "v2base" else "") + METHODS.get(method, method)
            if suite == "ch5kernel" and method == "ch4only":
                method_label = "仅第四章控制 · CBF 核 v2"
            scenes.setdefault(label, {}).setdefault(method_label, {})[run] = (suite, name)
    if not scenes:
        raise ValueError("本章未列出典型工况")
    if chapter == "第四章":
        for label, methods in scenes.items():
            scenes[label] = dict(sorted(methods.items(), key=lambda item: item[0] != METHODS["full_k2"]))
    return scenes


def recording_category(suite, case=None):
    if uses_cutin_tail(suite, case):
        # Pre-P2 recordings have the same names and seeds, but different control.
        return suite + "_p2"
    if suite in CH5_SUITES and case and case.startswith("CH5_S5-mixed_"):
        # The new speed event also applies to the non-K2 comparison methods.
        return suite + "_s5_speed_event"
    if case and suite == "ch5kernel" and suite_runner(suite, case) == CUTIN_TAIL_RUNNER:
        return suite + "_np40_tracking"
    return {"v2ch5": "ch5_ch3_aligned", "ch5": "supplement",
            "ch4kernel": "ch4kernel_25ms", "ch5kernel": "ch5kernel"}.get(suite, "typical")


def manual_run_dir(suite, plant, duration=20.0, case=None):
    return MANUAL_OUTPUT / f"{duration:g}s" / recording_category(suite, case) / plant


def recorded_ci_settings(folder, case):
    try:
        with (folder / "scenario_manifest.csv").open(encoding="utf-8-sig", newline="") as stream:
            row = next((r for r in csv.DictReader(stream) if r.get("name") == case), None)
        if row and row.get("ci_d0_m"):
            return (f"  /  触发中心距 {float(row['ci_d0_m']):g} m，速度差 {float(row['ci_dv_kmh']):g} km/h，"
                    f"变道 {float(row['ci_tlc_s']):g} s，延迟 {float(row['ci_delay_s']):.3g} s")
    except (OSError, ValueError, KeyError, TypeError, csv.Error):
        pass
    return ""


def has_br_cruise_controller(settings):
    """Identify capabilities from the runner or recording, not its filename."""
    return (settings.get("safety_stage") in (2, 3)
            and settings.get("cbf_lead_transport") in ("straight_forecast_dx_dt", "interval_weighted_dx_dt")
            and settings.get("lead_brake_release") == "service_margin_ramp"
            and settings.get("post_brake_follow") == "straight_road_gap"
            and "pass_cruise_preview_s" in settings
            and "qp_follow_refresh_speed_ratio" in settings
            and "qp_service_mu0" in settings)


def has_p2_joint_controller(settings):
    return (has_br_cruise_controller(settings)
            and settings.get("planner_mode") == 0
            and settings.get("cbf_lead_transport") == "interval_weighted_dx_dt"
            and settings.get("parallel_near_miss") == "reference_and_previous_mpc"
            and settings.get("closing_corridor") == "projected_cut_in_and_parallel_neighbor")


def controller_settings_label(settings):
    mask = settings.get("controller_mask")
    if "obstacle_risk_objective" not in settings:
        if isinstance(mask, int):
            cost = "有障碍风险代价" if mask & 2 else "无障碍风险代价"
            return "旧版控制 · " + cost + " · 未记录横向舒适带"
        return "历史记录 · 控制配置未记录"
    cost = "有障碍风险代价" if settings["obstacle_risk_objective"] else "无障碍风险代价"
    band = settings.get("road_comfort_half_width_m")
    lateral = f"质心道路法向舒适带 ±{band:g} m" if isinstance(band, (int, float)) else "未启用横向舒适带"
    radius = settings.get("lane_half_m")
    label = cost + " · " + lateral
    if settings.get("barrier_mode") == "predictive_footprint":
        label = "预测车体屏障 · " + label
    elif settings.get("lateral_kernel") == "compact_cubic" and isinstance(radius, (int, float)):
        cap = settings.get("cutin_local_radius_m")
        if has_br_cruise_controller(settings):
            features = "急刹跟车 · 低速求解优化"
            if has_p2_joint_controller(settings):
                features = "P2 联合控制 · " + features
            if settings.get("planner_mode") == 0:
                features += " · 超车后恢复巡航"
            if settings.get("cbf_lead_transport") == "interval_weighted_dx_dt":
                features += " · 逐步前车补偿"
            if settings.get("closing_corridor") == "projected_cut_in_and_parallel_neighbor":
                features += " · 侧车与通道保护"
            label = features + " · " + label
        if settings.get("cutin_tail_protection") == "previous_mpc_path" and isinstance(cap, (int, float)):
            label = f"CBF 核 v2 · 基础 {radius:g} m / 切入收尾上限 {cap:.2f} m · " + label
        else:
            label = f"CBF 核 v2 · 支撑半宽 {radius:g} m · " + label
    if "mpc_sample_time_s" in settings and "mpc_intervals" in settings:
        label += f" · {1000*settings['mpc_sample_time_s']:g} ms × {settings['mpc_intervals']}"
    return label


def recorded_controller_settings(folder, case):
    for path in (folder / (case + ".scenario.json"), folder / "scenario.json"):
        try:
            settings = json.loads(path.read_text(encoding="utf-8-sig"))
            if settings.get("case") == case:
                return controller_settings_label(settings)
        except (OSError, ValueError, AttributeError):
            pass
    return controller_settings_label({})


def latest_manual_recording(suite, case, plant, newer_than_ns=None):
    category = recording_category(suite, case)
    folders = sorted(MANUAL_OUTPUT.glob(f"*s/{category}/{plant}/{case}_*"),
                     key=lambda folder: folder.stat().st_mtime, reverse=True)
    for folder in folders:
        recording = folder / (case + ".jsonl")
        if not recording.is_file():
            continue
        try:
            if newer_than_ns is not None and recording.stat().st_mtime_ns <= newer_than_ns:
                continue
            with (folder / f"metrics_{suite}_{plant}.csv").open(encoding="utf-8-sig", newline="") as stream:
                expected_end = float(folder.parents[2].name[:-1])
                if any(row["name"] == case and row["metrics_valid"] == "1" and
                       abs(float(row["t_end"]) - expected_end) < .001 for row in csv.DictReader(stream)):
                    return recording
        except (OSError, KeyError, ValueError, csv.Error):
            continue
    return None


def final_ch3_recording(suite, case, plant, results=CH3_RESULTS):
    if suite != "v2ch3" or plant not in ("bicycle", "carsim") or not re.fullmatch(r"CH3_[A-Za-z0-9-]+_MCTS_run\d+", case):
        return None
    archive = results / plant
    folder = archive / "runs" / suite / case
    recording = folder / (case + ".jsonl")
    try:
        model = json.loads((archive / "model.json").read_text(encoding="utf-8"))
        stamp = json.loads((folder / "execution.json").read_text(encoding="utf-8"))
        with (archive / "manifests" / (suite + ".csv")).open(encoding="utf-8-sig", newline="") as stream:
            expected_end = next(float(r["stop_time_s"]) for r in csv.DictReader(stream) if r["name"] == case)
        if (model["scenario_scope"] != "engineering_typical" or model["plant"] != plant or not model["signature"]
                or stamp["signature"] != model["signature"] or stamp["verified"] is not True or stamp["plant"] != plant
                or stamp["samples"] != round(expected_end / .025) + 1
                or stamp["replay_frames"] != round(expected_end / .1) + 1 or stamp.get("suite", suite) != suite
                or stamp.get("name", case) != case or not recording.is_file()):
            return None
        # The bicycle execution stamp records plant and signature; its metrics
        # identify the case and completed duration.
        with (folder / f"metrics_{suite}_{plant}.csv").open(encoding="utf-8-sig", newline="") as stream:
            if any(row["name"] == case and row["plant"] == plant and row["metrics_valid"] == "1"
                   and row["error"] == "0" and abs(float(row["t_end"]) - expected_end) < .001
                   for row in csv.DictReader(stream)):
                return recording
    except (OSError, ValueError, KeyError, StopIteration, TypeError, csv.Error):
        pass
    return None


def verified_trajectory(suite, case, plant, results=RESULTS):
    if suite in ("ch4kernel", "ch5kernel") or uses_cutin_tail(suite, case):
        return None
    if suite in CH5_SUITES and case and case.startswith("CH5_S5-mixed_"):
        # The archived S5 trajectories predate the cut-in vehicle's deceleration.
        return None
    if suite == "v2ch5":
        results = ALIGNED_RESULTS / plant
    if suite == "ch5":
        folder = ROOT / "results_cpp" / ("ch5_carsim" if plant == "carsim" else "ch5")
        trajectory = folder / "traj" / (case + ".csv")
        try:
            with (folder / ("metrics_ch5_" + plant + ".csv")).open(encoding="utf-8-sig", newline="") as stream:
                if trajectory.is_file() and any(r["name"] == case and r["plant"] == plant
                                                and r["metrics_valid"] == "1" for r in csv.DictReader(stream)):
                    return trajectory
        except (OSError, KeyError, csv.Error):
            pass
        return None
    if plant != "carsim" and suite != "v2ch5" and results != ALIGNED_RESULTS / plant:
        return None
    folder = results / "runs" / suite / case
    trajectory = folder / "traj" / (case + ".csv")
    try:
        model = json.loads((results / "model.json").read_text(encoding="utf-8"))
        stamp = json.loads((folder / "execution.json").read_text(encoding="utf-8"))
        if (model.get("scenario_scope") == "engineering_typical" and stamp.get("verified") is True and
                stamp.get("name") == case and stamp.get("suite") == suite and
                stamp.get("signature") and stamp["signature"] == model.get("signature") and
                trajectory.is_file()):
            if suite == "v2ch5" or results == ALIGNED_RESULTS / plant:
                if model.get("input_profile") != "ch3_external" or model.get("plant") != plant:
                    return None
                recording = folder / (case + ".jsonl")
                return recording if recording.is_file() else trajectory
            return trajectory
    except (OSError, ValueError):
        pass
    return None


def current_ch3_recording(suite, case, plant):
    if suite == "v2ch3":
        aligned = verified_trajectory(suite, case, plant, results=ALIGNED_RESULTS / plant)
        if aligned:
            return aligned
    if suite not in ("v2ch3", "v2base") or plant != "carsim":
        return None
    trajectory = verified_trajectory(suite, case, plant, results=CH3_30_RESULTS)
    if trajectory:
        snapshots = trajectory.parents[1] / (case + ".jsonl")
        return snapshots if snapshots.is_file() else trajectory
    return None
