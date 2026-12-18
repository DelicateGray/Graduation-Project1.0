import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "viewer"))
from cases import KERNEL_RUNNER, MANUAL_RUNNER, joint_case, runner_environment, suite_runner
from scenario_settings import (describe_case, extreme_ci7_changes, form_changes, form_defaults,
                               lane_half_options, run_options, settings_available)
import cases


def actor(x, y, speed):
    return dict(x0=x, y0=y, v0=speed, length=5.0, width=1.9, lc_type=1, t0=2.9, d0=0,
                ttc0=0, t_min=0, delay_s=.2, y_to=0, t_lc_s=5, speed_events=[])


class ScenarioEditorTest(unittest.TestCase):
    def setUp(self):
        self.info = dict(suite="v2ch4", case="CH4_BS-01_full_run1", ego_v0_mps=60/3.6, mu=.85,
                         actors=[actor(36, 3.5, 15), actor(64, -3.5, 14), actor(98, 0, 18)])

    def test_bs_uses_only_changed_side_and_restores_defaults(self):
        for suite in ("v2ch4", "ch4kernel"):
            self.info["suite"] = suite
            defaults = form_defaults(self.info)
            self.assertFalse(defaults[0])
            self.assertEqual(list(defaults[1]), [1, 2])
            self.assertEqual(run_options(form_changes(defaults, defaults), "carsim"), [])
            values = copy.deepcopy(defaults)
            values[1][2].update(trigger="gap", d0_m="20", delay_s=".35", x0_m="78")
            changes = form_changes(defaults, values)
            self.assertEqual(set(changes[1]), {2})
            expected = {"2.trigger=gap", "2.x0_m=78", "2.d0_m=20", "2.delay_s=0.35"}
            native = run_options(changes, "bicycle")
            self.assertEqual(native[::2], ["--actor-param"]*4)
            self.assertEqual(set(native[1::2]), expected)
            ps = run_options(changes, "carsim")
            self.assertEqual(ps[0], "-ActorParams")
            self.assertEqual(set(ps[1].split(";")), expected)
            self.assertEqual(run_options(form_changes(defaults, copy.deepcopy(defaults)), "bicycle"), [])

    def test_ch5_vehicle_speeds_events_and_routing(self):
        for suite in ("v2ch5", "ch5", "ch5kernel"):
            self.info["suite"] = suite
            self.info["actors"][2]["speed_events"] = [[2, 10, 3], [7, 5, 2]]
            defaults = form_defaults(self.info)
            values = copy.deepcopy(defaults)
            values[0]["mu"] = ".65"
            values[1][3]["events"] = [("2", "36", "3"), ("6", "24", "2")]
            values[1][2].update(speed_field="dv_kmh", dv_kmh="-8")
            changes = form_changes(defaults, values)
            ps = run_options(changes, "carsim")
            self.assertEqual(ps[:3], ["-Mu", "0.65", "-ActorParams"])
            self.assertEqual(set(ps[3].split(";")), {"2.dv_kmh=-8", "3.events=2:36:3,6:24:2"})
            for method in ("joint", "joint_k2"):
                case = f"CH5_BS-01_{method}_run3"
                self.assertTrue(joint_case(case))
                self.assertTrue(settings_available((suite, case)))
                expected = cases.CUTIN_TAIL_RUNNER if method == "joint_k2" else KERNEL_RUNNER
                self.assertEqual(suite_runner(suite, case), expected)
                self.assertEqual(runner_environment(suite, case)["RP_SAFETY_STAGE"], "3")
            self.assertEqual(suite_runner(suite), cases.CUTIN_TAIL_RUNNER if suite == "ch5kernel" else KERNEL_RUNNER)
            for method in ("ch3only", "ch4only"):
                expected = cases.CUTIN_TAIL_RUNNER if suite == "ch5kernel" else MANUAL_RUNNER
                self.assertEqual(suite_runner(suite, f"CH5_BS-01_{method}_run3"), expected)
            if suite != "ch5kernel":
                self.assertEqual(suite_runner(suite, "CH5_BS-01_joint_rotated_run3"), KERNEL_RUNNER)

    def test_kernel_radius_routing(self):
        self.assertEqual(suite_runner("ch4kernel", "CH4_BR-02_full_k2_run1"), cases.CUTIN_TAIL_RUNNER)
        self.assertEqual(suite_runner("ch4kernel", "CH4_CI-7_full_preview_run1").parent.name,
                         "ch4_preview_25ms_release")
        self.assertEqual(cases.recording_category("ch4kernel"), "ch4kernel_25ms")
        for plant, flag in (("bicycle", "--cbf-lane-half"), ("carsim", "-CbfLaneHalf")):
            local_flag = "-CiLocalRadius" if plant == "carsim" else "--ci-local-radius"
            for suite, case in (("ch4kernel", "CH4_CI-7_full_k2_run1"), ("ch5kernel", "CH5_LC-01_joint_k2_run1"),
                                ("ch5kernel", "CH5_CO-01_ch4only_run1")):
                self.assertEqual(cases.controller_options(suite, case, plant), [local_flag, "2.8"])
                self.assertNotEqual(cases.recording_category(suite, case), cases.recording_category(suite))
                self.assertIsNone(cases.verified_trajectory(suite, case, plant))
            for suite, case in (("ch4kernel", "CH4_CI-7_full_preview_run1"), ("ch5kernel", "CH5_CO-01_ch3only_run1"),
                                ("ch5kernel", "CH5_LC-01_joint_run1"), ("v2ch3", "CH3_CO-01_MCTS_run1")):
                self.assertFalse(cases.controller_options(suite, case, plant))
            self.assertEqual(lane_half_options("2.20", 2.2, plant), [])
            self.assertEqual(lane_half_options("2.4", 2.2, plant), [flag, "2.4"])
            with self.assertRaises(ValueError):
                lane_half_options("3.0", 2.2, plant, 2.8)
            for invalid in ("", "nan", "1", "3.5", "Inf"):
                with self.assertRaises(ValueError):
                    lane_half_options(invalid, 2.2, plant)

    def test_ch5_kernel_catalog_and_replay_isolation(self):
        self.assertEqual(cases.CHAPTERS["第五章"], ("ch5kernel",))
        def export(args, **options):
            file = Path(args[args.index("--manifest") + 1])
            file.write_text("name,method,stop_time_s\n" + "".join(
                f"CH5_{scene}_{method}_run1,{method},15\n"
                for scene in ("CI-1", "CI-01", "S1-dense", "S5-mixed")
                for method in ("ch4only", "joint", "joint_k2")), encoding="utf-8")
        durations = {}
        with patch.object(cases.subprocess, "run", side_effect=export):
            catalog = cases.load_cases(KERNEL_RUNNER, "第五章", durations=durations)
        self.assertEqual(len(catalog), 4)
        for methods in catalog.values():
            self.assertEqual(next(iter(methods)), cases.METHODS["joint_k2"])
            suite, case = methods["仅第四章控制 · CBF 核 v2"]["1"]
            self.assertEqual(durations[suite, case], 15)
            self.assertNotEqual(cases.manual_run_dir(suite, "bicycle", 15),
                                cases.manual_run_dir("v2ch5", "bicycle", 15))
            self.assertIsNone(cases.verified_trajectory(suite, case, "bicycle"))

    def test_ci7_preset_matches_chapter4_and_preserves_other_edits(self):
        data = {"actors": [dict(x0=42.22222222222222, d0=20, delay_s=.09)]}
        saved = ({"mu": "0.8"}, {1: {"length_m": "5", "d0_m": "17"}})
        changes = extreme_ci7_changes(data, saved)
        self.assertEqual(changes, ({"mu": "0.8"}, {1: {"length_m": "5", "x0_m": "35.22222222222222",
                                                        "d0_m": "13", "tlc_s": "3.5"}}))
        self.assertEqual(saved[1][1]["d0_m"], "17")
        self.assertEqual(extreme_ci7_changes(data, changes), changes)

    def test_p2_s5_replay_and_speed_event(self):
        for suite in ("ch5kernel", "ch5"):
            for method in ("joint_k2", "ch3only", "joint", "ch4only"):
                name = "CH5_S5-mixed_" + method + "_run1"
                category = cases.recording_category(suite, name)
                self.assertNotIn(category, (suite + "_ci_tail_280_br_cruise", suite + "_np40_tracking",
                                            cases.recording_category(suite)))
                self.assertIsNone(cases.verified_trajectory(suite, name, "carsim"))
        self.info.update(suite="ch5kernel", case="CH5_S5-mixed_joint_k2_run1")
        self.info["actors"][1].update(v0=45/3.6, lc_type=2, d0=25, t_lc_s=7,
                                      speed_events=[[4, 40/3.6, 2]])
        defaults = form_defaults(self.info)
        self.assertEqual(defaults[1][2]["events"], (("4", "40", "2"),))
        self.assertEqual(run_options(form_changes(defaults, defaults), "carsim"), [])

    def test_br_controller_selection_and_old_recordings(self):
        for suite, name, planner in (("ch4kernel", "CH4_BR-02_full_k2_run1", 2),
                                     ("ch5kernel", "CH5_BR-02_ch4only_run1", 2),
                                     ("ch5kernel", "CH5_BR-02_joint_k2_run1", 0)):
            self.assertEqual(cases.recording_category(suite, name), suite + "_p2")
            data = dict(suite=suite, case=name, planner_mode=planner, safety_stage=3,
                        obstacle_risk_objective=False, lateral_kernel="compact_cubic",
                        lane_half_m=2.2, cutin_tail_protection="previous_mpc_path", cutin_local_radius_m=2.8)
            with patch.object(cases.subprocess, "run") as run:
                run.return_value.returncode = 0
                run.return_value.stdout = json.dumps(data)
                with self.assertRaisesRegex(ValueError, "构建可视化仿真器"):
                    describe_case(cases.CUTIN_TAIL_RUNNER, suite, name, {})
                self.assertNotIn("急刹跟车", cases.controller_settings_label(data))
                data.update(cbf_lead_transport="straight_forecast_dx_dt", lead_brake_release="service_margin_ramp",
                            post_brake_follow="straight_road_gap", pass_cruise_preview_s=1.5,
                            qp_follow_refresh_speed_ratio=.75, qp_service_mu0=.1)
                run.return_value.stdout = json.dumps(data)
                with self.assertRaisesRegex(ValueError, "构建可视化仿真器"):
                    describe_case(cases.CUTIN_TAIL_RUNNER, suite, name, {})
                title = cases.controller_settings_label(data)
                self.assertNotIn("P2", title)
                self.assertIn("2.80 m", title)
                self.assertIn("急刹跟车", title)
                self.assertEqual("超车后恢复巡航" in title, planner == 0)
                self.assertNotIn("逐步前车补偿", title)
                data["cbf_lead_transport"] = "interval_weighted_dx_dt"
                if planner == 0:
                    data["closing_corridor"] = "projected_cut_in_and_parallel_neighbor"
                    run.return_value.stdout = json.dumps(data)
                    with self.assertRaisesRegex(ValueError, "P2 联合控制"):
                        describe_case(cases.CUTIN_TAIL_RUNNER, suite, name, {})
                    data["parallel_near_miss"] = "reference_and_previous_mpc"
                run.return_value.stdout = json.dumps(data)
                current = describe_case(cases.CUTIN_TAIL_RUNNER, suite, name, {})
                self.assertEqual("P2 联合控制" in cases.controller_settings_label(current), planner == 0)
                self.assertIn("逐步前车补偿", cases.controller_settings_label(current))
                self.assertEqual("侧车与通道保护" in cases.controller_settings_label(current), planner == 0)

    def test_reject_invalid_dynamics_before_launch(self):
        defaults = form_defaults(self.info)
        for change in (dict(trigger="ttc", ttc0_s="0"), dict(trigger="ttc", ttc0_s="1", x0_m="-1"),
                       dict(events=[("3", "30", "2"), ("2", "20", "1")]),
                       dict(speed_field="dv_kmh", dv_kmh="70"), dict(speed_field="v0_kmh", v0_kmh="-1")):
            with self.subTest(change=change):
                values = copy.deepcopy(defaults)
                values[1][1].update(change)
                with self.assertRaises(ValueError):
                    form_changes(defaults, values)

    def test_relative_speed_survives_ego_speed_edit(self):
        self.info["suite"] = "v2ch5"
        defaults = form_defaults(self.info)
        values = copy.deepcopy(defaults)
        values[0]["v0"] = "65"
        values[1][1]["speed_field"] = "dv_kmh"
        self.assertEqual(run_options(form_changes(defaults, values), "bicycle"),
                         ["--v0", "65", "--actor-param", "1.dv_kmh=6"])
        values[0]["v0"] = "5"
        with self.assertRaises(ValueError):
            form_changes(defaults, values)

    def test_custom_position_keeps_seed_precision(self):
        defaults = form_defaults(self.info)
        values = copy.deepcopy(defaults)
        values[1][1]["x0_m"] = "34.25212105222223"
        self.assertEqual(run_options(form_changes(defaults, values), "bicycle"),
                         ["--actor-param", "1.x0_m=34.25212105222223"])

    def test_ch5_replay_uses_aligned_inputs(self):
        self.assertEqual(cases.recording_category("v2ch5"), "ch5_ch3_aligned")
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            case = "CH5_CO-01_ch3only_run1"
            archive = root / "bicycle"
            folder = archive / "runs/v2ch5" / case
            (folder / "traj").mkdir(parents=True)
            (folder / "traj" / (case + ".csv")).touch()
            recording = folder / (case + ".jsonl")
            recording.touch()
            model = dict(scenario_scope="engineering_typical", plant="bicycle", signature="test",
                         input_profile="ch3_external")
            (archive / "model.json").write_text(json.dumps(model), encoding="utf-8")
            stamp = dict(verified=True, signature="test", suite="v2ch5", name=case)
            (folder / "execution.json").write_text(json.dumps(stamp), encoding="utf-8")
            with patch.object(cases, "ALIGNED_RESULTS", root):
                self.assertEqual(cases.verified_trajectory("v2ch5", case, "bicycle"), recording)

                third_case = "CH3_CO-01_MCTS_run1"
                third = archive / "runs/v2ch3" / third_case
                (third / "traj").mkdir(parents=True)
                (third / "traj" / (third_case + ".csv")).touch()
                third_recording = third / (third_case + ".jsonl")
                third_recording.touch()
                (third / "execution.json").write_text(
                    json.dumps(dict(stamp, suite="v2ch3", name=third_case)), encoding="utf-8")
                self.assertEqual(cases.current_ch3_recording("v2ch3", third_case, "bicycle"), third_recording)
                model["input_profile"] = "lstm"
                (archive / "model.json").write_text(json.dumps(model), encoding="utf-8")
                self.assertIsNone(cases.verified_trajectory("v2ch5", case, "bicycle"))


    def test_replay_labels_use_recorded_controller(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            case = "CH5_CO-01_joint_run1"
            current = dict(case=case, controller_mask=5, obstacle_risk_objective=False,
                           road_comfort_half_width_m=4)
            archived = dict(case=case, controller_mask=7)
            (folder / "scenario.json").write_text(json.dumps(archived), encoding="utf-8")
            self.assertIn("旧版控制 · 有障碍风险代价", cases.recorded_controller_settings(folder, case))
            (folder / (case + ".scenario.json")).write_text(json.dumps(current), encoding="utf-8")
            self.assertIn("±4 m", cases.recorded_controller_settings(folder, case))
            current.update(lateral_kernel="compact_cubic", lane_half_m=2.4)
            (folder / (case + ".scenario.json")).write_text(json.dumps(current), encoding="utf-8")
            self.assertIn("核 v2 · 支撑半宽 2.4 m", cases.recorded_controller_settings(folder, case))
            self.assertIn("控制配置未记录", cases.recorded_controller_settings(folder, case + "_other"))


if __name__ == "__main__":
    unittest.main()
