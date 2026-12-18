"""Exercise runner options for paired planner and controller experiments."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


RUNNER = sys.argv.pop(1)
BASE = [RUNNER, "--suite", "v2ch3", "--plant", "bicycle", "--typical"]
CASE = "CH3_CI-01_MCTS_run1"
FLAGS = ["--mcts-gamma", "1", "--w-risk", "600", "--w-speed", "15", "--w-lane", "0"]


def describe(name, *flags):
    return json.loads(subprocess.check_output(BASE + ["--case", name, "--describe-case", *flags]))


class MctsOptionsTest(unittest.TestCase):
    def test_effective_settings(self):
        defaults = describe(CASE)
        changed = describe(CASE, *FLAGS)
        keys = ["mcts_gamma", "w_risk", "w_speed", "w_lane"]
        self.assertEqual([defaults[k] for k in keys], [.6, 400, 10, 1])
        self.assertEqual([changed[k] for k in keys], [1, 600, 15, 0])
        self.assertEqual({k for k in defaults if defaults[k] != changed[k]}, set(keys))

    def test_invalid_values(self):
        for flag, value in [("--mcts-gamma", "0"), ("--mcts-gamma", "1.01"),
                            ("--w-risk", "-1"), ("--w-speed", "nan"), ("--w-lane", "inf")]:
            with self.subTest(flag=flag, value=value):
                result = subprocess.run(BASE + ["--describe-case", "--case", CASE, flag, value],
                                        capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(flag, result.stderr)

    def test_paired_ablation_and_manifest(self):
        control = describe(CASE.replace("MCTS", "MCTSnoRisk"))
        default = describe(CASE)
        self.assertEqual({k for k in default if default[k] != control[k]}, {"case", "method", "mcts_use_risk"})
        self.assertEqual(control["mcts_use_risk"], 0)
        with tempfile.TemporaryDirectory(dir=Path.cwd()) as tmp:
            path = Path(tmp) / "cases.csv"
            subprocess.run(BASE + ["--method", "MCTSnoRisk", "--manifest", str(path), *FLAGS], check=True)
            with path.open(newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 36)
            self.assertEqual({int(r["run_id"]) for r in rows}, {1,2,3,70689,54101,23332})
            self.assertTrue(all(row["method"] == "MCTSnoRisk" and row["w_risk"] == "600"
                                and row["mcts_use_risk"] == "0" for row in rows))
            self.assertEqual(default["mpc_intervals"], 50)
            self.assertEqual(default["mpc_horizon_s"], default["mpc_intervals"] * default["mpc_sample_time_s"])
            for key in ("mpc_sample_time_s", "mpc_intervals", "mpc_horizon_s"):
                self.assertTrue(all(float(row[key]) == default[key] for row in rows))
            weight = default["road_comfort_weight"]
            if default["road_comfort_half_width_m"] is None:
                self.assertIsNone(weight)
                self.assertTrue(all(row["road_comfort_weight"] == "" for row in rows))
            else:
                self.assertGreater(weight, 0)
                self.assertTrue(all(float(row["road_comfort_weight"]) == weight for row in rows))

    def test_resume_checks_saved_weights_and_accepts_older_defaults(self):
        args = BASE + ["--case", CASE]
        with tempfile.TemporaryDirectory(dir=Path.cwd()) as tmp:
            folder = Path(tmp)
            with (folder / "metrics_v2ch3_bicycle.csv").open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow("name chapter scenario method plant run_id tier mu v0_kmh error metrics_valid success".split())
                writer.writerow([CASE, "CH3", "CI-01", "MCTS", "bicycle", 1, 1, .85, 60, 0, 1, 1])
            stamp = folder / (CASE + ".scenario.json")
            defaults = subprocess.check_output(args + ["--describe-case"], text=True)
            legacy = "".join(line for line in defaults.splitlines(keepends=True) if '"mcts_gamma"' not in line)
            stamp.write_bytes(legacy.encode())
            resume = args + ["--out", tmp, "--resume"]
            self.assertNotEqual(subprocess.run(resume, capture_output=True).returncode, 0)
            settings = json.loads(defaults)
            band = settings["road_comfort_half_width_m"]
            weight = settings["road_comfort_weight"]
            profile = folder / "controller_v2ch3_bicycle.txt"
            recorded_band = f"{band:.17g}" if band is not None else "none"
            prefix = f"obstacle_risk_objective=0\nroad_comfort_half_width_m={recorded_band}\n"
            different_weight = 1 if weight is None else weight + 1
            for weight_line in ("", f"road_comfort_weight={different_weight:.17g}\n"):
                profile.write_bytes((prefix + weight_line).encode())
                mismatch = subprocess.run(resume, capture_output=True, text=True)
                self.assertNotEqual(mismatch.returncode, 0)
                self.assertIn("Cannot resume", mismatch.stderr)
            old_profile = prefix + "road_comfort_weight=" + (f"{weight:.17g}" if weight is not None else "none") + "\n"
            profile.write_bytes(old_profile.encode())
            if settings["mpc_sample_time_s"] != 0.025:
                self.assertNotEqual(subprocess.run(resume, capture_output=True).returncode, 0)
            else:
                self.assertIn("resumed=1", subprocess.check_output(resume, text=True))
            timing = "".join(f"{key}={settings[key]:.17g}\n" for key in
                             ("mpc_sample_time_s", "mpc_intervals", "mpc_horizon_s"))
            profile.write_bytes((old_profile + timing).encode())
            self.assertIn("resumed=1", subprocess.check_output(resume, text=True))
            mismatch = subprocess.run(resume + FLAGS, capture_output=True, text=True)
            self.assertNotEqual(mismatch.returncode, 0)
            self.assertIn("different or unrecorded settings", mismatch.stderr)
            tuned = subprocess.check_output(args + ["--describe-case", *FLAGS], text=True)
            stamp.write_bytes(tuned.encode())
            self.assertIn("resumed=1", subprocess.check_output(resume + FLAGS, text=True))
            self.assertNotEqual(subprocess.run(resume, capture_output=True).returncode, 0)


class Chapter4KernelOptionsTest(unittest.TestCase):
    base = [RUNNER, "--suite", "ch4kernel", "--plant", "bicycle"]

    def describe(self, method, *flags):
        return json.loads(subprocess.check_output(self.base + ["--case", f"CH4_SIDE-01_{method}_run1",
                                                                "--describe-case", *flags]))

    def test_preview_catalog_matches_solver_capability(self):
        explicit = subprocess.run(self.base + ["--method", "full_preview", "--list-cases"],
                                  capture_output=True, text=True)
        catalog = subprocess.check_output(self.base + ["--list-cases"], text=True).splitlines()
        visible = [name for name in catalog if "_full_preview_run" in name]
        if explicit.returncode == 0:
            self.assertEqual(visible, explicit.stdout.splitlines())
            self.assertEqual(len(visible), 42)
        else:
            self.assertEqual(visible, [])
            self.assertIn("requires the predictive barrier solver build", explicit.stderr)

    def test_preview_resume_checks_solver_settings(self):
        case = "CH4_BR-02_full_preview_run1"
        if case not in subprocess.check_output(self.base + ["--list-cases"], text=True).splitlines():
            self.skipTest("requires a predictive barrier solver build")
        args = self.base + ["--case", case]
        current = subprocess.check_output(args + ["--describe-case"], text=True)
        settings = json.loads(current)
        self.assertEqual(settings["qp_solver_mode"], "ROBUST")
        self.assertIs(settings["qp_require_native_success"], True)
        self.assertEqual(settings["qp_retry_initialization"], "measured_actuator_rollout")
        self.assertEqual(settings["qp_retry_max_iterations"], 64)

        with tempfile.TemporaryDirectory(dir=Path.cwd()) as tmp:
            folder = Path(tmp)
            with (folder / "metrics_ch4kernel_bicycle.csv").open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow("name chapter scenario method plant run_id tier mu v0_kmh error metrics_valid success".split())
                writer.writerow([case, "CH4", "BR-02", "full_preview", "bicycle", 1, 1, .85, 60, 0, 1, 1])
            profile_keys = ("road_comfort_half_width_m", "road_comfort_weight",
                            "mpc_sample_time_s", "mpc_intervals", "mpc_horizon_s")
            profile = "obstacle_risk_objective=0\n" + "".join(
                f"{key}={settings[key]:.17g}\n" for key in profile_keys)
            (folder / "controller_ch4kernel_bicycle.txt").write_bytes(profile.encode())
            stamp = folder / (case + ".scenario.json")
            stamp.write_bytes(current.encode())
            resume = args + ["--out", tmp, "--resume"]
            self.assertIn("resumed=1", subprocess.check_output(resume, text=True))

            legacy = current
            policy_keys = {"qp_solver_mode", "qp_require_native_success",
                           "qp_retry_initialization", "qp_retry_max_iterations"}
            for key in policy_keys:
                legacy = legacy.replace(f', "{key}": {json.dumps(settings[key])}', "")
            self.assertEqual(set(settings) - set(json.loads(legacy)), policy_keys)
            stamp.write_bytes(legacy.encode())
            result = subprocess.run(resume, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("different or unrecorded settings", result.stderr)

    def test_k2_catalog_defaults_and_overrides(self):
        cases = subprocess.check_output(self.base + ["--scenario", "SIDE-01", "--list-cases"], text=True).splitlines()
        k2_case = "CH4_SIDE-01_full_k2_run1"
        if k2_case not in cases:
            unsupported = subprocess.run(self.base + ["--case", k2_case, "--describe-case"], capture_output=True, text=True)
            self.assertNotEqual(unsupported.returncode, 0)
            self.assertIn("NP=35", unsupported.stderr)
            return
        full = self.describe("full")
        k2 = self.describe("full_k2")
        defaults = dict(sigma_min_m=3., a_base=0., lane_half_m=2.2, gain=1.5, ttc_ref_s=4., d_enter_m=1.75,
                        r_thr=.20, gamma_cbf=.25, amplitude_mode="conflict", lateral_kernel="compact_cubic",
                        kernel_orientation="front_rotated", cutin_stage_amplitude=True, cutin_full_gap_m=.6,
                        cutin_zero_gap_m=.9, cutin_peak_amplitude=1., cutin_min_inward_travel_m=.1)
        for key, expected in defaults.items():
            self.assertEqual(k2[key], expected, key)
        self.assertEqual(self.describe("full_k2", "--ci-local-radius", "0"), k2)
        self.assertEqual(self.describe("full_k2", "--ci-local-radius", "2.2")["cutin_local_radius_m"], 2.2)
        local = subprocess.run(self.base + ["--case", k2_case, "--describe-case", "--ci-local-radius", "2.6"],
                               capture_output=True, text=True)
        if local.returncode == 0:
            expanded = json.loads(local.stdout)
            self.assertEqual(expanded["cutin_local_radius_m"], 2.6)
            self.assertEqual(expanded["lane_half_m"], 2.2)
            self.assertIs(expanded["qp_inactive_sides_masked"], True)
            self.assertIs(expanded["qp_require_native_success"], True)
            self.assertEqual(expanded["qp_release_initialization"], "measured_actuator_rollout")
            self.assertEqual(expanded["qp_retry_initialization"], "measured_actuator_rollout")
            self.assertEqual(expanded["post_brake_follow"], "straight_road_gap")
            self.assertEqual(expanded["cbf_lead_transport"], "interval_weighted_dx_dt")
            self.assertNotIn("closing_corridor", expanded)
            self.assertEqual(expanded["lead_brake_release"], "service_margin_ramp")
            self.assertEqual(expanded["release_handover"], "zero_torque")
            self.assertGreater(expanded["release_rate_nm_s"], 0)
            self.assertEqual(expanded["post_brake_pass"], "planned_lane_steering_reference")
            self.assertGreater(expanded["pass_lookahead_s"], 0)
            self.assertGreater(expanded["pass_cruise_preview_s"], 0)
            self.assertGreater(expanded["pass_cruise_filter_s"], 0)
            self.assertGreater(expanded["pass_cruise_hold_band_mps"], 0)
            self.assertEqual(expanded["qp_follow_refresh_speed_ratio"], .75)
            self.assertEqual(expanded["qp_service_mu0"], .1)
            self.assertNotIn("pass_cruise_preview_s", full)
            self.assertNotIn("qp_service_mu0", full)
            self.assertNotIn("lead_brake_release", full)
            self.assertNotIn("post_brake_pass", full)
            self.assertNotIn("cbf_lead_transport", full)
            self.assertGreater(expanded["follow_headway_s"], 0)
            self.assertGreater(expanded["follow_steering_decay_s"], 0)
            self.assertNotIn("post_brake_follow", full)
            self.assertNotIn("qp_inactive_sides_masked", full)
        else:
            self.assertIn("NP40", local.stderr)
        self.assertEqual(k2["actors"], full["actors"])
        self.assertEqual(k2["seed"], full["seed"])
        rotated = self.describe("full_rotated")
        self.assertNotIn("lane_half_m", rotated)
        self.assertEqual(rotated["amplitude_mode"], "patent")
        changes = dict(lane_half_m=2.6, r_thr=.3, gamma_cbf=.5, sigma_min_m=2., a_base=.1,
                       gain=2., ttc_ref_s=3., d_enter_m=2.5)
        tuned = self.describe("full_k2", "--cbf-lane-half", "2.6", "--cbf-r-thr", ".3", "--cbf-gamma", ".5",
                              "--ctl-sigma-min", "2", "--ctl-a-base", ".1", "--cbf-amp-gain", "2",
                              "--cbf-ttc-ref", "3", "--cbf-d-enter", "2.5")
        self.assertEqual(tuned, dict(k2, **changes))

    def test_carsim_duration_override(self):
        cmd = [RUNNER, "--plant", "carsim", "--suite", "ch4kernel", "--case",
               "CH4_SIDE-01_full_run1", "--describe-case"]
        original = json.loads(subprocess.check_output(cmd))
        extended = json.loads(subprocess.check_output(cmd + ["--duration-s", "35"]))
        self.assertEqual(extended, dict(original, duration_s=35.))
        for bad in ("0", "-1", "nan", "35.001", "1e100"):
            self.assertNotEqual(subprocess.run(cmd + ["--duration-s", bad], capture_output=True).returncode, 0)

    def test_matching_ellipse_control(self):
        full = self.describe("full")
        ellipse = self.describe("ellipse")
        self.assertEqual(ellipse["controller_mask"], 0x01 | 0x08)
        for key in ("actors", "ego_x0_m", "ego_y0_m", "ego_v0_mps", "duration_s",
                    "seed", "mu", "prediction_mode", "planner_mode"):
            self.assertEqual(full[key], ellipse[key], key)

    def test_reject_invalid_values_and_scope(self):
        for flag, values in [("--cbf-lane-half", ("1", "3.5", "nan", "2x")),
                             ("--cbf-gamma", ("0", "inf")), ("--cbf-r-thr", ("0", "1"))]:
            for value in values:
                with self.subTest(flag=flag, value=value):
                    read = subprocess.run(self.base + ["--method", "full_k2", "--list-cases", flag, value],
                                          capture_output=True, text=True)
                    self.assertNotEqual(read.returncode, 0)
                    self.assertIn(flag, read.stderr)
        for args in [self.base + ["--method", "full_rotated"], BASE + ["--method", "MCTS"]]:
            read = subprocess.run(args + ["--cbf-lane-half", "2.2", "--list-cases"], capture_output=True, text=True)
            self.assertNotEqual(read.returncode, 0)


class Chapter5KernelOptionsTest(unittest.TestCase):
    def runner(self, suite, *flags):
        return subprocess.run([RUNNER, "--suite", suite, "--plant", "bicycle", *flags],
                              capture_output=True, text=True)

    def settings(self, suite, case, *flags):
        result = self.runner(suite, "--case", case, "--describe-case", *flags)
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout)

    def test_explicit_preview_pairs_preserve_planner_and_traffic(self):
        supported = self.runner("ch4kernel", "--method", "full_preview", "--list-cases").returncode == 0
        for preview, base in (("joint_preview", "joint_k2"), ("ch4only_preview", "ch4only")):
            with self.subTest(method=preview):
                listed = self.runner("ch5kernel", "--scenario", "CI-7", "--method", preview, "--list-cases")
                if not supported:
                    self.assertNotEqual(listed.returncode, 0)
                    continue
                self.assertEqual(listed.returncode, 0, listed.stderr)
                self.assertCountEqual(listed.stdout.splitlines(),
                                      [f"CH5_CI-7_{preview}_run{r}" for r in range(1, 4)])
                for label in ("CI-7", "BR-02", "S5-mixed"):
                    settings = self.settings("ch5kernel", f"CH5_{label}_{preview}_run2")
                    baseline = self.settings("ch5kernel", f"CH5_{label}_{base}_run2")
                    cutin_keys = {"cutin_stage_amplitude", "cutin_full_gap_m", "cutin_zero_gap_m",
                                  "cutin_peak_amplitude", "cutin_min_inward_travel_m"}
                    self.assertTrue(cutin_keys <= baseline.keys())
                    self.assertTrue(cutin_keys.isdisjoint(settings))
                    for key in baseline.keys() - {"method", "case"} - cutin_keys:
                        self.assertEqual(settings[key], baseline[key], key)
                    fourth = self.settings("ch4kernel", "CH4_CI-7_full_preview_run2")
                    controls = {key for key in fourth if key.startswith(("barrier_", "qp_"))}
                    self.assertIn("barrier_mode", controls)
                    self.assertIn("qp_require_native_success", controls)
                    for key in controls:
                        self.assertEqual(settings[key], fourth[key], key)
                for suite in ("ch5", "v2ch5"):
                    self.assertNotEqual(self.runner(suite, "--method", preview, "--list-cases").returncode, 0)

    def test_union_catalog_and_single_domain_inputs(self):
        catalog = self.runner("ch5kernel", "--list-cases")
        # Check the actual Chapter 4 build capability independently of the new catalog.
        ch4 = self.runner("ch4kernel", "--method", "full_k2", "--list-cases")
        if ch4.returncode:
            self.assertNotEqual(catalog.returncode, 0)
            self.assertIn("NP=35", catalog.stderr)
            for suite in ("ch5", "v2ch5"):
                old = self.runner(suite, "--method", "joint_k2", "--list-cases")
                self.assertNotEqual(old.returncode, 0)
                self.assertIn("NP=35", old.stderr)
            return
        self.assertEqual(catalog.returncode, 0, catalog.stderr)
        methods = ("ch3only", "ch4only", "joint", "joint_k2")
        labels = {"CI-01", "CO-01", "LC-01", "DN-01", "BS-01", "CH-01",
                  "BR-02", "S1-dense", "S5-mixed"} | {f"CI-{i}" for i in range(1, 11)}
        expected = {f"CH5_{s}_{m}_run{r}" for s in labels for m in methods for r in (1,2,3,70689,54101,23332)}
        self.assertCountEqual(catalog.stdout.splitlines(), expected)
        ci1 = self.runner("ch5kernel", "--scenario", "CI-1", "--method", "joint_k2", "--list-cases")
        self.assertEqual(ci1.returncode, 0, ci1.stderr)
        self.assertCountEqual(ci1.stdout.splitlines(), [f"CH5_CI-1_joint_k2_run{r}" for r in (1,2,3,70689,54101,23332)])

        single = self.settings("ch5kernel", "CH5_CI-7_ch4only_run1")
        fourth = self.settings("ch4kernel", "CH4_CI-7_full_k2_run1")
        joint = self.settings("ch5kernel", "CH5_CI-7_joint_k2_run1")
        same_inputs = ("seed", "mu", "duration_s", "ego_v0_mps", "prediction_mode",
                       "scheduled_oracle", "actors", "controller_mask", "lateral_kernel",
                       "kernel_orientation", "lane_half_m", "sigma_min_m", "a_base",
                       "gain", "ttc_ref_s", "d_enter_m", "r_thr", "gamma_cbf")
        for key in same_inputs:
            self.assertEqual(fourth[key], single[key], key)
            self.assertEqual(joint[key], single[key], key)
        self.assertEqual(single["planner_mode"], fourth["planner_mode"])
        frozen = self.settings("v2ch3", "CH3_CO-01_MCTS_run1")
        ch3 = self.settings("ch5kernel", "CH5_CO-01_ch3only_run1")
        for key in ("planner_mode", "controller_mask", "seed", "duration_s", "prediction_mode",
                    "scheduled_oracle", "actors", "time_tau_s", "mcts_gamma", "w_risk", "w_speed", "w_lane"):
            self.assertEqual(frozen[key], ch3[key], key)
        self.assertEqual(joint["planner_mode"], frozen["planner_mode"])
        self.assertNotIn("lane_half_m", ch3)

    def test_joint_k2_selection_and_runtime_options(self):
        if self.runner("ch4kernel", "--method", "full_k2", "--list-cases").returncode:
            self.skipTest("requires NP=35")
        for suite, label in (("ch5kernel", "CI-7"), ("ch5", "CI-7"), ("v2ch5", "CO-01")):
            with self.subTest(suite=suite):
                case = f"CH5_{label}_joint_k2_run1"
                variant = self.settings(suite, case, "--cbf-lane-half", "2.4", "--cbf-amp-gain", "1.25")
                self.assertEqual((variant["lane_half_m"], variant["gain"]), (2.4, 1.25))
                legacy = self.settings(suite, f"CH5_{label}_joint_run1")
                self.assertEqual(legacy["prediction_mode"], variant["prediction_mode"])
                self.assertEqual(legacy["seed"], variant["seed"])
                self.assertEqual(legacy["actors"], variant["actors"])
                self.assertNotIn("lane_half_m", legacy)
                if suite != "ch5kernel":
                    self.assertNotIn("lane_half_m", self.settings(suite, f"CH5_{label}_ch4only_run1"))
                for method in ("ch3only", "joint"):
                    result = self.runner(suite, "--method", method, "--cbf-lane-half", "2.4", "--list-cases")
                    self.assertNotEqual(result.returncode, 0)
                listed = self.runner(suite, "--scenario", label, "--method", "joint", "--list-cases")
                self.assertEqual(listed.returncode, 0, listed.stderr)
                self.assertTrue(all("_joint_run" in line for line in listed.stdout.splitlines()))


if __name__ == "__main__":
    unittest.main()
