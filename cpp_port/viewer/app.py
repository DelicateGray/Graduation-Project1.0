"""自动驾驶闭环仿真与回放窗口。"""

import bisect
import csv
import math
import subprocess
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from cases import (ALIGNED_RESULTS, CH3_30_RESULTS, CH3_RESULTS, CH5_SUITES, CHAPTERS, CI_FIELDS, HIDDEN, MANUAL_OUTPUT, ROOT, current_ch3_recording,
                   final_ch3_recording, latest_manual_recording, load_cases, locate_runner, manual_run_dir,
                   controller_options, controller_settings_label, recorded_ci_settings, recorded_controller_settings, runner_environment, verified_trajectory)
from recordings import LiveRecording, load_recording
from road_view import AGENT, EGO, INK, MPC, MUTED, PLAN, RoadView
from scenario_settings import (CI7_GAP, CI7_TIME, ScenarioEditor, describe_case, extreme_ci7_changes,
                               form_defaults, lane_half_options, run_options, settings_available)


class Simulator:
    def __init__(self, root):
        self.root = root
        root.title("自动驾驶仿真 · 轨迹与控制")
        root.geometry("1080x730")
        root.minsize(800, 575)
        root.configure(bg="white")
        root.option_add("*Font", "{Microsoft YaHei UI} 10")
        self.frames, self.times = [], []
        self.index = 0
        self.process = self.reader = None
        self.cases = {}
        self.durations = {}
        self.ci_defaults = {}
        self.ci_selection = None
        self.lane_half_default = None
        self.recorded = {}
        self.scenario_edits = {}
        self.descriptions = {}
        self.follow = self.playing = self.closing = False
        self.source = tk.StringVar(value="选择工况后开始仿真，或打开已有轨迹")
        self.status = tk.StringVar(value="就绪")
        self.clock = tk.StringVar(value="0.00 s")
        self.values = tk.StringVar(value="车速  —      归一风险  —      屏障裕度  —")
        self._layout()
        self.update_cases()
        self.draw()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(60, self.tick)

    def _layout(self):
        base = tk.Frame(self.root, bg="white", padx=22, pady=14)
        base.pack(fill="both", expand=True)
        header = tk.Frame(base, bg="white")
        header.pack(fill="x")
        tk.Label(header, text="轨迹与控制", bg="white", fg=INK,
                 font=("Microsoft YaHei UI", 19, "bold")).pack(side="left")
        tk.Label(header, textvariable=self.status, bg="white", fg=PLAN).pack(side="right")
        bar = tk.Frame(base, bg="white", pady=10)
        bar.pack(fill="x")

        def selector(parent, label, values, width):
            tk.Label(parent, text=label, bg="white", fg=MUTED).pack(side="left", padx=(0, 4))
            field = ttk.Combobox(parent, values=values, width=width, state="readonly")
            field.pack(side="left", padx=(0, 10))
            if values:
                field.current(0)
            return field

        self.suite = selector(bar, "章节", list(CHAPTERS), 17)
        self.case = selector(bar, "典型工况", [], 23)
        self.method = selector(bar, "方法", [], 22)
        self.repeat = selector(bar, "重复", [], 3)
        self.suite.bind("<<ComboboxSelected>>", self.update_cases)
        self.case.bind("<<ComboboxSelected>>", self.update_methods)
        self.method.bind("<<ComboboxSelected>>", self.update_repeats)
        self.repeat.bind("<<ComboboxSelected>>", self.selection_changed)
        self.ci_bar = tk.Frame(base, bg="white")
        self.ci_entries = {}
        for key, title, *_ in CI_FIELDS:
            tk.Label(self.ci_bar, text=title, bg="white", fg=MUTED).pack(side="left", padx=(0, 3))
            entry = ttk.Entry(self.ci_bar, width=9)
            entry.pack(side="left", padx=(0, 12))
            self.ci_entries[key] = entry
        self.kernel_bar = tk.Frame(base, bg="white")
        tk.Label(self.kernel_bar, text="CBF 核基础横向半径 (m)", bg="white", fg=MUTED).pack(side="left", padx=(0, 3))
        self.lane_half_entry = ttk.Entry(self.kernel_bar, width=9)
        self.lane_half_entry.pack(side="left")
        self.ci7_button = ttk.Button(self.kernel_bar, text=f"填入极限 CI-7（{CI7_GAP} m / {CI7_TIME} s）",
                                     command=self.fill_extreme_ci7)
        actions = tk.Frame(base, bg="white")
        self.actions = actions
        actions.pack(fill="x", pady=(0, 6))
        self.plant = selector(actions, "车模", ("CarSim", "Bicycle"), 9)
        self.plant.bind("<<ComboboxSelected>>", self.selection_changed)
        self.run_button = tk.Button(actions, text="开始仿真", command=self.start,
                                    bg="#196455", fg="white", padx=12, relief="flat")
        self.run_button.pack(side="left")
        self.replay_button = ttk.Button(actions, text="回放本工况", command=self.replay_selected)
        self.replay_button.pack(side="left", padx=8)
        self.settings_button = ttk.Button(actions, text="工况参数…", command=self.edit_scenario)
        self.open_button = ttk.Button(actions, text="打开其他记录", command=self.open_file)
        self.open_button.pack(side="right")
        source = tk.Label(base, textvariable=self.source, bg="white", fg=MUTED, anchor="w", justify="left")
        source.pack(fill="x", pady=(0, 5))
        source.bind("<Configure>", lambda event: source.configure(wraplength=max(1, event.width - 4)))
        self.road = RoadView(base)
        self.road.pack(fill="both", expand=True)
        self.road.bind("<Configure>", lambda _: self.road.draw(self.current()))
        legend = tk.Frame(base, bg="white")
        legend.pack(fill="x", pady=(4, 8))
        for label, color in (("■ 自车", EGO), ("━ MPC 预测", MPC), ("┄ 长时域规划", PLAN),
                             ("■ 周车 / 周车预测", AGENT)):
            tk.Label(legend, text=label, fg=color, bg="white").pack(side="left", padx=(0, 15))
        tk.Label(legend, textvariable=self.clock, fg=INK, bg="white",
                 font=("Consolas", 13, "bold")).pack(side="right")
        tk.Label(base, textvariable=self.values, anchor="w", bg="white", fg=INK).pack(fill="x")
        self.chart = tk.Canvas(base, height=106, bg="white", highlightthickness=0)
        self.chart.pack(fill="x")
        self.chart.bind("<Configure>", lambda _: self.draw_chart())
        controls = tk.Frame(base, bg="white")
        controls.pack(fill="x", pady=(6, 0))
        self.play_button = ttk.Button(controls, text="播放", command=self.toggle)
        self.play_button.pack(side="left")
        self.progress = tk.DoubleVar(value=0)
        slider = ttk.Scale(controls, from_=0, to=1, variable=self.progress, command=self.seek)
        slider.pack(side="left", fill="x", expand=True, padx=12)
        self.live_button = ttk.Button(controls, text="跟随实时", command=self.go_live)
        self.live_button.pack(side="right")

    def current(self):
        return self.frames[self.index] if self.frames else None

    def update_cases(self, _event=None):
        chapter = self.suite.get()
        try:
            self.cases = load_cases(None, chapter, durations=self.durations, ci_defaults=self.ci_defaults)
        except (OSError, subprocess.SubprocessError, KeyError, ValueError) as exc:
            self.cases = {}
            self.replace_values(self.case, [])
            self.update_methods()
            self.status.set("未能加载工况")
            self.source.set(str(exc))
            return
        self.replace_values(self.case, self.cases)
        self.update_methods()

    @staticmethod
    def replace_values(field, values):
        values = list(values)
        field.configure(values=values)
        field.set(values[0] if values else "")

    def update_methods(self, _event=None):
        self.replace_values(self.method, self.cases.get(self.case.get(), {}))
        self.update_repeats()

    def update_repeats(self, _event=None):
        methods = self.cases.get(self.case.get(), {})
        self.replace_values(self.repeat, methods.get(self.method.get(), {}))
        self.selection_changed()

    def selection(self):
        runs = self.cases.get(self.case.get(), {}).get(self.method.get(), {})
        return runs.get(self.repeat.get())

    def edit_key(self):
        suite, case = self.selection()
        # A paired method uses exactly the same scene and repetition.
        return suite, case.split("_")[1], case.rsplit("_run", 1)[1]

    def current_description(self):
        suite, case = self.selection()
        runner = locate_runner(suite, case)
        stat = runner.stat()
        key = (str(runner), stat.st_mtime_ns, stat.st_size, suite, case)
        if key not in self.descriptions:
            self.descriptions[key] = describe_case(runner, suite, case, runner_environment(suite, case))
        return self.descriptions[key]

    def fill_extreme_ci7(self):
        # Chapter 4 recomputes the initial position from the trigger gap.
        # Chapter 5 exposes the initial position as an independent actor field.
        if self.selection()[0] == "ch4kernel":
            for key, value in (("ci_d0_m", CI7_GAP), ("ci_tlc_s", CI7_TIME)):
                entry = self.ci_entries[key]
                entry.delete(0, tk.END)
                entry.insert(0, value)
        else:
            try:
                info = self.current_description()
                defaults = form_defaults(info)
                key = self.edit_key()
                saved = self.scenario_edits.get(key)
                if saved and saved[0] != defaults:
                    raise ValueError("工况默认值已变化，请打开“工况参数”重新核对。")
                changes = extreme_ci7_changes(info, saved[1] if saved else ({}, {}))
                self.scenario_edits[key] = defaults, changes
                self.set_busy(False)
            except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
                messagebox.showerror("无法填入极限 CI-7", str(exc), parent=self.root)

    def edit_scenario(self):
        try:
            defaults = form_defaults(self.current_description())
            key = self.edit_key()
            saved = self.scenario_edits.get(key)
            initial = saved[1] if saved and saved[0] == defaults else ({}, {})
            changes = ScenarioEditor(self.root, self.selection()[1], defaults, initial).result
            if changes is not None:
                if any(changes):
                    self.scenario_edits[key] = defaults, changes
                else:
                    self.scenario_edits.pop(key, None)
                self.set_busy(False)
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            messagebox.showerror("无法读取工况参数", str(exc), parent=self.root)

    def recording_path(self):
        selected = self.selection()
        if selected:
            plant = self.plant.get().lower()
            verified = current_ch3_recording(*selected, plant) or final_ch3_recording(*selected, plant)
            if verified:
                return latest_manual_recording(*selected, plant, newer_than_ns=verified.stat().st_mtime_ns) or verified
            key = (plant, *selected)
            live = self.recorded.get(key)
            if not live or not live.is_file():
                live = latest_manual_recording(*selected, plant)
                if live:
                    self.recorded[key] = live
            return live or verified_trajectory(*selected, plant)

    def selection_changed(self, _event=None):
        self.frames, self.times, self.index = [], [], 0
        self.follow = self.playing = False
        selected = self.selection()
        defaults = self.ci_defaults.get(selected)
        if defaults:
            # Preserve edits when switching methods or plants for a paired comparison.
            scene_and_run = (self.case.get(), self.repeat.get())
            if self.ci_selection != scene_and_run:
                for key, entry in self.ci_entries.items():
                    entry.configure(state="normal")
                    entry.delete(0, tk.END)
                    entry.insert(0, defaults[key])
            self.ci_selection = scene_and_run
            self.ci_bar.pack(before=self.actions, fill="x", pady=(0, 7))
        else:
            self.ci_bar.pack_forget()
            self.ci_selection = None
        self.kernel_bar.pack_forget()
        self.ci7_button.pack_forget()
        self.set_busy(False)
        self.status.set("就绪")
        self.source.set("  /  ".join((self.suite.get(), self.case.get(), self.method.get(),
                                     "第 " + self.repeat.get() + " 次", self.plant.get())) if selected else "")
        if selected and selected[0] == "v2ch5":
            self.source.set(self.source.get() + "  /  第三章外部预测 · 30 s")
        if selected and selected[0] in ("v2ch4", "ch4kernel", *CH5_SUITES):
            try:
                settings = self.current_description()
                if "lane_half_m" in settings:
                    radius = settings["lane_half_m"]
                    key = (self.edit_key(), radius)
                    if key != self.lane_half_default:
                        self.lane_half_entry.delete(0, tk.END)
                        self.lane_half_entry.insert(0, format(radius, "g"))
                        self.lane_half_default = key
                    self.kernel_bar.pack(before=self.actions, fill="x", pady=(0, 7))
                    if selected[0] in ("ch4kernel", "ch5kernel") and "_CI-7_" in selected[1]:
                        self.ci7_button.pack(side="left", padx=12)
                self.source.set(self.source.get() + "  /  " + controller_settings_label(settings))
            except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
                self.source.set(self.source.get() + "  /  无法读取控制配置：" + str(exc))
        self.draw()

    def set_busy(self, busy):
        self.lane_half_entry.configure(state="disabled" if busy else "normal")
        self.ci7_button.configure(state="disabled" if busy else "normal")
        for entry in self.ci_entries.values():
            entry.configure(state="disabled" if busy else "normal")
        for field in (self.plant, self.suite, self.case, self.method, self.repeat):
            field.configure(state="disabled" if busy else "readonly")
        selected = self.selection()
        duration = self.durations.get(selected)
        if settings_available(selected):
            saved = self.scenario_edits.get(self.edit_key())
            count = len(saved[1][0]) + sum(map(len, saved[1][1].values())) if saved else 0
            self.settings_button.configure(text=f"工况参数（已改 {count} 项）" if count else "工况参数…",
                                           state="disabled" if busy else "normal")
            self.settings_button.pack(side="left")
        else:
            self.settings_button.pack_forget()
        self.run_button.configure(state="normal" if not busy and selected else "disabled",
                                  text=f"开始仿真（{duration:g} s）" if duration else "开始仿真")
        recording = None if busy else self.recording_path()
        title = "回放历史记录"
        if recording and (CH3_30_RESULTS in recording.parents or CH3_RESULTS in recording.parents):
            title = "回放第三章验证记录"
        elif recording and ALIGNED_RESULTS in recording.parents:
            title = "回放对齐验证记录"
        elif recording and MANUAL_OUTPUT in recording.parents:
            title = "回放手动记录"
        self.replay_button.configure(text=title, state="normal" if recording else "disabled")
        self.open_button.configure(state="disabled" if busy else "normal")
        self.live_button.configure(state="normal" if busy else "disabled")

    def start(self):
        if self.process or not self.selection():
            return
        plant = self.plant.get().lower()
        suite, case = self.selection()
        try:
            runner = locate_runner(suite, case)
            env = runner_environment(suite, case)
            settings = self.current_description() if suite in ("v2ch4", "ch4kernel", *CH5_SUITES) else {}
            if (suite, case) not in self.durations:
                load_cases(None, self.suite.get(), durations=self.durations, ci_defaults=self.ci_defaults)
            ci_options = controller_options(suite, case, plant)
            if "lane_half_m" in settings:
                radius = self.lane_half_entry.get()
                ci_options.extend(lane_half_options(radius, settings["lane_half_m"], plant,
                                                    settings.get("cutin_local_radius_m")))
                settings = dict(settings, lane_half_m=float(radius))
                if settings.get("cutin_local_radius_m") == float(radius):
                    settings.pop("cutin_tail_protection", None)
            profile = controller_settings_label(settings) if settings else ""
            defaults = self.ci_defaults.get((suite, case))
            if defaults:
                for key, title, cli_flag, ps_flag in CI_FIELDS:
                    raw = self.ci_entries[key].get().strip()
                    if raw == defaults[key]:
                        continue
                    try:
                        value = float(raw)
                    except ValueError:
                        raise ValueError(title + "需要填写数值") from None
                    if not math.isfinite(value) or (key == "ci_d0_m" and value <= 0) or (
                            key in ("ci_tlc_s", "ci_delay_s") and value < 0):
                        raise ValueError(title + "超出有效范围")
                    ci_options.extend([ps_flag if plant == "carsim" else cli_flag, str(value)])
            if settings_available((suite, case)):
                self.durations[suite, case] = float(settings["duration_s"])
                saved = self.scenario_edits.get(self.edit_key())
                if saved:
                    if saved[0] != form_defaults(settings):
                        raise ValueError("本次运行的工况默认值已变化，请打开“工况参数”重新核对。")
                    ci_options.extend(run_options(saved[1], plant))
            duration = self.durations[suite, case]
            folder = manual_run_dir(suite, plant, duration, case)
            folder.mkdir(parents=True, exist_ok=True)
            self.out = Path(tempfile.mkdtemp(prefix=case + "_", dir=str(folder)))
            if plant == "carsim":
                command = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                           str(ROOT / "cpp_port/scripts/run_carsim.ps1"), "-ExePath", str(runner),
                           "-Suite", suite, "-Case", case, "-OutDir", str(self.out), "-Viewer", "-Typical"]
            else:
                command = [str(runner), "--suite", suite, "--case", case, "--plant", plant,
                           "--out", str(self.out), "--viewer", "--typical"]
            with (self.out / "run.log").open("wb") as log:
                self.process = subprocess.Popen(command + ci_options, stdout=log, stderr=subprocess.STDOUT,
                                                cwd=str(ROOT), creationflags=HIDDEN, env=env)
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            messagebox.showerror("无法启动仿真", str(exc))
            return
        self.reader = LiveRecording(self.out / (case + ".jsonl"))
        self.frames, self.times, self.index = [], [], 0
        self.source.set(f"{self.plant.get()}   /   {case}   /   {duration:g} s" + ("  /  " + profile if profile else ""))
        self.follow, self.playing = True, False
        self.set_busy(True)
        self.status.set("仿真运行中")
        self.draw()

    def open_file(self):
        name = filedialog.askopenfilename(initialdir=str(MANUAL_OUTPUT if MANUAL_OUTPUT.is_dir() else ROOT / "results_cpp"),
                                          filetypes=[("仿真记录", "*.jsonl *.csv")])
        if name:
            self.show_recording(Path(name), "手动打开")

    def replay_selected(self):
        path = self.recording_path()
        if path:
            origin = "历史批次"
            if ALIGNED_RESULTS in path.parents:
                origin = "第三五章对齐验证批次"
            elif CH3_30_RESULTS in path.parents or CH3_RESULTS in path.parents:
                origin = "第三章验证批次"
            elif MANUAL_OUTPUT in path.parents:
                origin = "手动仿真"
            self.show_recording(path, " / ".join((origin, self.suite.get(), self.plant.get())))
        else:
            self.set_busy(False)

    def show_recording(self, path, label):
        if self.process:
            return
        try:
            frames = load_recording(path)
        except (OSError, ValueError, TypeError, KeyError, csv.Error) as exc:
            messagebox.showerror("无法打开记录", "请选择快照 JSONL 或 traj 目录内的轨迹 CSV。\n" + str(exc))
            return
        self.frames, self.times, self.index = frames, [f["t"] for f in frames], 0
        self.follow = self.playing = False
        folder = path.parent.parent if path.parent.name == "traj" else path.parent
        self.source.set(f"{label}  /  {path.name}  /  末帧 {self.times[-1]:g} s"
                        + "  /  " + recorded_controller_settings(folder, path.stem) + recorded_ci_settings(folder, path.stem))
        self.status.set("轨迹回放 · 实测位置" if path.suffix.lower() == ".csv" else "快照回放")
        self.draw()

    def finish(self, rc):
        self.process = self.reader = None
        self.follow = False
        try:
            with next(self.out.glob("metrics_*.csv")).open(encoding="utf-8-sig") as stream:
                metrics = next(csv.DictReader(stream))
            if rc or metrics["metrics_valid"] != "1":
                raise ValueError(metrics.get("error_message") or "结果无效")
            suite, case = self.selection()
            last_time = float(metrics["t_end"])
            complete = abs(last_time - self.durations[suite, case]) < .001
            if complete and self.frames:
                self.recorded[(self.plant.get().lower(), suite, case)] = self.out / (case + ".jsonl")
            outcome = "发生碰撞" if metrics["collision"] == "1" else "无碰撞"
            result = "仿真完成" if complete else f"仿真提前结束于 {last_time:g} s"
            self.status.set(result + " · " + outcome)
        except (StopIteration, OSError, KeyError, ValueError) as exc:
            self.status.set("仿真异常 · 返回码 {}".format(rc))
            if not self.closing:
                messagebox.showerror("仿真异常", "{}\n运行日志：{}".format(exc, self.out / "run.log"))
        settings = recorded_ci_settings(self.out, self.selection()[1])
        self.source.set(str(self.out.relative_to(ROOT)) + "  /  " + recorded_controller_settings(self.out, self.selection()[1]) + settings)
        self.set_busy(False)
        self.draw()

    def tick(self):
        if self.process:
            rc = self.process.poll()
            if self.reader:
                try:
                    new = self.reader.read()
                except (OSError, ValueError, TypeError, KeyError) as exc:
                    self.reader = None
                    self.status.set("快照读取失败")
                    messagebox.showerror("快照读取失败", str(exc))
                    new = []
                if new:
                    self.frames.extend(new)
                    self.times.extend(f["t"] for f in new)
                    if self.follow:
                        self.index = len(self.frames) - 1
                    self.draw()
            if rc is not None:
                self.finish(rc)
                if self.closing:
                    self.root.destroy()
                    return
        if self.playing:
            target = self.play_t + time.monotonic() - self.play_wall
            self.index = min(len(self.times)-1, bisect.bisect_right(self.times, target)-1)
            if target >= self.times[-1]:
                self.playing = False
            self.draw()
        self.root.after(50, self.tick)

    def toggle(self):
        if not self.frames:
            return
        if self.follow or self.playing:
            self.follow = self.playing = False
        else:
            if self.index == len(self.frames)-1:
                self.index = 0
            self.play_wall, self.play_t = time.monotonic(), self.times[self.index]
            self.playing = True
        self.draw()

    def seek(self, value):
        if self.frames:
            self.follow = self.playing = False
            self.index = round(float(value) * (len(self.frames)-1))
            self.draw()

    def go_live(self):
        if self.process and self.frames:
            self.follow, self.playing, self.index = True, False, len(self.frames)-1
            self.draw()

    def draw(self):
        frame = self.current()
        self.road.draw(frame)
        self.progress.set(self.index / max(1, len(self.frames)-1))
        self.play_button.configure(text="暂停" if self.playing or self.follow else "播放")
        self.live_button.configure(state="normal" if self.process else "disabled")
        self.clock.set("{:.2f} s".format(frame["t"] if frame else 0))

        def display(key, factor, digits):
            v = frame[key] if frame else None
            return format(v * factor, digits) if v is not None and math.isfinite(v) else "—"

        self.values.set("车速  {} km/h       归一风险  {}       屏障裕度  {}".format(
            display("vx", 3.6, ".1f"), display("rnorm", 1, ".3f"), display("h", 1, ".3f")))
        self.draw_chart()

    def draw_chart(self):
        c = self.chart
        c.delete("all")
        if not self.frames:
            return
        left, right, top, bottom = 53, max(80, c.winfo_width()-16), 15, 82
        duration = max(.001, self.times[-1]-self.times[0])
        values = [f[k] for f in self.frames for k in ("h", "rnorm")
                  if f[k] is not None and math.isfinite(f[k])]
        lo, hi = min([0] + values), max([.01] + values)

        def xy(t, v):
            return (left + (right-left)*(t-self.times[0])/duration,
                    bottom - (bottom-top)*(v-lo)/(hi-lo))

        for v in sorted({lo, 0, hi}):
            _, y = xy(0, v)
            c.create_line(left, y, right, y, fill="#dae2e5")
            c.create_text(left-6, y, text="{:.2f}".format(v), anchor="e", fill=MUTED)
        for key, color in (("rnorm", EGO), ("h", PLAN)):
            coords = []
            for f in self.frames:
                if f[key] is not None and math.isfinite(f[key]):
                    coords.extend(xy(f["t"], f[key]))
            if len(coords) >= 4:
                c.create_line(*coords, fill=color, width=2)
        cursor, _ = xy(self.times[self.index], 0)
        c.create_line(cursor, top, cursor, bottom, fill=INK, dash=(3, 3))
        c.create_text(left, bottom+12, anchor="w", text="归一风险", fill=EGO)
        c.create_text(left+75, bottom+12, anchor="w", text="屏障裕度", fill=PLAN)
        c.create_text(right, bottom+12, anchor="e", text="{:.1f} s".format(self.times[-1]), fill=MUTED)

    def close(self):
        if self.process:
            self.closing = True
            self.root.withdraw()  # 允许 CarSim 启动脚本完成许可证和结果清理。
        else:
            self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    app = Simulator(window)
    if "--start" in sys.argv:
        window.after(180, app.start)
    window.mainloop()
