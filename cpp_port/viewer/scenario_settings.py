"""逐车工况编辑器。输入值来自运行器对当前算例的描述。"""

import json
import math
import subprocess
import tkinter as tk
from tkinter import messagebox, ttk

from cases import (CH5_SUITES, HIDDEN, controller_options, has_br_cruise_controller,
                   has_p2_joint_controller, joint_case, uses_cutin_tail)


TRIGGERS = {"none": "无变道", "time": "按时间", "gap": "按纵向中心距", "ttc": "按碰撞时间"}
TRIGGER_IDS = ("none", "time", "gap", "ttc")
GEOMETRY = (("x0_m", "初始纵向中心距 (m，前方为正)"), ("y0_m", "初始横向位置 (m，左侧为正)"),
            ("length_m", "车长 (m)"), ("width_m", "车宽 (m)"))
SPEED = {"dv_kmh": "自车减周车速度 (km/h)", "v0_kmh": "周车初速 (km/h)"}
MANOEUVRE = (("t0_s", "触发时刻 (s)"), ("d0_m", "触发纵向中心距 (m)"),
             ("ttc0_s", "触发 TTC (s)"), ("t_min_s", "最早触发时刻 (s)"),
             ("delay_s", "触发后驾驶延迟 (s)"), ("tlc_s", "变道总时长 (s)"), ("y_to_m", "目标横向位置 (m)"))
EGO = (("v0", "自车初速 (km/h)"), ("mu", "路面附着系数"))
EVENT_LABELS = ("开始时刻 (s)", "目标车速 (km/h)", "加减速度幅值 (m/s²)")
CI7_GAP, CI7_TIME = "13", "3.5"


def extreme_ci7_changes(info, changes):
    """Keep the initial distance travelled before the trigger and the seed's delay."""
    ego, actors = changes
    first = info["actors"][0]
    x0 = first["x0"] - first["d0"] + float(CI7_GAP)
    fields = dict(actors.get(1, {}), x0_m=repr(x0), d0_m=CI7_GAP, tlc_s=CI7_TIME)
    return ego, {**actors, 1: fields}


def number(value):
    return format(float(value), ".12g")


def describe_case(runner, suite, case, env):
    args = [str(runner), "--suite", suite, "--typical", "--case", case, "--describe-case"]
    read = subprocess.run(args + controller_options(suite, case, "bicycle"),
                          capture_output=True, encoding="utf-8", errors="replace",
                          creationflags=HIDDEN, env=env)
    if read.returncode:
        raise ValueError(read.stderr.strip() or "无法读取当前工况参数，请重新构建仿真器。")
    data = json.loads(read.stdout)
    if data.get("suite") != suite or data.get("case") != case:
        raise ValueError("运行器返回了另一个算例的参数。")
    if uses_cutin_tail(suite, case):
        if joint_case(case):
            if not has_p2_joint_controller(data):
                raise ValueError("当前程序缺少 P2 联合控制。请运行「CMake · 构建可视化仿真器」。")
        elif not has_br_cruise_controller(data) or data.get("cbf_lead_transport") != "interval_weighted_dx_dt":
            raise ValueError("当前程序缺少新版前车补偿或急刹跟车控制。请运行「CMake · 构建可视化仿真器」。")
    return data


def settings_available(selected):
    if not selected:
        return False
    suite, case = selected
    return suite in CH5_SUITES or (suite in ("v2ch4", "ch4kernel") and case.startswith("CH4_BS-"))


def lane_half_options(raw, default, plant, local_cap=None):
    try:
        radius = float(raw)
    except ValueError:
        radius = math.nan
    if not 1 < radius < 3.5:
        raise ValueError("横向支撑半径须大于 1 m 且小于 3.5 m")
    if local_cap is not None and radius > local_cap:
        raise ValueError(f"基础横向半径不能超过切入局部上限 {local_cap:.2f} m")
    if radius == default:
        return []
    return ["-CbfLaneHalf" if plant == "carsim" else "--cbf-lane-half", str(radius)]


def form_defaults(data):
    chapter5 = data["suite"] in CH5_SUITES
    ego_speed = float(data["ego_v0_mps"]) * 3.6
    ego = {"v0": number(ego_speed), "mu": number(data["mu"])} if chapter5 else {}
    actors = {}
    for position, a in enumerate(data["actors"], 1):
        slot = a.get("slot", position)
        if (not chapter5 and slot > 2) or not a.get("active", a["v0"] != 0.0 or a["y0"] >= -10):
            continue
        actors[slot] = {
            "x0_m": number(a["x0"]), "y0_m": number(a["y0"]), "length_m": number(a["length"]),
            "width_m": number(a["width"]), "dv_kmh": number(ego_speed - 3.6 * a["v0"]),
            "v0_kmh": number(3.6 * a["v0"]),
            "trigger": TRIGGER_IDS[a["lc_type"]], "t0_s": number(a["t0"]),
            "d0_m": number(a["d0"]), "ttc0_s": number(a["ttc0"]), "t_min_s": number(a["t_min"]),
            "delay_s": number(a["delay_s"]), "tlc_s": number(a["t_lc_s"]), "y_to_m": number(a["y_to"]),
            "events": tuple((number(t), number(3.6 * v), number(accel)) for t, v, accel in a["speed_events"])
        }
    return ego, actors


def checked(raw, label, *, positive=False, nonnegative=False):
    try:
        value = float(raw)
    except (ValueError, TypeError):
        raise ValueError(f"{label}需要填写数值") from None
    if not math.isfinite(value) or (positive and value <= 0) or (nonnegative and value < 0):
        raise ValueError(f"{label}超出有效范围")
    # Keep compact display values while preserving every bit of a typed seed parameter.
    display = number(value)
    return display if float(display) == value else repr(value)


def active_fields(trigger):
    fields = {key for key, _ in GEOMETRY}
    if trigger != "none":
        fields.update(("t_min_s", "delay_s", "tlc_s", "y_to_m"))
        fields.add({"time": "t0_s", "gap": "d0_m", "ttc": "ttc0_s"}[trigger])
    return fields


def form_changes(defaults, values):
    """Return native field names and only values changed by the operator."""
    base_ego, base_actors = defaults
    ego, actors = values
    result_ego, result_actors = {}, {}
    for key, label in EGO:
        if key in ego:
            value = checked(ego[key], label, positive=True)
            if value != base_ego[key]:
                result_ego[key] = value
    for slot, row in actors.items():
        original = base_actors[slot]
        trigger = row["trigger"]
        if trigger not in TRIGGERS:
            raise ValueError(f"周车 {slot} 的触发方式无效")
        changes = {}
        speed_key = row.get("speed_field", "v0_kmh")
        if speed_key not in SPEED:
            raise ValueError("请选择周车速度的输入方式")
        speed_value = checked(row[speed_key], f"周车 {slot} · {SPEED[speed_key]}", nonnegative=speed_key == "v0_kmh")
        ego_kmh = float(result_ego.get("v0", float(original["dv_kmh"]) + float(original["v0_kmh"])))
        if speed_value != original[speed_key] or (speed_key == "dv_kmh" and "v0" in result_ego):
            if speed_key == "dv_kmh" and float(speed_value) > ego_kmh + 1e-8:
                raise ValueError(f"周车 {slot} 的速度差对应负车速")
            changes[speed_key] = speed_value
        if trigger != original["trigger"]:
            changes["trigger"] = trigger
        active = active_fields(trigger)
        for key, label in GEOMETRY + MANOEUVRE:
            if key not in active:
                continue
            value = checked(row[key], f"周车 {slot} · {label}", positive=key in ("length_m", "width_m", "ttc0_s"),
                            nonnegative=key in ("t0_s", "t_min_s", "delay_s", "tlc_s"))
            if value != original[key]:
                changes[key] = value
        if trigger == "ttc" and float(row["x0_m"]) <= 0:
            raise ValueError(f"周车 {slot} 需位于自车前方才能选用 TTC 触发")
        events = []
        last_time = -1.0
        for event in row["events"]:
            t, v, accel = [checked(x, f"周车 {slot} · {label}", positive=(i == 2), nonnegative=(i != 2))
                           for i, (x, label) in enumerate(zip(event, EVENT_LABELS))]
            if float(t) <= last_time:
                raise ValueError(f"周车 {slot} 的速度事件必须按开始时刻递增")
            last_time = float(t)
            events.append((t, v, accel))
        if tuple(events) != original["events"]:
            changes["events"] = tuple(events)
        if changes:
            result_actors[slot] = changes
    return result_ego, result_actors


def run_options(changes, plant):
    ego, actors = changes
    options = []
    for key, value in ego.items():
        options.extend([{"v0": "-V0", "mu": "-Mu"}[key] if plant == "carsim" else "--" + key, value])
    overrides = []
    for slot, fields in actors.items():
        for key, value in fields.items():
            if key == "events":
                value = ",".join(":".join(event) for event in value) or "none"
            overrides.append(f"{slot}.{key}={value}")
    if plant == "carsim" and overrides:
        options.extend(["-ActorParams", ";".join(overrides)])
    elif plant != "carsim":
        for override in overrides:
            options.extend(["--actor-param", override])
    return options


class ActorForm:
    def __init__(self, parent, defaults, overrides, ego_speed, default_speed_key):
        self.parent = parent
        self.defaults = defaults
        self.values = {**defaults, **overrides}
        self.entries = {}
        for i, (key, label) in enumerate(GEOMETRY):
            self.field(parent, key, label, i // 2, 2 * (i % 2))
        self.ego_speed = ego_speed
        self.speed_key = next((key for key in SPEED if key in overrides), default_speed_key)
        self.speed_mode = ttk.Combobox(parent, values=list(SPEED.values()), width=24, state="readonly")
        self.speed_mode.grid(row=2, column=0, sticky="w", padx=4, pady=2)
        self.speed_mode.set(SPEED[self.speed_key])
        self.speed_entry = ttk.Entry(parent, width=15)
        self.speed_entry.grid(row=2, column=1, sticky="w", padx=(0, 10))
        self.speed_entry.insert(0, self.values[self.speed_key])
        self.speed_mode.bind("<<ComboboxSelected>>", self.switch_speed)
        trigger_frame = ttk.LabelFrame(parent, text="变道", padding=8)
        trigger_frame.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(7, 3))
        ttk.Label(trigger_frame, text="触发方式").grid(row=0, column=0, sticky="w")
        self.trigger = ttk.Combobox(trigger_frame, values=list(TRIGGERS.values()), width=16, state="readonly")
        self.trigger.grid(row=0, column=1, sticky="w")
        self.trigger.set(TRIGGERS[self.values["trigger"]])
        for i, (key, label) in enumerate(MANOEUVRE, 1):
            self.field(trigger_frame, key, label, i // 2, 2 * (i % 2))
        self.trigger.bind("<<ComboboxSelected>>", self.trigger_changed)
        self.trigger_changed()
        self.events_frame = ttk.LabelFrame(parent, text="纵向速度事件", padding=8)
        self.events_frame.grid(row=4, column=0, columnspan=4, sticky="ew", pady=3)
        for col, text in enumerate(EVENT_LABELS):
            ttk.Label(self.events_frame, text=text).grid(row=0, column=col, padx=4)
        self.events = []
        for event in self.values["events"]:
            self.add_event(event)
        ttk.Button(parent, text="添加速度事件", command=lambda: self.add_event(("", "", ""))).grid(
            row=5, column=0, sticky="w", pady=3)

    def field(self, parent, key, label, row, col):
        ttk.Label(parent, text=label).grid(row=row, column=col, sticky="w", padx=4, pady=2)
        entry = ttk.Entry(parent, width=15)
        entry.grid(row=row, column=col + 1, sticky="w", padx=(0, 10))
        entry.insert(0, self.values[key])
        self.entries[key] = entry

    def trigger_key(self):
        return next(k for k, name in TRIGGERS.items() if name == self.trigger.get())

    def switch_speed(self, _event=None):
        new_key = next(key for key, label in SPEED.items() if label == self.speed_mode.get())
        if new_key == self.speed_key:
            return
        try:
            current = checked(self.speed_entry.get(), SPEED[self.speed_key])
            ego_speed = float(checked(self.ego_speed(), "自车初速", positive=True))
        except ValueError as exc:
            self.speed_mode.set(SPEED[self.speed_key])
            messagebox.showerror("无法换算周车速度", str(exc), parent=self.parent)
            return
        converted = ego_speed - float(current)
        if math.isclose(converted, float(self.defaults[new_key]), rel_tol=1e-11, abs_tol=1e-9):
            converted = self.defaults[new_key]
        self.speed_key = new_key
        self.speed_entry.delete(0, tk.END)
        self.speed_entry.insert(0, number(converted))

    def trigger_changed(self, _event=None):
        enabled = active_fields(self.trigger_key())
        for key, entry in self.entries.items():
            entry.configure(state="normal" if key in enabled else "disabled")

    def add_event(self, values):
        line = len(self.events) + 1
        fields = []
        for col, value in enumerate(values):
            entry = ttk.Entry(self.events_frame, width=15)
            entry.grid(row=line, column=col, padx=4)
            entry.insert(0, value)
            fields.append(entry)
        remove = ttk.Button(self.events_frame, text="删除", width=5, command=lambda: self.remove_event(fields))
        remove.grid(row=line, column=3)
        fields.append(remove)
        self.events.append(fields)

    def remove_event(self, event):
        for widget in event:
            widget.destroy()
        self.events.remove(event)
        for row, fields in enumerate(self.events, 1):
            for widget in fields:
                widget.grid_configure(row=row)

    def read(self):
        return {**{k: v.get() for k, v in self.entries.items()}, "trigger": self.trigger_key(),
                "speed_field": self.speed_key, self.speed_key: self.speed_entry.get(),
                "events": [tuple(w.get() for w in fields[:3]) for fields in self.events]}


class ScenarioEditor:
    def __init__(self, parent, case, defaults, initial):
        self.window = tk.Toplevel(parent)
        self.window.title("工况参数 · " + case)
        self.window.transient(parent)
        self.defaults = defaults
        self.result = None
        body = ttk.Frame(self.window)
        body.pack(fill="both", expand=True)
        canvas = tk.Canvas(body, highlightthickness=0)
        scrollbar = ttk.Scrollbar(body, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        self.content = ttk.Frame(canvas, padding=12)
        canvas.create_window((0, 0), window=self.content, anchor="nw")
        def fit(_event):
            canvas.configure(scrollregion=canvas.bbox("all"), width=self.content.winfo_reqwidth(),
                             height=min(self.content.winfo_reqheight(), self.window.winfo_screenheight() - 170))
        self.content.bind("<Configure>", fit)
        buttons = ttk.Frame(self.window, padding=(12, 0, 12, 10))
        buttons.pack(fill="x")
        ttk.Button(buttons, text="恢复本工况默认", command=lambda: self.populate(({}, {}))).pack(side="left")
        ttk.Button(buttons, text="应用", command=self.apply).pack(side="right")
        ttk.Button(buttons, text="取消", command=self.window.destroy).pack(side="right", padx=6)
        self.bs = "_BS-" in case
        self.populate(initial)
        self.window.grab_set()
        self.window.wait_window()

    def populate(self, changes):
        for widget in self.content.winfo_children():
            widget.destroy()
        ego, actors = self.defaults
        edited_ego, edited_actors = changes
        self.ego = {}
        if ego:
            bar = ttk.Frame(self.content)
            bar.pack(fill="x", pady=(0, 6))
            for key, label in EGO:
                ttk.Label(bar, text=label).pack(side="left")
                entry = ttk.Entry(bar, width=10)
                entry.insert(0, edited_ego.get(key, ego[key]))
                entry.pack(side="left", padx=(3, 12))
                self.ego[key] = entry
        book = ttk.Notebook(self.content)
        book.pack(fill="both", expand=True)
        self.forms = {}
        for slot, fields in actors.items():
            label = f"周车 {slot}"
            if self.bs and slot in (1, 2):
                label = f"{'左' if float(fields['y0_m']) > 0 else '右'}侧切入车 {slot}"
            tab = ttk.Frame(book, padding=8)
            book.add(tab, text=label)
            if ego:
                ego_speed = self.ego["v0"].get
            else:
                seed_speed = float(fields["dv_kmh"]) + float(fields["v0_kmh"])
                ego_speed = lambda speed=seed_speed: speed
            self.forms[slot] = ActorForm(tab, fields, edited_actors.get(slot, {}), ego_speed,
                                         "dv_kmh" if self.bs and not ego else "v0_kmh")

    def apply(self):
        try:
            self.result = form_changes(self.defaults, ({k: e.get() for k, e in self.ego.items()},
                                                       {k: f.read() for k, f in self.forms.items()}))
        except ValueError as exc:
            messagebox.showerror("工况参数无效", str(exc), parent=self.window)
            return
        self.window.destroy()
