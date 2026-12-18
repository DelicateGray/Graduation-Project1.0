"""Launch the existing trajectory window with the thesis CarSim cases."""

import json
import subprocess
import sys
import tempfile
import tkinter as tk
from pathlib import Path
from tkinter import messagebox

ROOT = Path(__file__).resolve().parents[1]
EXPERIMENTS = ROOT / "final/experiments"
CATALOG = EXPERIMENTS / "results_cpp/chapters_qp_1218"
REPLAYS = ROOT / "work/replays"
PYTHON = [sys.executable, "-B", "-X", "utf8"]
sys.path.insert(0, str(EXPERIMENTS / "cpp_port/viewer"))

from app import Simulator
from cases import SCENES
from recordings import LiveRecording


class ThesisViewer(Simulator):
    def __init__(self, root, rebuilt):
        self.rebuilt = rebuilt
        self.index_rows = json.loads((CATALOG / "index.json").read_text("utf-8-sig"))
        self.configs = json.loads((CATALOG / "cases.json").read_text("utf-8-sig"))
        super().__init__(root)

    def _layout(self):
        super()._layout()
        self.replace_values(self.suite, ["论文定版"])
        self.replace_values(self.plant, ["CarSim"])
        self.repeat.configure(width=7)

    def update_cases(self, _event=None):
        methods = {"joint_k2": "第五章 · 联合控制", "ch3only": "第三章 · 规划",
                   "ch4only": "第四章 · 控制"}
        self.cases = {}
        for row in self.index_rows:
            scene = row["scene"]
            label = scene + " " + SCENES.get(scene.split("-")[0], "")
            choices = self.cases.setdefault(label, {title: {} for title in methods.values()})
            key = ("thesis", row["case"])
            choices[methods[row["arm"]]][str(row["run_id"])] = key
            self.durations[key] = self.configs[row["case"]]["duration_s"]
        self.replace_values(self.case, self.cases)
        self.update_methods()

    def recording_path(self):
        case = self.selection()[1]
        paths = (p for p in REPLAYS.glob(f"*/{case}/{case}.jsonl")
                 if (p.parent / "verified.json").is_file())
        return max(paths, key=lambda path: path.stat().st_mtime_ns, default=None)

    def start(self):
        if self.process:
            return
        case = self.selection()[1]
        row = next(item for item in self.index_rows if item["case"] == case)
        command = PYTHON + ["tools/run.py", row["scene"], str(row["run_id"]), row["arm"], "--simulate"]
        if self.rebuilt:
            command.append("--rebuilt")
        try:
            logs = ROOT / "work/viewer"
            logs.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=logs, suffix=".log", delete=False) as log:
                self.log = Path(log.name)
                self.process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        except OSError as error:
            messagebox.showerror("启动失败", str(error))
            return
        self.out = None
        self.frames, self.times, self.index = [], [], 0
        self.follow, self.playing = True, False
        self.status.set("正在载入预测模型…")
        self.set_busy(True)
        self.draw()

    def tick(self):
        # run.py announces its unique output folder before starting CarSim.
        if self.process and self.out is None:
            for line in self.log.read_text("utf-8", errors="replace").splitlines(keepends=True):
                if line.startswith("Output ") and line.endswith("\n"):
                    case = self.selection()[1]
                    self.out = Path(line[7:].strip()) / case
                    self.reader = LiveRecording(self.out / (case + ".jsonl"))
                    self.status.set("仿真运行中")
                    break
        super().tick()

    def finish(self, rc):
        self.process = self.reader = None
        self.follow = False
        try:
            if rc or self.out is None:
                raise RuntimeError(self.log.read_text("utf-8", errors="replace")[-800:])
            result = json.loads((self.out / "verified.json").read_text("utf-8"))
            state = "通过" if result["success"] else "未通过"
            self.status.set(f"仿真完成 · {state} · 最小净距 {result['gap_m']:.3f} m")
            self.source.set(str(self.out.relative_to(ROOT)))
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            self.status.set("仿真异常")
            self.source.set(str(self.log))
            if not self.closing:
                messagebox.showerror("仿真异常", f"{error}\n日志位置 {self.log}")
        self.set_busy(False)
        self.draw()


if __name__ == "__main__":
    rebuild = (ROOT / "vendor/acados").is_dir()
    if rebuild:
        subprocess.run(PYTHON + ["tools/build.py"], cwd=ROOT, check=True)
    window = tk.Tk()
    viewer = ThesisViewer(window, rebuild)
    window.mainloop()
