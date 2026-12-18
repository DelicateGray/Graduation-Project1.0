"""固定显示范围的等比例随车俯视图。"""

import math
import tkinter as tk


EGO = "#c24447"
AGENT = "#2868a2"
MPC = "#a0369d"
PLAN = "#13816c"
INK = "#20323d"
MUTED = "#536976"
X_MIN, X_MAX = -25, 75  # Longitudinal metres relative to the ego vehicle.
Y_HALF = 10  # Lateral metres on either side of the road centerline.


class RoadView(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg="#f6f9fa", highlightthickness=0, height=280)

    def draw(self, frame):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 80 or h < 40:
            return
        x0 = frame["ego"][0] if frame else 0.0
        span = X_MAX - X_MIN
        scale = min((w - 42) / span, (h - 30) / (2 * Y_HALF))
        left, cy = (w - scale * span) / 2, h / 2

        def screen(x, y):
            return left + (x - x0 - X_MIN) * scale, cy - y * scale

        right = left + span * scale
        self.create_rectangle(left, cy - 5.25*scale, right, cy + 5.25*scale,
                              fill="#e1e9ed", outline="")
        for y in (-5.25, -1.75, 1.75, 5.25):
            border = abs(y) == 5.25
            self.create_line(left, cy-y*scale, right, cy-y*scale,
                             fill="#647784" if border else "#94a4ad",
                             width=2 if border else 1, dash=() if border else (8, 6))

        def line(points, color, dash=()):
            if len(points) >= 2:
                coords = [v for x, y in points for v in screen(x, y)]
                self.create_line(*coords, fill=color, width=2, dash=dash)

        def vehicle(pose, color):
            x, y, yaw, length, width = pose
            c, s = math.cos(yaw), math.sin(yaw)

            def local(dx, dy):
                return screen(x + dx*c - dy*s, y + dx*s + dy*c)

            corners = [local(a*length, b*width) for a, b in
                       ((.5,.5), (.5,-.5), (-.5,-.5), (-.5,.5))]
            self.create_polygon(corners, fill=color, outline="white", width=1)
            self.create_line(*local(.23*length, -.35*width), *local(.23*length, .35*width),
                             fill="white", width=2)

        if frame:
            line(frame["plan"], PLAN, (6, 4))
            line(frame["mpc"], MPC)
            for agent in frame["agents"]:
                line(agent["pred"], AGENT)
            for agent in frame["agents"]:
                vehicle(agent["pose"], AGENT)
            vehicle(frame["ego"], EGO)

            # Clip all traces and vehicle footprints to the same letterboxed viewport.
            top, bottom = cy - Y_HALF * scale, cy + Y_HALF * scale
            bg = self["background"]
            for rect in ((0, 0, left, h), (right, 0, w, h),
                         (left, 0, right, top), (left, bottom, right, h)):
                self.create_rectangle(*rect, fill=bg, outline="")

        for x in range(math.ceil((x0 + X_MIN)/10)*10, math.floor((x0 + X_MAX)/10)*10 + 1, 10):
            tx, ty = screen(x, -6.2)
            self.create_text(tx, ty, text="{} m".format(x), fill=MUTED, font=("Segoe UI", 9))
