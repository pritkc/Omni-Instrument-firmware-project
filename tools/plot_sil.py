#!/usr/bin/env python3
"""Plot SIL traces (CSV, one row per simulated ms) as standalone SVG files.

  mkdir -p build/sil-trace
  OMNI_SIL_TRACE_DIR=$PWD/build/sil-trace ctest --preset dev -R 'SIL_0(10|29|33)'
  python3 tools/plot_sil.py build/sil-trace docs/img

The CSVs come from SilRig::traceTo() (tests/sil/SilRig.hpp). No third-party
packages: the SVG is written directly so CI needs only python3.
"""
import csv
import pathlib
import sys

SM = {0: "INIT", 1: "STANDBY", 2: "RUNNING", 3: "STOPPING", 4: "FAULT", 5: "SAFE_STOP"}
MON = {0: "Healthy", 1: "Suspect", 2: "Fault"}
INK, MUTED, GRID, BG = "#111111", "#666666", "#e5e5e5", "#ffffff"
SERIES, ACCENT, MARK = "#111111", "#e8590c", "#e8590c"

W, LEFT, RIGHT, TOP = 820, 170, 30, 40
PLOT_H, LANE_H, AXIS_H = 160, 30, 46


def load(path):
    with open(path, newline="") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def first(rows, pred, start=0):
    for r in rows:
        if r["t_ms"] >= start and pred(r):
            return int(r["t_ms"])
    raise ValueError("event not found in trace")


class Svg:
    def __init__(self, title, t0, t1, n_lanes):
        self.t0, self.t1 = t0, t1
        self.h = TOP + PLOT_H + 20 + n_lanes * LANE_H + AXIS_H
        self.parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{self.h}" viewBox="0 0 {W} {self.h}" '
            'font-family="system-ui,-apple-system,Segoe UI,Helvetica,Arial,sans-serif" font-size="12">',
            f'<rect width="{W}" height="{self.h}" fill="{BG}"/>',
            f'<text x="{LEFT}" y="22" font-size="15" font-weight="600" fill="{INK}">{title}</text>',
        ]
        self.lane_y = TOP + PLOT_H + 20

    def x(self, t):
        return LEFT + (t - self.t0) / (self.t1 - self.t0) * (W - LEFT - RIGHT)

    def add(self, s):
        self.parts.append(s)

    def analog(self, rows, series, ylabel, ymax):
        y = lambda v: TOP + PLOT_H - v / ymax * PLOT_H
        for i in range(5):
            v = ymax * i / 4
            label = f"{v:g}"
            self.add(f'<line x1="{LEFT}" x2="{W - RIGHT}" y1="{y(v):.1f}" y2="{y(v):.1f}" stroke="{GRID}"/>')
            self.add(f'<text x="{LEFT - 8}" y="{y(v) + 4:.1f}" text-anchor="end" fill="{MUTED}">{label}</text>')
        self.add(f'<text x="14" y="{TOP + PLOT_H / 2:.0f}" fill="{MUTED}">{ylabel}</text>')
        for k, (col, name, color) in enumerate(series):
            pts = " ".join(f"{self.x(r['t_ms']):.1f},{y(abs(r[col])):.1f}" for r in rows)
            self.add(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2"/>')
            lx = W - RIGHT - 190
            ly = TOP + 12 + k * 16
            self.add(f'<line x1="{lx}" x2="{lx + 18}" y1="{ly - 4}" y2="{ly - 4}" stroke="{color}" stroke-width="2"/>')
            self.add(f'<text x="{lx + 24}" y="{ly}" fill="{INK}">{name}</text>')

    def lane(self, rows, col, label, names=None):
        """A step lane: boolean (filled when 1) or an enum (segment labels)."""
        y0 = self.lane_y
        self.lane_y += LANE_H
        self.add(f'<text x="{LEFT - 8}" y="{y0 + 18}" text-anchor="end" fill="{INK}">{label}</text>')
        segs, start = [], rows[0]
        for prev, r in zip(rows, rows[1:]):
            if r[col] != prev[col]:
                segs.append((start["t_ms"], r["t_ms"], prev[col]))
                start = r
        segs.append((start["t_ms"], rows[-1]["t_ms"], rows[-1][col]))
        for a, b, v in segs:
            x0, x1 = self.x(a), self.x(b)
            if names is None:
                fill = SERIES if v else GRID
                self.add(f'<rect x="{x0:.1f}" y="{y0 + 6}" width="{x1 - x0:.1f}" height="16" fill="{fill}"/>')
            else:
                fill = {0: GRID, 1: "#fbe3d3", 2: "#f5c2c0"}.get(int(v) % 3, GRID) if names is MON else GRID
                if names is SM and SM.get(int(v)) in ("FAULT", "SAFE_STOP"):
                    fill = "#f5c2c0"
                self.add(f'<rect x="{x0:.1f}" y="{y0 + 6}" width="{x1 - x0:.1f}" height="16" fill="{fill}" '
                         f'stroke="{BG}"/>')
                if x1 - x0 > 40:
                    self.add(f'<text x="{x0 + 5:.1f}" y="{y0 + 18}" fill="{INK}">{names.get(int(v), v)}</text>')

    def label(self, t, text, row):
        x = self.x(t)
        anchor, dx = ("end", -4) if x > W - RIGHT - 260 else ("start", 4)
        self.add(f'<text x="{x + dx:.1f}" y="{TOP + PLOT_H - 8 - row * 15}" text-anchor="{anchor}" '
                 f'fill="{MARK}">{text}</text>')

    def marker(self, t, text, row):
        x = self.x(t)
        self.add(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{TOP}" y2="{self.lane_y}" stroke="{MARK}" '
                 'stroke-dasharray="4 3"/>')
        self.label(t, text, row)

    def time_axis(self, zero, label, step):
        y = self.lane_y + 8
        t = self.t0 - (self.t0 - zero) % step + (step if (self.t0 - zero) % step else 0)
        while t <= self.t1:
            self.add(f'<text x="{self.x(t):.1f}" y="{y + 12}" text-anchor="middle" fill="{MUTED}">{t - zero:g}</text>')
            t += step
        self.add(f'<text x="{(LEFT + W - RIGHT) / 2:.0f}" y="{y + 32}" text-anchor="middle" fill="{MUTED}">{label}</text>')

    def write(self, path):
        self.add("</svg>")
        pathlib.Path(path).write_text("\n".join(self.parts) + "\n")


def sil_010(rows, out):
    inj = first(rows, lambda r: abs(r["measured_rms_a"] - r["reported_rms_a"]) > 1e-3)
    fault = first(rows, lambda r: r["cur_monitor"] == 2)
    f6 = first(rows, lambda r: r["disable_req"] == 1, inj)
    end = min(inj + 140, int(rows[-1]["t_ms"]))
    win = [r for r in rows if inj - 20 <= r["t_ms"] <= end]
    s = Svg("SIL_010: micro's current sensor reads half, lamp on, Sitara F6", inj - 20, end, 4)
    s.analog(win, [("reported_rms_a", "reported by drive (R1)", SERIES),
                   ("measured_rms_a", "measured by micro (M1)", ACCENT)], "RMS phase current (A)", 50)
    s.lane(win, "cur_monitor", "micro current monitor", MON)
    s.lane(win, "lamp", "fault lamp")
    s.lane(win, "sm_state", "Sitara state", SM)
    s.lane(win, "disable_req", "disable requested")
    s.marker(inj, "sensor fault injected", 0)
    s.marker(fault, f"monitor Fault + lamp at +{fault - inj} ms", 1)
    (s.marker if f6 != fault else s.label)(f6, f"Sitara F6, disable requested at +{f6 - inj} ms", 2)
    s.time_axis(inj, "ms relative to sensor fault injected", 20)
    s.write(out / "sil_010_divergence.svg")


def sil_029(rows, out):
    f4 = first(rows, lambda r: r["sm_state"] == 4)
    off = first(rows, lambda r: r["output_disabled"] == 1, f4)
    win = [r for r in rows if f4 - 40 <= r["t_ms"] <= f4 + 160]
    s = Svg("SIL_029: Target Handler silent, full-scale fault ramp (300 A)", f4 - 40, f4 + 160, 3)
    s.analog(win, [("drive_iq_a", "drive current", SERIES)], "current (A)", 300)
    s.lane(win, "sm_state", "Sitara state", SM)
    s.lane(win, "cur_monitor", "micro current monitor", MON)
    s.lane(win, "output_disabled", "drive output disabled")
    s.marker(f4, "F4: FAULT, ramp at 3000 A/s", 0)
    s.marker(off, f"output disabled at +{off - f4} ms", 1)
    s.time_axis(f4, "ms relative to F4", 20)
    s.write(out / "sil_029_fault_ramp.svg")


def sil_033(rows, out):
    running = first(rows, lambda r: r["sm_state"] == 2)
    f1 = first(rows, lambda r: r["disable_req"] == 1, running)
    f14 = first(rows, lambda r: r["process_data"] == 0, f1)
    off = first(rows, lambda r: r["output_disabled"] == 1, f1)
    end = min(f1 + 15, int(rows[-1]["t_ms"]))
    win = [r for r in rows if f1 - 5 <= r["t_ms"] <= end]
    s = Svg("SIL_033: drive ignores the disable, F14 stops process data, SAFE_STOP", f1 - 5, end, 4)
    s.analog(win, [("drive_iq_a", "drive current", SERIES)], "current (A)", 60)
    s.lane(win, "sm_state", "Sitara state", SM)
    s.lane(win, "disable_req", "disable requested")
    s.lane(win, "process_data", "EtherCAT process data")
    s.lane(win, "output_disabled", "drive output disabled")
    s.marker(f1, "F1: disable requested", 0)
    s.marker(f14, f"F14 at +{f14 - f1} ms: process data stopped", 1)
    (s.marker if off != f14 else s.label)(off, f"drive watchdog off at +{off - f1} ms", 2)
    s.time_axis(f1, "ms relative to F1", 5)
    s.write(out / "sil_033_disable_not_confirmed.svg")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    src, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    for name, fn in (("SIL_010", sil_010), ("SIL_029", sil_029), ("SIL_033", sil_033)):
        csv_path = src / f"{name}.csv"
        if not csv_path.exists():
            sys.exit(f"missing {csv_path}: run the scenario with OMNI_SIL_TRACE_DIR set")
        fn(load(csv_path), out)
        print(f"wrote {name} plot")


if __name__ == "__main__":
    main()
