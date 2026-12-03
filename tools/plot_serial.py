"""Plot live Zephyr IMU data or replay a recorded CSV."""

import argparse
from collections import deque
from contextlib import ExitStack
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import re
import time
import tkinter as tk
from tkinter import ttk


BAUD = 115200
IMU_HZ = 120
WINDOW_SECONDS = 12
CHANNELS = (("横滚 Roll", "#0071a8"), ("俯仰 Pitch", "#a45318"), ("偏航 Yaw", "#7349a3"))
RECORD = re.compile(r"(?:DATA|STATS|EVENT|STATUS),.*")
ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
POSE_COLUMNS = ("relative_seconds", "roll_deg", "pitch_deg", "yaw_deg")


@dataclass
class ReplaySegment:
    label: str
    frames: list[tuple[float, float, float, float]]


def load_replay(path):
    """Read a host capture or the project's X/Y demonstration file."""
    segments = []
    current_group = None
    first_time = previous_time = 0.0
    with open(path, newline="", encoding="utf-8-sig") as source:
        rows = csv.DictReader(source)
        if not set(POSE_COLUMNS).issubset(rows.fieldnames or ()):
            raise ValueError("CSV 缺少时间或姿态列")
        for row in rows:
            try:
                seconds, roll, pitch, yaw = (float(row[column]) for column in POSE_COLUMNS)
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV 第 {rows.line_num} 行的时间或角度无效") from error
            if (not math.isfinite(seconds) or seconds < 0 or
                    any(not -180 <= angle <= 180 for angle in (roll, pitch, yaw))):
                raise ValueError(f"CSV 第 {rows.line_num} 行的时间或角度超出范围")

            axis = (row.get("test_axis") or "").strip()
            session = (row.get("session") or "").strip()
            group = (axis, session)
            if group != current_group:
                current_group = group
                first_time = previous_time = seconds
                name = {"X": "X 轴 · 横滚", "Y": "Y 轴 · 俯仰"}.get(axis, axis)
                label = name or (f"会话 {session}" if session else "姿态记录")
                segments.append(ReplaySegment(f"{len(segments) + 1}. {label}", []))
            if seconds < previous_time:
                raise ValueError(f"CSV 第 {rows.line_num} 行的时间早于同一段的上一帧")
            previous_time = seconds
            segments[-1].frames.append((seconds - first_time, roll, pitch, yaw))
    if not segments:
        raise ValueError("CSV 没有姿态记录")
    return segments


def parse_record(line):
    match = RECORD.search(ANSI.sub("", line.decode("ascii", errors="replace")).strip())
    if match is None:
        return None
    kind, *fields = match.group().split(",")
    try:
        if kind == "DATA" and len(fields) == 4:
            seq, *angles = map(int, fields)
            if not 0 <= seq <= 0xFFFFFFFF or any(abs(angle) > 180000 for angle in angles):
                return None
            return kind, (seq, *(angle / 1000 for angle in angles))
        if kind == "STATS" and len(fields) == 9:
            return kind, tuple(map(int, fields))
        if kind == "EVENT" and len(fields) == 2:
            return kind, (fields[0], int(fields[1]))
        if kind == "STATUS":
            return kind, dict(field.split("=", 1) for field in fields)
    except ValueError:
        return None
    return None


class Plot:
    def __init__(self, root, connection, output, replay=None):
        self.root = root
        self.connection = connection
        self.output = output
        self.replay = replay
        self.buffer = bytearray()
        self.points = deque(maxlen=200)
        self.start = time.monotonic()
        self.next_demo = 0
        self.first_seq = None
        self.last_seq = None
        self.session = 0
        self.root.title("Zephyr 六轴姿态仪")
        self.root.geometry("900x540")
        self.root.minsize(600, 360)

        bar = ttk.Frame(root, padding=(16, 10))
        bar.pack(fill="x")
        self.status = tk.StringVar(value=f"等待数据 · {connection.port}" if connection else "本地曲线演示")
        ttk.Label(bar, textvariable=self.status).pack(side="left")
        if replay is not None:
            self.status.set("CSV 回放")
            playback = ttk.Frame(root, padding=(16, 0, 16, 8))
            playback.pack(fill="x")
            self.segment_box = ttk.Combobox(playback, state="readonly", width=22,
                                           values=[segment.label for segment in replay])
            self.segment_box.pack(side="left")
            self.segment_box.current(0)
            self.segment_box.bind("<<ComboboxSelected>>", self.restart_replay)
            self.pause_button = ttk.Button(playback, text="暂停", command=self.toggle_replay)
            self.pause_button.pack(side="left", padx=(8, 4))
            ttk.Button(playback, text="从头播放", command=self.restart_replay).pack(side="left")
        elif connection:
            self.status_button = ttk.Button(bar, text="imu status", command=self.request_status)
            self.status_button.pack(side="right")

        self.canvas = tk.Canvas(root, bg="white", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=16)
        self.canvas.bind("<Configure>", lambda _event: self.draw())

        footer = ttk.Frame(root, padding=(16, 10))
        footer.pack(fill="x")
        self.values = tk.StringVar(value="等待姿态")
        ttk.Label(footer, textvariable=self.values).pack(anchor="w")
        self.diagnostics = ttk.Label(footer)
        self.diagnostics.pack(anchor="w")
        if replay is not None:
            self.restart_replay()
        self.root.after(40, self.poll)

    def request_status(self):
        try:
            self.connection.write(b"\nimu status\n")
        except OSError as error:
            self.disconnect(error)

    def disconnect(self, error):
        self.status.set(f"串口已断开 · {error}")
        self.connection.close()
        self.status_button.state(["disabled"])

    def accept(self, record):
        if record is None:
            return
        kind, fields = record
        if kind == "DATA":
            seq, roll, pitch, yaw = fields
            if self.first_seq is None or seq < self.last_seq:
                self.session += 1
                self.first_seq = seq
                self.points.clear()
            self.last_seq = seq
            seconds = (seq - self.first_seq) / IMU_HZ
            self.show_pose(seconds, roll, pitch, yaw)
            if self.output:
                self.output.writerow((self.session, seq, seconds, roll, pitch, yaw))
        elif kind == "STATS":
            hz, count, irq, timeout, overflow, gaps, errors, ring, queue = fields
            self.diagnostics.configure(
                text=f"{hz} Hz · 样本 {count} · INT1 {irq} · 超时 {timeout} · FIFO 溢出 {overflow}"
                     f" · 丢帧 {gaps + ring} · I²C 错误 {errors} · 串口消息丢弃 {queue}"
            )
        elif kind == "EVENT":
            self.status.set(f"{fields[0]} · {fields[1]}")
        else:
            self.status.set(f"{fields.get('mode', '')} · {fields.get('state', '')} · "
                            f"I²C {fields.get('i2c_addr', '')} · WHO_AM_I {fields.get('whoami', '')}")

    def show_pose(self, seconds, roll, pitch, yaw):
        self.points.append((seconds, roll, pitch, yaw))
        self.values.set(f"横滚 {roll:+.1f}°     俯仰 {pitch:+.1f}°     偏航 {yaw:+.1f}°")

    def restart_replay(self, _event=None):
        self.segment = self.replay[self.segment_box.current()]
        self.next_frame = 0
        self.replay_start = time.monotonic()
        self.paused_at = None
        self.points.clear()
        self.pause_button.configure(text="暂停", state="normal")
        self.read_replay()

    def toggle_replay(self):
        now = time.monotonic()
        if self.paused_at is None:
            self.paused_at = now
            self.pause_button.configure(text="继续")
        else:
            self.replay_start += now - self.paused_at
            self.paused_at = None
            self.pause_button.configure(text="暂停")

    def read_replay(self):
        frames = self.segment.frames
        if self.paused_at is not None or self.next_frame == len(frames):
            return
        elapsed = time.monotonic() - self.replay_start
        while self.next_frame < len(frames) and frames[self.next_frame][0] <= elapsed:
            self.show_pose(*frames[self.next_frame])
            self.next_frame += 1
        duration = frames[-1][0]
        progress = f"{self.segment.label} · {min(elapsed, duration):.1f} / {duration:.1f} 秒"
        if self.next_frame == len(frames):
            self.pause_button.configure(state="disabled")
            progress += " · 已播完"
        self.diagnostics.configure(text=progress)

    def read_serial(self):
        self.buffer.extend(self.connection.read(min(self.connection.in_waiting or 1, 4096)))
        lines = self.buffer.split(b"\n")
        self.buffer = lines.pop()
        if len(self.buffer) > 4096:
            self.buffer.clear()
        for line in lines:
            self.accept(parse_record(line))

    def read_demo(self):
        target = int((time.monotonic() - self.start) * 10)
        while self.next_demo <= target:
            sample = self.next_demo
            phase = (sample % 100) / 10
            roll = max(0.0, min(90.0, (phase - 2) * 45, (8 - phase) * 45))
            self.accept(("DATA", (sample * 12, roll, 0, 0)))
            self.next_demo += 1

    def poll(self):
        try:
            if self.replay is not None:
                self.read_replay()
            elif self.connection is None:
                self.read_demo()
            elif self.connection.is_open:
                self.read_serial()
        except OSError as error:
            if self.connection is not None:
                self.disconnect(error)
            else:
                self.status.set(str(error))
            return
        self.draw()
        self.root.after(40, self.poll)

    def draw(self):
        canvas = self.canvas
        canvas.delete("all")
        left, top = 54, 40
        right, bottom = canvas.winfo_width() - 22, canvas.winfo_height() - 42
        if right <= left or bottom <= top:
            return
        latest = self.points[-1][0] if self.points else 0
        start = max(0, latest - WINDOW_SECONDS)

        def x_at(seconds):
            return left + (seconds - start) * (right - left) / WINDOW_SECONDS

        def y_at(angle):
            return top + (180 - angle) * (bottom - top) / 360

        for angle in (-180, -90, 0, 90, 180):
            y = y_at(angle)
            canvas.create_line(left, y, right, y, fill="#b7c0c8" if angle == 0 else "#e6eaee")
            canvas.create_text(left - 8, y, text=f"{angle}°", anchor="e", fill="#3a4652")
        for i in range(0, WINDOW_SECONDS + 1, 2):
            x = x_at(start + i)
            canvas.create_line(x, top, x, bottom, fill="#e6eaee")
            canvas.create_text(x, bottom + 16, text=f"{start + i:.0f} s", fill="#3a4652")
        for index, (label, color) in enumerate(CHANNELS, start=1):
            canvas.create_text(left + (index - 1) * 112, 18, text=label, anchor="w", fill=color)
            coords = []
            previous = None
            for point in self.points:
                if point[0] < start:
                    continue
                angle = point[index]
                if previous is not None and (abs(previous[index] - angle) > 180 or
                                             point[0] - previous[0] > 0.25):
                    if len(coords) >= 4:
                        canvas.create_line(*coords, fill=color, width=2)
                    coords = []
                coords.extend((x_at(point[0]), y_at(angle)))
                previous = point
            if len(coords) >= 4:
                canvas.create_line(*coords, fill=color, width=2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="ST-LINK virtual COM port, e.g. COM5")
    source.add_argument("--demo", action="store_true", help="play a local reference motion")
    source.add_argument("--replay", type=Path, metavar="FILE", help="play a recorded attitude CSV")
    parser.add_argument("--csv", help="create a new CSV capture file")
    args = parser.parse_args(argv)
    if args.replay is not None and args.csv:
        parser.error("--csv is for --port or --demo")

    try:
        with ExitStack() as stack:
            connection = None
            output = None
            replay = load_replay(args.replay) if args.replay is not None else None
            if args.port:
                import serial
                connection = stack.enter_context(serial.Serial(args.port, BAUD, timeout=0,
                                                                write_timeout=0.2))
            if args.csv:
                handle = stack.enter_context(open(args.csv, "x", newline="", encoding="utf-8"))
                output = csv.writer(handle)
                output.writerow(("session", "sequence", "relative_seconds", "roll_deg",
                                 "pitch_deg", "yaw_deg"))
            root = tk.Tk()
            Plot(root, connection, output, replay)
            root.mainloop()
    except (OSError, ValueError, csv.Error, ImportError, tk.TclError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
