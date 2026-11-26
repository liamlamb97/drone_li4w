#!/usr/bin/env python3
"""Hiện cần và nút của tay cầm trong một cửa sổ nhỏ, luôn nằm trên cùng (đặt cạnh Gazebo).

Chỉ ĐỌC /dev/input/js0, chạy song song với drone_sim được (Linux cho nhiều chương trình cùng đọc).
    python3 tools/joy_view.py                       # /dev/input/js0, gán nút theo config/flight.conf
    python3 tools/joy_view.py --dev /dev/input/js1 --config config/manual.conf
    python3 tools/joy_view.py --dump                # chỉ in sự kiện ra terminal (tìm số nút)
"""
import argparse
import fcntl
import os
import re
import select
import struct
import sys

# Mặc định giống src/core/params.hpp (tay cầm DragonRise 0079:181c).
MAP = {"axis_yaw": 0, "axis_climb": 1, "axis_roll": 2, "axis_pitch": 3,
       "button_kill": 6, "button_arm_a": 8, "button_arm_b": 9, "button_mode": 7}
EVENT = struct.Struct("IhBB")      # struct js_event: time, value, type, number
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
JSIOCGAXES, JSIOCGBUTTONS, JSIOCGNAME = 0x80016A11, 0x80016A12, 0x80006A13 | (128 << 16)


def load_config(path):
    if not path or not os.path.exists(path):
        return
    for line in open(path, encoding="utf-8"):
        m = re.match(r"\s*(axis_\w+|button_\w+)\s*=\s*(-?\d+)", line)
        if m and m.group(1) in MAP:
            MAP[m.group(1)] = int(m.group(2))


class Joystick:
    def __init__(self, dev):
        self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        buf = bytearray(1)
        fcntl.ioctl(self.fd, JSIOCGAXES, buf)
        n_axes = buf[0]
        fcntl.ioctl(self.fd, JSIOCGBUTTONS, buf)
        n_buttons = buf[0]
        name = bytearray(128)
        fcntl.ioctl(self.fd, JSIOCGNAME, name)
        self.name = name.split(b"\0")[0].decode(errors="replace")
        self.axes = [0.0] * n_axes
        self.buttons = [0] * n_buttons

    def poll(self):
        """Đọc hết sự kiện đang chờ. Trả về list (loại, số, giá trị) để --dump in ra."""
        events = []
        while select.select([self.fd], [], [], 0)[0]:
            try:
                data = os.read(self.fd, EVENT.size * 64)
            except BlockingIOError:
                break
            if not data:
                raise OSError("tay cầm bị rút")
            for i in range(0, len(data) - EVENT.size + 1, EVENT.size):
                _, value, typ, num = EVENT.unpack_from(data, i)
                kind = typ & ~JS_INIT
                if kind == JS_AXIS and num < len(self.axes):
                    self.axes[num] = value / 32767.0
                elif kind == JS_BUTTON and num < len(self.buttons):
                    self.buttons[num] = value
                events.append((kind, num, value))
        return events


def dump(js):
    print(f"{js.name}: {len(js.axes)} trục, {len(js.buttons)} nút. Ctrl-C để dừng.")
    try:
        while True:
            select.select([js.fd], [], [])
            for kind, num, value in js.poll():
                print(f"{'nút' if kind == JS_BUTTON else 'trục'} {num}: {value}")
    except (KeyboardInterrupt, BrokenPipeError):
        pass


def gui(js, autoclose_ms):
    import tkinter as tk

    labels = {MAP["button_kill"]: "L1 KILL", MAP["button_arm_a"]: "L2 解鎖", MAP["button_arm_b"]: "R2 解鎖",
              MAP["button_mode"]: "R1"}
    W, H, R = 420, 300, 60
    root = tk.Tk()
    root.title("手把 " + js.name)
    root.attributes("-topmost", True)
    root.resizable(False, False)
    c = tk.Canvas(root, width=W, height=H, bg="#1e1e1e", highlightthickness=0)
    c.pack()

    def stick(cx, cy, ax, ay, title, hint):
        c.create_oval(cx - R, cy - R, cx + R, cy + R, outline="#666", width=2)
        c.create_line(cx - R, cy, cx + R, cy, fill="#333")
        c.create_line(cx, cy - R, cx, cy + R, fill="#333")
        x, y = js.axes[ax] if ax < len(js.axes) else 0, js.axes[ay] if ay < len(js.axes) else 0
        px, py = cx + x * R, cy + y * R
        c.create_oval(px - 11, py - 11, px + 11, py + 11, fill="#4aa3ff", outline="")
        c.create_text(cx, cy - R - 14, text=title, fill="#ddd", font=("Noto Sans CJK TC", 11))
        c.create_text(cx, cy + R + 14, text=hint, fill="#888", font=("Noto Sans CJK TC", 9))
        c.create_text(cx, cy + R + 30, text=f"{x:+.2f}  {y:+.2f}", fill="#888", font=("monospace", 9))

    def draw():
        c.delete("all")
        stick(105, 120, MAP["axis_yaw"], MAP["axis_climb"], "左搖桿", "上下: 高度  左右: 偏航")
        stick(315, 120, MAP["axis_roll"], MAP["axis_pitch"], "右搖桿", "傾斜 roll / pitch")
        # Nút có chức năng: hàng trên. Các nút khác: hàng dưới, chỉ ghi số.
        x = 20
        for num in [MAP["button_arm_a"], MAP["button_kill"], MAP["button_mode"], MAP["button_arm_b"]]:
            on = num < len(js.buttons) and js.buttons[num]
            fill = "#e04040" if on and num == MAP["button_kill"] else "#40c060" if on else "#333"
            c.create_rectangle(x, 8, x + 88, 34, fill=fill, outline="#666")
            c.create_text(x + 44, 21, text=labels[num], fill="white", font=("Noto Sans CJK TC", 10))
            x += 98
        others = [i for i in range(len(js.buttons)) if i not in labels]
        bw = min(34, (W - 20) // max(1, len(others)) - 4)
        x = 10
        for i in others:
            on = js.buttons[i]
            c.create_rectangle(x, H - 34, x + bw, H - 10, fill="#d0a020" if on else "#333", outline="#666")
            c.create_text(x + bw / 2, H - 22, text=str(i), fill="white", font=("monospace", 9))
            x += bw + 4

    def tick():
        try:
            js.poll()
        except OSError as e:
            root.title(f"手把: {e}")
            return
        draw()
        root.after(20, tick)   # ~50 Hz

    if autoclose_ms:
        shot = os.environ.get("JOY_VIEW_SHOT")  # để tự kiểm: lưu ảnh canvas ra PostScript
        if shot:
            root.after(autoclose_ms - 200, lambda: c.postscript(file=shot, colormode="color"))
        root.after(autoclose_ms, root.destroy)
    tick()
    root.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dev", default="/dev/input/js0")
    ap.add_argument("--config", default="config/flight.conf")
    ap.add_argument("--dump", action="store_true")
    ap.add_argument("--autoclose-ms", type=int, default=0, help=argparse.SUPPRESS)  # để tự kiểm
    a = ap.parse_args()
    load_config(a.config)
    try:
        js = Joystick(a.dev)
    except OSError as e:
        sys.exit(f"không mở được {a.dev}: {e}")
    if a.dump:
        dump(js)
    else:
        gui(js, a.autoclose_ms)


if __name__ == "__main__":
    main()
