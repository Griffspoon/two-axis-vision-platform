#!/usr/bin/env python3
"""Bench motor console for the SKR Mini E3 V3 (Marlin): manual motor control.

Use this during commissioning, before the main application has travel limits
and homing values: check jog directions, watch the Hall inputs while you move
each axis past its magnet, measure the tether-safe travel and the stopping
distance at each jog speed.

    python motor_console.py                 # window
    python motor_console.py --cli           # text console (works over SSH on the Pi)
    python motor_console.py --port SIM      # try it with the built-in simulator

SAFETY: this tool does not know where the head is. It does not enforce the
application's travel limits; it only caps the size of each move
(--max-move, default 45). Watch the cable winding and keep a hand near the
motor power switch. Move with low speeds first.
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from turret.marlin import LinkError, connect, list_ports, parse_m114, parse_m119  # noqa: E402


class Bench:
    """Thread-safe wrapper around the Marlin link for bench moves."""

    def __init__(self, pan_letter="X", tilt_letter="Y", max_move=45.0, log=print, idle_off=5.0):
        self.letters = {"pan": pan_letter.upper(), "tilt": tilt_letter.upper()}
        self.max_move = max_move
        self.idle_off = idle_off      # seconds idle before Marlin cuts motor current (0 = never)
        self.log = log
        self.link = None
        self.busy = threading.Lock()
        self.move_lock = threading.Lock()
        self._hold = None
        self._hold_thread = None
        self._hold_guard = threading.Lock()

    @property
    def connected(self):
        return self.link is not None and self.link.alive

    def connect(self, port, baud=115200):
        self.disconnect()
        self.link = connect(port, baud, 6.0, on_unsolicited=lambda l: self.log(f"<< {l}"),
                            on_reset=lambda l: self.log("!! controller reset - position unknown"),
                            on_lost=lambda r: self.log(f"!! connection lost: {r}"))
        self.log(f"Connected: {self.link.firmware}")
        # Let Marlin switch the motors off after idle_off seconds without a move, so they do
        # not sit at full holding current and overheat. The next move re-energises them.
        self.send(f"M84 S{int(round(self.idle_off))}")
        if self.idle_off > 0:
            self.log(f"Motors switch off after {int(round(self.idle_off))} s idle")
        self.send("M211 S0")      # host decides limits; Marlin soft endstops off
        self.send("G90")

    def disconnect(self):
        self.release()
        if self.connected:
            try:
                self.send("M84")     # leave the motors unpowered
            except Exception:
                pass
        if self.link is not None:
            self.link.close()
            self.link = None

    def send(self, line, timeout=3.0):
        if not self.connected:
            raise LinkError("not connected")
        with self.busy:
            self.log(f">> {line}")
            lines = self.link.send(line, timeout)
        for l in lines:
            self.log(f"<< {l}")
        return lines

    def move(self, axis, delta, speed):
        if abs(delta) > self.max_move:
            raise ValueError(f"move of {delta}° exceeds the {self.max_move}° per-move cap")
        if speed <= 0:
            raise ValueError("speed must be positive")
        L = self.letters[axis]
        with self.move_lock:          # one bounded move at a time
            self.send("G91")
            try:
                self.send(f"G1 {L}{delta:.4f} F{speed * 60:.1f}")
            finally:
                self.send("G90")
            self.send("M400", timeout=abs(delta) / speed * 2 + 5)

    def hall(self):
        st = parse_m119(self.send("M119"))
        return st

    def position(self):
        return parse_m114(self.send("M114"))

    def stop(self):
        self.release()
        if self.connected:
            self.log(">> M410 (quick stop)")
            try:
                self.link.write_now("M410")
            except LinkError as e:
                self.log(f"!! {e}")

    # -------- hold to move: continuous motion while the input is held
    # Short segments are queued just ahead of the motion so Marlin blends them into one
    # smooth move. Only ~LEAD_S of travel is ever queued, and on release (or when the
    # heartbeat stops, e.g. the window loses focus) M410 discards it and stops at once.
    SEG_S = 0.1
    LEAD_S = 0.15

    def hold(self, axis, direction, speed):
        """Hold one axis (arrow keys / on-screen buttons)."""
        self.hold_dirs({axis: direction}, speed)

    def hold_dirs(self, dirs, speed):
        """Hold any combination, e.g. {'pan': 1, 'tilt': -1}. Empty/zero = release."""
        dirs = {a: int(d) for a, d in dirs.items() if d}
        if not dirs:
            self.release()
            return
        with self._hold_guard:
            self._hold = {"dirs": dirs, "speed": float(speed), "beat": time.monotonic()}
            if self._hold_thread is None:
                self._hold_thread = threading.Thread(target=self._hold_loop, daemon=True)
                self._hold_thread.start()

    def beat(self):
        if self._hold:
            self._hold["beat"] = time.monotonic()

    def release(self):
        self._hold = None

    def _hold_loop(self):
        # Keep running sessions until nothing is held, so a press that lands while the
        # previous release is still stopping is not lost.
        while True:
            self._hold_session()
            with self._hold_guard:
                if self._hold is None:
                    self._hold_thread = None
                    return

    def _hold_session(self):
        started = False
        with self.move_lock:
            try:
                queued_until = time.monotonic()
                while True:
                    h = self._hold
                    now = time.monotonic()
                    if h is None:
                        break
                    if now - h["beat"] > 0.3:          # input went quiet: treat as released
                        with self._hold_guard:
                            if self._hold is h:
                                self._hold = None
                        break
                    if queued_until - now > self.LEAD_S:
                        time.sleep(0.01)
                        continue
                    speed = h["speed"]
                    if speed <= 0:
                        raise ValueError("speed must be positive")
                    dist = speed * self.SEG_S
                    if dist > self.max_move:
                        raise ValueError(f"speed too high for the {self.max_move}° per-move cap")
                    parts = " ".join(f"{self.letters[a]}{d * dist:.4f}" for a, d in h["dirs"].items())
                    # F is the combined (vector) speed: scale it so each axis gets `speed`.
                    feed = speed * 60 * (len(h["dirs"]) ** 0.5)
                    if not started:
                        self.send("G91")
                        started = True
                    self.send(f"G1 {parts} F{feed:.1f}")
                    queued_until = max(queued_until, now) + self.SEG_S
            except Exception as e:
                self.log(f"!! {e}")
                self._hold = None
            finally:
                if started and self.connected:
                    try:
                        self.link.write_now("M410")      # stop now and drop the queued travel
                        self.log(">> M410 (released)")
                        self.send("G90")
                        self.send("M400", timeout=5.0)
                    except Exception as e:
                        self.log(f"!! {e}")


# --------------------------------------------------------------------- GUI
def run_gui(args):
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk()
    root.title("Turret bench motor console")
    root.geometry("860x640")
    logbox = tk.Text(root, height=14, font=("TkFixedFont", 9), state="disabled")

    def log(msg):
        def put():
            logbox.config(state="normal")
            logbox.insert("end", msg + "\n")
            logbox.see("end")
            if int(logbox.index("end").split(".")[0]) > 2000:
                logbox.delete("1.0", "500.0")
            logbox.config(state="disabled")      # read-only, so W/A/S/D never type into it
        root.after(0, put)

    b = Bench(args.pan_letter, args.tilt_letter, args.max_move, log, args.idle_off)

    top = ttk.Frame(root, padding=6)
    top.pack(fill="x")
    port = tk.StringVar(value=args.port or "")
    box = ttk.Combobox(top, textvariable=port, width=50,
                       values=[f"{p}  ({d})" for p, d in list_ports()])
    box.pack(side="left")
    status = ttk.Label(top, text="not connected", foreground="#c62828")
    status.pack(side="right")

    def bg(fn, *a):
        def run():
            try:
                fn(*a)
            except Exception as e:
                log(f"!! {e}")
        threading.Thread(target=run, daemon=True).start()

    def do_connect():
        p = port.get().split(" ")[0]
        if not p:
            messagebox.showwarning("Port", "Choose a port (SIM = simulator)")
            return
        bg(b.connect, p)

    ttk.Button(top, text="Connect", command=do_connect).pack(side="left", padx=4)
    ttk.Button(top, text="Disconnect", command=lambda: bg(b.disconnect)).pack(side="left")

    ctl = ttk.LabelFrame(root, text="Jog  (hold W/A/S/D anywhere in this window; or click the pad "
                                    "for arrow keys; Esc = stop)", padding=6)
    ctl.pack(fill="x", padx=6)
    step = tk.StringVar(value="1")
    speed = tk.StringVar(value="30")
    mode = tk.StringVar(value="step")
    ttk.Label(ctl, text="Step °").grid(row=0, column=0)
    step_box = ttk.Combobox(ctl, textvariable=step, values=("0.2", "1", "5", "10", "45"), width=6)
    step_box.grid(row=0, column=1)
    ttk.Label(ctl, text="Speed °/s").grid(row=0, column=2)
    speed_box = ttk.Combobox(ctl, textvariable=speed, width=6,
                             values=("2", "5", "10", "15", "30", "60", "90", "120", "max"))
    speed_box.grid(row=0, column=3)
    ttk.Radiobutton(ctl, text="Step", value="step", variable=mode).grid(row=0, column=4)
    ttk.Radiobutton(ctl, text="Hold to move", value="hold", variable=mode).grid(row=0, column=5)
    ttk.Label(ctl, foreground="#555", text=(
        f"W/S = tilt up/down, A/D = pan left/right (always hold-to-move; two keys = both axes). "
        f"'max' = {args.max_speed:g} °/s.")).grid(row=2, column=0, columnspan=6, sticky="w")

    def get_speed():
        """Speed box value in °/s; 'max' (or anything above it) is the --max-speed limit."""
        txt = speed.get().strip().lower()
        v = args.max_speed if txt in ("max", "") else float(txt)
        if v <= 0:
            raise ValueError("speed must be positive")
        return min(v, args.max_speed)

    pad = tk.Frame(ctl, takefocus=1, highlightthickness=2, highlightcolor="#1565c0", padx=6, pady=6)
    pad.grid(row=1, column=0, columnspan=6, pady=6)
    pad.bind("<Button-1>", lambda e: pad.focus_set())
    arrows = {"Left": ("pan", -1, 1, 0, "◀ Pan −"), "Right": ("pan", 1, 1, 2, "Pan + ▶"),
              "Up": ("tilt", 1, 0, 1, "▲ Tilt +"), "Down": ("tilt", -1, 2, 1, "▼ Tilt −")}
    wasd = {"w": ("tilt", 1), "s": ("tilt", -1), "a": ("pan", -1), "d": ("pan", 1)}
    held = set()          # arrow keys / pad buttons
    wheld = set()         # W/A/S/D keys

    def update_hold():
        """Send the combined held direction (W/A/S/D always hold; arrows only in Hold mode)."""
        dirs = {"pan": 0, "tilt": 0}
        for k in wheld:
            ax, d = wasd[k]
            dirs[ax] += d
        if mode.get() == "hold":
            for k in held:
                ax, d = arrows[k][0], arrows[k][1]
                dirs[ax] += d
        dirs = {ax: max(-1, min(1, d)) for ax, d in dirs.items()}
        if not any(dirs.values()) or not b.connected:
            b.release()
            return
        try:
            b.hold_dirs(dirs, get_speed())
        except ValueError as e:
            log(f"!! {e}")

    def press(key):
        if key in held or not b.connected:
            return
        held.add(key)
        axis, d = arrows[key][0], arrows[key][1]
        try:
            if mode.get() == "step":
                bg(b.move, axis, d * float(step.get()), get_speed())
            else:
                update_hold()
        except ValueError as e:
            log(f"!! {e}")

    def release(key):
        held.discard(key)
        update_hold()

    def ticker():
        """Heartbeat while anything is held; let go of everything if the window loses focus."""
        try:
            focused = root.focus_get() is not None
        except Exception:
            focused = True
        if (held or wheld) and not focused:
            held.clear()
            wheld.clear()
            b.release()
        elif wheld or (held and mode.get() == "hold"):
            b.beat()
        root.after(100, ticker)
    ticker()

    pending = {}

    def kpress(key):
        if key in pending:                     # X11 auto-repeat sends release+press pairs
            root.after_cancel(pending.pop(key))
            return "break"
        press(key)
        return "break"

    def krelease(key):
        pending[key] = root.after(40, lambda: (pending.pop(key, None), release(key)))
        return "break"

    for key, (axis, d, r, c, label) in arrows.items():
        btn = tk.Button(pad, text=label, width=9)
        btn.grid(row=r, column=c, padx=3, pady=3)
        btn.bind("<ButtonPress-1>", lambda e, k=key: press(k))
        btn.bind("<ButtonRelease-1>", lambda e, k=key: release(k))
        pad.bind(f"<KeyPress-{key}>", lambda e, k=key: kpress(k))
        pad.bind(f"<KeyRelease-{key}>", lambda e, k=key: krelease(k))
    pad.bind("<FocusOut>", lambda e: (held.clear(), update_hold()))

    # ---- W/A/S/D: hold to move, anywhere in the window except while typing in a text box
    wpending = {}

    def typing_in(widget):
        try:
            return widget.winfo_class() in ("Entry", "TEntry", "TCombobox", "Spinbox")
        except Exception:
            return False

    def wasd_press(e):
        k = (e.keysym or "").lower()
        if k not in wasd or typing_in(e.widget):
            return None
        if k in wpending:                      # auto-repeat on Linux: ignore
            root.after_cancel(wpending.pop(k))
            return "break"
        if k not in wheld:                     # auto-repeat on Windows: ignore
            if not b.connected:
                return "break"
            wheld.add(k)
            update_hold()
        return "break"

    def wasd_release(e):
        k = (e.keysym or "").lower()
        if k not in wasd or typing_in(e.widget):
            return None

        def done():
            wpending.pop(k, None)
            wheld.discard(k)
            update_hold()
        wpending[k] = root.after(40, done)
        return "break"

    # After choosing a step or speed, hand the keyboard back so W/A/S/D drive right away.
    for box in (step_box, speed_box):
        box.bind("<<ComboboxSelected>>", lambda e: pad.focus_set())
        box.bind("<Return>", lambda e: pad.focus_set())
    root.bind_all("<KeyPress>", wasd_press, add="+")
    root.bind_all("<KeyRelease>", wasd_release, add="+")

    def stop():
        held.clear()
        wheld.clear()
        bg(b.stop)
    tk.Button(pad, text="STOP", bg="#c62828", fg="white", width=9, command=stop) \
        .grid(row=1, column=1, padx=3, pady=3)
    root.bind_all("<Escape>", lambda e: stop())

    tools = ttk.LabelFrame(root, text="Controller", padding=6)
    tools.pack(fill="x", padx=6)
    hall_lbl = ttk.Label(tools, text="Hall: —", font=("TkFixedFont", 10))
    pos_lbl = ttk.Label(tools, text="Position: —", font=("TkFixedFont", 10))
    watch = tk.BooleanVar(value=False)
    last_hall = {}

    def read_hall():
        st = b.hall()
        txt = "  ".join(f"{k}: {v}" for k, v in st.items())
        root.after(0, lambda: hall_lbl.config(text=f"Hall: {txt}"))
        changed = {k: v for k, v in st.items() if last_hall.get(k) not in (None, v)}
        if changed:
            log(f"** Hall change: {changed}")
        last_hall.update(st)

    def read_pos():
        p = b.position()
        root.after(0, lambda: pos_lbl.config(text=f"Position (Marlin units): {p}"))

    def watcher():
        while True:
            time.sleep(0.3)
            if watch.get() and b.connected and not b.busy.locked():
                try:
                    read_hall()
                except Exception as e:
                    log(f"!! {e}")

    threading.Thread(target=watcher, daemon=True).start()
    for i, (text, fn) in enumerate((("Motors ON (M17)", lambda: b.send("M17")),
                                    ("Motors OFF (M84)", lambda: b.send("M84")),
                                    ("Read Hall (M119)", read_hall),
                                    ("Read position (M114)", read_pos),
                                    ("Set zero here (G92 X0 Y0)", lambda: b.send(
                                        f"G92 {b.letters['pan']}0 {b.letters['tilt']}0")))):
        ttk.Button(tools, text=text, command=lambda f=fn: bg(f)).grid(row=0, column=i, padx=2)
    ttk.Checkbutton(tools, text="Watch Hall inputs", variable=watch).grid(row=1, column=0, sticky="w")
    hall_lbl.grid(row=1, column=1, columnspan=4, sticky="w")
    pos_lbl.grid(row=2, column=0, columnspan=5, sticky="w")

    raw = ttk.Frame(root, padding=6)
    raw.pack(fill="x")
    gcode = tk.StringVar()
    ttk.Label(raw, text="G-code:").pack(side="left")
    ent = ttk.Entry(raw, textvariable=gcode, width=40)
    ent.pack(side="left", padx=4)
    ent.bind("<Return>", lambda e: (bg(b.send, gcode.get(), 30.0), gcode.set("")))
    ttk.Button(raw, text="Send", command=lambda: (bg(b.send, gcode.get(), 30.0), gcode.set(""))) \
        .pack(side="left")
    ttk.Label(root, foreground="#b26a00", padding=(6, 0), text=(
        f"No travel limits are enforced here (per-move cap {args.max_move}°). Watch the cable. "
        f"Pan = {b.letters['pan']}, tilt = {b.letters['tilt']}.")).pack(fill="x")
    logbox.pack(fill="both", expand=True, padx=6, pady=6)

    def refresh():
        status.config(text="connected" if b.connected else "not connected",
                      foreground="#2e7d32" if b.connected else "#c62828")
        root.after(500, refresh)
    refresh()

    def close():
        b.disconnect()
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", close)
    if args.port:
        do_connect()
    root.mainloop()


# --------------------------------------------------------------------- CLI
HELP = """Commands (angles in Marlin units - degrees if steps/mm is set to steps/degree):
  p <deg> [speed]     move pan by <deg> (e.g. p 5, p -1 3)
  t <deg> [speed]     move tilt by <deg>
  speed <deg/s>       default speed for moves
  hall                read Hall inputs (M119)
  watch <seconds>     print Hall inputs every 0.3 s for a while
  pos                 read position (M114)
  zero                set the current position as 0,0 (G92)
  on / off            motors on (M17) / off (M84)
  stop                quick stop (M410)
  g <gcode>           send raw G-code, e.g.  g M503
  ports               list serial ports
  help | quit
"""


def run_cli(args):
    def log(msg):
        if args.verbose or not msg.startswith((">>", "<<")):
            print(msg)
    b = Bench(args.pan_letter, args.tilt_letter, args.max_move, log, args.idle_off)
    port = args.port
    if not port:
        for p, d in list_ports():
            print(f"  {p:30} {d}")
        port = input("Port: ").strip()
    b.connect(port)
    speed = 5.0
    print(HELP)
    while True:
        try:
            line = input("motor> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        cmd, *rest = line.split()
        try:
            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                print(HELP)
            elif cmd in ("p", "t"):
                v = float(rest[1]) if len(rest) > 1 else speed
                b.move("pan" if cmd == "p" else "tilt", float(rest[0]), v)
                print("position:", b.position())
            elif cmd == "speed":
                speed = float(rest[0])
            elif cmd == "hall":
                print(b.hall())
            elif cmd == "watch":
                end = time.time() + float(rest[0] if rest else 10)
                last = None
                while time.time() < end:
                    st = b.hall()
                    if st != last:
                        print(time.strftime("%H:%M:%S"), st)
                        last = st
                    time.sleep(0.3)
            elif cmd == "pos":
                print(b.position())
            elif cmd == "zero":
                b.send(f"G92 {b.letters['pan']}0 {b.letters['tilt']}0")
            elif cmd == "on":
                b.send("M17")
            elif cmd == "off":
                b.send("M84")
            elif cmd == "stop":
                b.stop()
            elif cmd == "g":
                b.send(" ".join(rest), 30.0)
            elif cmd == "ports":
                for p, d in list_ports():
                    print(f"  {p:30} {d}")
            else:
                print("unknown command; type help")
        except (ValueError, IndexError, LinkError) as e:
            print("!!", e)
    b.disconnect()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0; SIM = simulator")
    ap.add_argument("--cli", action="store_true", help="text console instead of a window")
    ap.add_argument("--pan-letter", default="X")
    ap.add_argument("--tilt-letter", default="Y")
    ap.add_argument("--max-move", type=float, default=45.0, help="largest single move allowed")
    ap.add_argument("--max-speed", type=float, default=180.0,
                    help="fastest jog speed in °/s, used by 'max' in the speed box (firmware caps at its M203)")
    ap.add_argument("--idle-off", type=float, default=5.0,
                    help="seconds without a move before the motors switch off (0 = keep them on)")
    ap.add_argument("--verbose", action="store_true", help="CLI: show every G-code line sent/received")
    args = ap.parse_args()
    if args.cli:
        run_cli(args)
        return
    try:
        import tkinter  # noqa: F401
    except ImportError:
        print("tkinter is not available; starting the text console (--cli).")
        run_cli(args)
        return
    run_gui(args)


if __name__ == "__main__":
    main()
