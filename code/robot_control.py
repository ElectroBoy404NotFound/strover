#!/usr/bin/env python3
"""
Touch-screen UART controller for Raspberry Pi 4 (Tkinter + pyserial).

- 4 buttons: Forward (w), Backward (s), Left (a), Right (d)
- Press  -> sends exactly ONE command character (no repeat while held)
- Release -> sends 'h' (halt)
- Everything received on the UART is shown in the RX log.

Install dependency:  sudo apt install python3-serial   (or: pip install pyserial)
Run:                 python3 robot_control.py
"""

import queue
import threading
import time
import tkinter as tk

import serial

# ----------------------------- Settings -----------------------------
PORT = "/dev/ttyS0"
BAUDRATE = 9600          # change to match your device
FULLSCREEN = True          # set False to run in a normal window
HIDE_CURSOR = True         # hide mouse pointer on the touch screen
MAX_LOG_LINES = 1000       # RX log is trimmed to this many lines

STOP_CHAR = "h"
COMMANDS = {               # button name -> character sent on press
    "FORWARD": "w",
    "BACKWARD": "s",
    "LEFT": "a",
    "RIGHT": "d",
}

# Colours
BG = "#1e1e1e"
BTN = "#2d6cdf"
BTN_ACTIVE = "#e8a317"
BTN_FG = "white"


class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.ser = None
        self.ser_lock = threading.Lock()
        self.rx_queue: "queue.Queue[str]" = queue.Queue()
        self.running = True
        self.active = None            # name of the button currently held
        self.buttons = {}

        root.title("UART Controller")
        root.configure(bg=BG)
        if FULLSCREEN:
            root.attributes("-fullscreen", True)
        else:
            root.geometry("800x480")
        if HIDE_CURSOR:
            root.configure(cursor="none")

        self._build_ui()
        self._open_serial()

        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self._poll_rx)

    # ------------------------------ UI ------------------------------
    def _build_ui(self):
        self.root.columnconfigure(0, weight=3)
        self.root.columnconfigure(1, weight=2)
        self.root.rowconfigure(0, weight=1)

        # ---- Left: D-pad ----
        pad = tk.Frame(self.root, bg=BG)
        pad.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)
        for i in range(3):
            pad.columnconfigure(i, weight=1, uniform="c")
            pad.rowconfigure(i, weight=1, uniform="r")

        layout = {
            "FORWARD": (0, 1),
            "LEFT": (1, 0),
            "RIGHT": (1, 2),
            "BACKWARD": (2, 1),
        }
        for name, (r, c) in layout.items():
            lbl = tk.Label(
                pad,
                text=f"{name}\n({COMMANDS[name]})",
                font=("DejaVu Sans", 16, "bold"),
                bg=BTN,
                fg=BTN_FG,
                relief="raised",
                bd=4,
            )
            lbl.grid(row=r, column=c, sticky="nsew", padx=5, pady=5)
            # Press / release bindings (touch is delivered as mouse button 1)
            lbl.bind("<ButtonPress-1>", lambda e, n=name: self._on_press(n))
            lbl.bind("<ButtonRelease-1>", lambda e, n=name: self._on_release(n))
            self.buttons[name] = lbl

        # ---- Right: RX log ----
        right = tk.Frame(self.root, bg=BG)
        right.grid(row=0, column=1, sticky="nsew", padx=(0, 8), pady=8)
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        tk.Label(right, text="UART RX log", bg=BG, fg="white",
                 font=("DejaVu Sans", 12, "bold"), anchor="w"
                 ).grid(row=0, column=0, columnspan=2, sticky="ew")

        self.log = tk.Text(
            right, bg="black", fg="#33ff33", font=("DejaVu Sans Mono", 11),
            state="disabled", wrap="char", width=20,
        )
        self.log.grid(row=1, column=0, sticky="nsew")
        sb = tk.Scrollbar(right, command=self.log.yview, width=22)
        sb.grid(row=1, column=1, sticky="ns")
        self.log.configure(yscrollcommand=sb.set)

        self.status = tk.Label(right, text="Last TX: -", bg=BG, fg="#cccccc",
                               font=("DejaVu Sans", 11), anchor="w")
        self.status.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(4, 0))

        bar = tk.Frame(right, bg=BG)
        bar.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        bar.columnconfigure(0, weight=1)
        bar.columnconfigure(1, weight=1)
        tk.Button(bar, text="Clear log", font=("DejaVu Sans", 12),
                  height=2, command=self._clear_log
                  ).grid(row=0, column=0, sticky="ew", padx=(0, 3))
        tk.Button(bar, text="Exit", font=("DejaVu Sans", 12),
                  height=2, command=self.close
                  ).grid(row=0, column=1, sticky="ew", padx=(3, 0))

    # --------------------------- Serial I/O ---------------------------
    def _open_serial(self):
        try:
            self.ser = serial.Serial(PORT, BAUDRATE, timeout=0.1, write_timeout=0.5)
            self._append_log(f"[Opened {PORT} @ {BAUDRATE}]\n")
            self.reader = threading.Thread(target=self._reader_loop, daemon=True)
            self.reader.start()
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self._append_log(f"[Could not open {PORT}: {e}]\n")

    def _reader_loop(self):
        while self.running:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
                if data:
                    self.rx_queue.put(data.decode("utf-8", errors="replace"))
            except (serial.SerialException, OSError) as e:
                self.rx_queue.put(f"\n[Serial read error: {e}]\n")
                time.sleep(1)

    def send(self, ch: str):
        """Send exactly one character."""
        if self.ser is None:
            self.status.config(text=f"Last TX: {ch}  (serial not open)")
            return
        try:
            with self.ser_lock:
                self.ser.write(ch.encode("ascii"))
                self.ser.flush()
            self.status.config(text=f"Last TX: {ch}")
        except (serial.SerialException, OSError) as e:
            self._append_log(f"\n[Serial write error: {e}]\n")

    # ------------------------- Button handlers ------------------------
    def _on_press(self, name: str):
        # Single-touch screen: ignore a second button while one is held.
        if self.active is not None:
            return
        self.active = name
        self.buttons[name].config(bg=BTN_ACTIVE, relief="sunken")
        self.send(COMMANDS[name])          # exactly one character

    def _on_release(self, name: str):
        if self.active != name:
            return
        self.active = None
        self.buttons[name].config(bg=BTN, relief="raised")
        self.send(STOP_CHAR)

    # ----------------------------- RX log -----------------------------
    def _poll_rx(self):
        chunks = []
        try:
            while True:
                chunks.append(self.rx_queue.get_nowait())
        except queue.Empty:
            pass
        if chunks:
            self._append_log("".join(chunks))
        if self.running:
            self.root.after(50, self._poll_rx)

    def _append_log(self, text: str):
        self.log.config(state="normal")
        self.log.insert("end", text)
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > MAX_LOG_LINES:
            self.log.delete("1.0", f"{lines - MAX_LOG_LINES + 1}.0")
        self.log.see("end")
        self.log.config(state="disabled")

    def _clear_log(self):
        self.log.config(state="normal")
        self.log.delete("1.0", "end")
        self.log.config(state="disabled")

    # ----------------------------- Cleanup ----------------------------
    def close(self):
        if self.active is not None:        # make sure the robot stops
            self.send(STOP_CHAR)
            self.active = None
        self.running = False
        time.sleep(0.15)                   # let reader thread exit
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
