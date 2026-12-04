"""
Kontrol Robot Arm 4 DOF (ESP32) - Keyboard + Forward Kinematics + Inverse Kinematics
Pin ESP32: Base=13, Main Arm=12, Forearm=14, Gripper=21

Install : pip install pyserial
Jalankan: python robot_arm_control.py
Kalau ESP32 belum terhubung, aplikasi tetap jalan dalam mode SIMULASI.

Keyboard:  Q/A = Base   W/S = Main Arm   E/D = Forearm   R/F = Gripper

KONVENSI SUDUT SERVO (sesuaikan dengan kondisi robot Anda):
  Base     : 90 = lurus ke depan (sumbu X). >90 = berputar ke kiri (Y+)
  Main Arm : 0 = horizontal ke depan, 90 = tegak lurus ke atas
  Forearm  : 90 = lurus sejajar main arm, <90 = ditekuk ke bawah, >90 = ke atas
"""
import math
import sys
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

NAMES = ["Base (GPIO13)", "Main Arm (GPIO25)", "Forearm (GPIO14)", "Gripper (GPIO27)"]
KEYHINT = ["Q / A", "W / S", "E / D", "R / F"]
KEYS = {"q": (0, +1), "a": (0, -1), "w": (1, +1), "s": (1, -1),
        "e": (2, +1), "d": (2, -1), "r": (3, +1), "f": (3, -1)}
LIMITS = [(0, 180), (0, 180), (0, 180), (0, 180)]   # batas aman tiap servo
HOME = [90, 90, 90, 90]
DEBOUNCE_MS = 0 if sys.platform.startswith("win") else 15   # Windows tidak perlu debounce
DEFAULT_L = [6.0, 10.0, 10.0, 6.0]  # L1 tinggi base, L2 main arm, L3 forearm, L4 gripper (cm)


# ----------------------------------------------------------------- KINEMATIKA
def forward_kinematics(angles, L):
    """Sudut servo -> posisi ujung gripper (x, y, z) + titik-titik sendi (bidang r-z)."""
    base, sh, el, _ = angles
    L1, L2, L3, L4 = L
    th = math.radians(sh)
    al = math.radians(el - 90)
    l3 = L3 + L4
    p1 = (0.0, L1)
    p2 = (L2 * math.cos(th), L1 + L2 * math.sin(th))
    p3 = (p2[0] + L3 * math.cos(th + al), p2[1] + L3 * math.sin(th + al))
    p4 = (p2[0] + l3 * math.cos(th + al), p2[1] + l3 * math.sin(th + al))
    r, z = p4
    b = math.radians(base - 90)
    return (r * math.cos(b), r * math.sin(b), z), [(0.0, 0.0), p1, p2, p3, p4]


def inverse_kinematics(x, y, z, L, elbow_up=True):
    """Posisi (x, y, z) cm -> sudut servo (base, main arm, forearm)."""
    L1, L2, L3, L4 = L
    l3 = L3 + L4
    base = 90 + math.degrees(math.atan2(y, x))
    r = math.hypot(x, y)
    dz = z - L1
    c = (r * r + dz * dz - L2 ** 2 - l3 ** 2) / (2 * L2 * l3)
    if abs(c) > 1 + 1e-9:
        raise ValueError("Target di luar jangkauan lengan")
    c = max(-1.0, min(1.0, c))
    al = math.acos(c)
    if elbow_up:
        al = -al
    th = math.atan2(dz, r) - math.atan2(l3 * math.sin(al), L2 + l3 * math.cos(al))
    res = (base, math.degrees(th), 90 + math.degrees(al))
    for i, v in enumerate(res):
        lo, hi = LIMITS[i]
        if not (lo - 1e-6 <= v <= hi + 1e-6):
            raise ValueError(f"{NAMES[i]} butuh {v:.1f}° (di luar batas {lo}-{hi}°)")
    return res


# ------------------------------------------------------------------------ APP
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Robot Arm 4 DOF - ESP32")
        self.geometry("1100x700")
        self.target = [float(v) for v in HOME]
        self.current = [float(v) for v in HOME]
        self.feedback = [None] * 4
        self.last_sent = None
        self.last_drawn = None
        self.ser = None
        self.ready_at = 0
        self.rx = ""
        self.last_send_time = 0.0
        self.esp_ready = False
        self.sent_times = {}
        self.latency = None
        self.pressed = set()
        self.tapped = set()
        self.last_tick_t = time.perf_counter()
        self.last_ui_t = 0.0
        self.release_jobs = {}
        self._updating = False
        self.speed = tk.DoubleVar(value=4.0)
        self.elbow_mode = tk.StringVar(value="Siku Atas")
        self.build_ui()
        self.bind_all("<KeyPress>", self.on_press)
        self.bind_all("<KeyRelease>", self.on_release)
        self.bind_all("<Button-1>", self.on_click)
        self.refresh_ports()
        self.tick()

    # ------------------------------------------------------------------ UI
    def build_ui(self):
        # Tema pink agar panel kontrol lebih mudah dibedakan dan nyaman dilihat.
        self.colors = {
            "bg": "#16181d",
            "panel": "#22252d",
            "pink": "#ff4f9a",
            "pink_dark": "#ff77b7",
            "pink_light": "#743052",
            "ink": "#f4f1f5",
            "canvas": "#101216",
        }
        self.configure(bg=self.colors["bg"])
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TFrame", background=self.colors["bg"])
        style.configure("TLabelframe", background=self.colors["panel"], foreground=self.colors["ink"])
        style.configure("TLabelframe.Label", background=self.colors["panel"], foreground=self.colors["pink_dark"],
                        font=("Segoe UI", 10, "bold"))
        style.configure("TLabel", background=self.colors["bg"], foreground=self.colors["ink"])
        style.configure("TButton", background=self.colors["pink_light"], foreground=self.colors["ink"], padding=5)
        style.map("TButton", background=[("active", self.colors["pink"]), ("pressed", self.colors["pink_dark"])],
                  foreground=[("active", "white"), ("pressed", "white")])
        style.configure("TEntry", fieldbackground="#30343d", foreground=self.colors["ink"])
        style.configure("TCombobox", fieldbackground="#30343d", foreground=self.colors["ink"])

        top = ttk.Frame(self, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=14, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.btn_conn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.btn_conn.pack(side="left", padx=6)
        self.lbl_conn = ttk.Label(top, text="● SIMULASI (belum terhubung)", foreground="orange")
        self.lbl_conn.pack(side="left", padx=10)
        self.lbl_lat = ttk.Label(top, text="Latensi ACK: -")
        self.lbl_lat.pack(side="left", padx=10)

        main = ttk.Frame(self, padding=6)
        main.pack(fill="both", expand=True)
        left = ttk.Frame(main)
        left.pack(side="left", fill="y")
        right = ttk.Frame(main)
        right.pack(side="left", fill="both", expand=True, padx=10)

        # --- Panel joint + FK
        fk = ttk.LabelFrame(left, text="invers kinematik", padding=8)
        fk.pack(fill="x")
        self.scales, self.entries, self.status = [], [], []
        for i in range(4):
            row = ttk.Frame(fk)
            row.pack(fill="x", pady=3)
            ttk.Label(row, text=f"{NAMES[i]}\nKey: {KEYHINT[i]}", width=20).grid(row=0, column=0, rowspan=2)
            lo, hi = LIMITS[i]
            sc = tk.Scale(row, from_=lo, to=hi, orient="horizontal", length=230, resolution=1,
                          command=lambda v, i=i: self.on_slider(i, v), bg=self.colors["panel"],
                          fg=self.colors["ink"], troughcolor=self.colors["pink_light"],
                          activebackground=self.colors["pink"], highlightthickness=0)
            sc.set(HOME[i])
            sc.grid(row=0, column=1, columnspan=2)
            e = ttk.Entry(row, width=6)
            e.insert(0, str(HOME[i]))
            e.bind("<Return>", lambda ev: self.send_fk())
            e.grid(row=1, column=1, sticky="w", padx=4)
            st = ttk.Label(row, text="-", width=22)
            st.grid(row=1, column=2, sticky="w")
            self.scales.append(sc)
            self.entries.append(e)
            self.status.append(st)
        btns = ttk.Frame(fk)
        btns.pack(fill="x", pady=4)
        ttk.Button(btns, text="Kirim Target Derajat (FK)", command=self.send_fk).pack(side="left")
        ttk.Button(btns, text="Home", command=self.go_home).pack(side="left", padx=4)
        ttk.Button(btns, text="Stop", command=self.stop).pack(side="left")

        # --- Panel IK
        ik = ttk.LabelFrame(left, text="foreard kinematis", padding=8)
        ik.pack(fill="x", pady=8)
        self.ik_entries = {}
        for c, (lbl, val) in enumerate([("X", "18"), ("Y", "5"), ("Z", "12")]):
            ttk.Label(ik, text=lbl).grid(row=0, column=c * 2)
            e = ttk.Entry(ik, width=6)
            e.insert(0, val)
            e.grid(row=0, column=c * 2 + 1, padx=3)
            self.ik_entries[lbl] = e
        ttk.Combobox(ik, textvariable=self.elbow_mode, width=10, state="readonly",
                     values=["Siku Atas", "Siku Bawah"]).grid(row=1, column=0, columnspan=3, pady=4)
        ttk.Button(ik, text="Hitung IK & Gerak", command=self.send_ik).grid(row=1, column=3, columnspan=3)
        self.lbl_ik = ttk.Label(ik, text="", foreground="gray")
        self.lbl_ik.grid(row=2, column=0, columnspan=6, sticky="w")

        # --- Panjang link + kecepatan
        cfg = ttk.LabelFrame(left, text="Pengaturan", padding=8)
        cfg.pack(fill="x")
        self.L_entries = []
        for i, (n, v) in enumerate(zip(["L1 base", "L2 main", "L3 fore", "L4 grip"], DEFAULT_L)):
            ttk.Label(cfg, text=n).grid(row=0, column=i)
            e = ttk.Entry(cfg, width=6)
            e.insert(0, str(v))
            e.grid(row=1, column=i, padx=2)
            self.L_entries.append(e)
        ttk.Label(cfg, text="Kecepatan (°/tick)").grid(row=2, column=0, columnspan=2, sticky="w", pady=(6, 0))
        tk.Scale(cfg, from_=1, to=10, resolution=0.5, orient="horizontal", variable=self.speed,
                 length=160, bg=self.colors["panel"], fg=self.colors["ink"],
                 troughcolor=self.colors["pink_light"], activebackground=self.colors["pink"],
                 highlightthickness=0).grid(row=2, column=2, columnspan=2, pady=(6, 0))

        # --- Kanvas
        self.side = tk.Canvas(right, width=440, height=300, bg=self.colors["canvas"],
                              highlightthickness=1, highlightbackground=self.colors["pink_light"])
        self.side.pack()
        self.top = tk.Canvas(right, width=440, height=200, bg=self.colors["canvas"],
                             highlightthickness=1, highlightbackground=self.colors["pink_light"])
        self.top.pack(pady=6)
        self.lbl_pos = ttk.Label(right, text="", font=("Consolas", 11))
        self.lbl_pos.pack(anchor="w")
        self.lbl_cmd = ttk.Label(right, text="", font=("Consolas", 10))
        self.lbl_cmd.pack(anchor="w")
        self.log = tk.Text(right, height=5, state="disabled", bg="#1d2026", fg=self.colors["ink"],
                           insertbackground=self.colors["pink_dark"])
        self.log.pack(fill="x", pady=4)

    # --------------------------------------------------------------- helpers
    def get_L(self):
        out = []
        for e, d in zip(self.L_entries, DEFAULT_L):
            try:
                out.append(float(e.get()))
            except ValueError:
                out.append(d)
        return out

    def write_log(self, msg):
        self.log.config(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.log.see("end")
        self.log.config(state="disabled")

    def set_entries(self, vals):
        for e, v in zip(self.entries, vals):
            e.delete(0, "end")
            e.insert(0, f"{v:.0f}")

    def clamp(self, i, v):
        lo, hi = LIMITS[i]
        return max(lo, min(hi, v))

    # ----------------------------------------------------------------- serial
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()] if serial else []
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])
        if not serial:
            self.write_log("pyserial belum terpasang: pip install pyserial (mode simulasi)")

    def toggle_connect(self):
        if self.ser:
            self.ser.close()
            self.ser = None
            self.feedback = [None] * 4
            self.btn_conn.config(text="Connect")
            self.lbl_conn.config(text="● SIMULASI (belum terhubung)", foreground="orange")
            return
        if not serial or not self.port_var.get():
            self.write_log("Pilih port dulu / pyserial belum terpasang")
            return
        try:
            ser = serial.Serial()
            ser.port = self.port_var.get()
            ser.baudrate = 115200
            ser.timeout = 0
            ser.dtr = False      # cegah ESP32 ikut ter-reset saat port dibuka
            ser.rts = False
            ser.open()
            self.ser = ser
        except Exception as ex:
            self.write_log(f"Gagal connect: {ex}")
            return
        self.ready_at = time.time() + 2.5   # cadangan jika pesan READY tidak datang
        self.esp_ready = False
        self.last_sent = None
        self.rx = ""
        self.btn_conn.config(text="Disconnect")
        self.lbl_conn.config(text=f"● TERHUBUNG {self.port_var.get()}", foreground="green")
        self.write_log("Terhubung, menunggu ESP32 siap...")

    def send(self, cmd):
        if self.ser:
            if not self.esp_ready and time.time() < self.ready_at:
                return
            try:
                self.ser.write(("%d,%d,%d,%d\n" % cmd).encode())
            except Exception as ex:
                self.write_log(f"Serial error: {ex}")
                self.toggle_connect()
                return
        self.last_sent = cmd
        self.last_send_time = time.time()
        if len(self.sent_times) > 100:
            self.sent_times.clear()
        self.sent_times[cmd] = self.last_send_time

    def read_serial(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.rx += self.ser.read(n).decode(errors="ignore")
        except Exception:
            return
        while "\n" in self.rx:               # hanya proses baris yang utuh
            line, self.rx = self.rx.split("\n", 1)
            line = line.strip()
            if line.startswith("ACK,"):
                try:
                    v = [int(x) for x in line[4:].split(",")]
                    if len(v) == 4:
                        self.feedback = v
                        t0 = self.sent_times.pop(tuple(v), None)
                        if t0:
                            self.latency = (time.time() - t0) * 1000
                except ValueError:
                    pass
            elif line.startswith("READY"):
                if self.esp_ready:
                    self.write_log("⚠ ESP32 RESET saat berjalan (" + line + ") -> cek catu daya servo!")
                else:
                    self.write_log("ESP32 siap (" + line + ")")
                self.esp_ready = True
                self.last_sent = None     # kirim ulang pose setelah reset
            elif line:
                self.write_log("ESP32: " + line)

    # ---------------------------------------------------------------- perintah
    def on_slider(self, i, v):
        if self._updating or abs(float(v) - self.target[i]) < 1:
            return
        self.target[i] = float(v)
        self.set_entries(self.target)

    def send_fk(self):
        try:
            vals = [float(e.get()) for e in self.entries]
        except ValueError:
            self.write_log("Input derajat harus angka")
            return
        self.target = [self.clamp(i, v) for i, v in enumerate(vals)]
        self.write_log("FK target: " + ", ".join(f"{v:.0f}°" for v in self.target))
        self.focus_set()   # supaya keyboard Q/A/W/S... aktif lagi

    def send_ik(self):
        try:
            x, y, z = (float(self.ik_entries[k].get()) for k in "XYZ")
            b, s, e = inverse_kinematics(x, y, z, self.get_L(), self.elbow_mode.get() == "Siku Atas")
        except ValueError as ex:
            self.lbl_ik.config(text=f"✘ {ex}", foreground="red")
            return
        self.target[0], self.target[1], self.target[2] = b, s, e
        self.set_entries(self.target)
        self.lbl_ik.config(text=f"✔ Base {b:.1f}°  Main {s:.1f}°  Fore {e:.1f}°", foreground="green")
        self.write_log(f"IK ({x},{y},{z}) -> {b:.1f}, {s:.1f}, {e:.1f}")
        self.focus_set()

    def go_home(self):
        self.target = [float(v) for v in HOME]
        self.set_entries(self.target)

    def stop(self):
        self.target = list(self.current)
        self.set_entries(self.target)

    # ---------------------------------------------------------------- keyboard
    def typing(self):
        try:
            return isinstance(self.focus_get(), (tk.Entry, ttk.Entry, ttk.Combobox))
        except KeyError:      # bug Tkinter saat popdown Combobox terbuka
            return False

    def on_click(self, ev):
        w = ev.widget
        if isinstance(w, tk.Widget) and not isinstance(w, (tk.Entry, ttk.Entry, ttk.Combobox)):
            w.focus_set()

    def on_press(self, ev):
        k = ev.keysym.lower()
        if k in KEYS and not self.typing():
            if k in self.release_jobs:
                self.after_cancel(self.release_jobs.pop(k))
            if k not in self.pressed:
                self.tapped.add(k)     # ketukan singkat tetap menggerakkan 1 langkah
            self.pressed.add(k)

    def on_release(self, ev):
        k = ev.keysym.lower()
        if k in self.pressed and k not in self.release_jobs:
            # debounce: menghindari "release" palsu dari auto-repeat keyboard
            self.release_jobs[k] = self.after(DEBOUNCE_MS, lambda k=k: self.finish_release(k))

    def finish_release(self, k):
        self.pressed.discard(k)
        self.release_jobs.pop(k, None)

    # --------------------------------------------------------------- main loop
    def tick(self):
        try:
            self._tick()
        except Exception as ex:                 # loop tidak boleh mati
            self.write_log(f"Error tick: {ex}")
        finally:
            self.after(10, self.tick)

    def _tick(self):
        self.read_serial()
        now = time.perf_counter()
        dt = min(now - self.last_tick_t, 0.05)
        self.last_tick_t = now
        sp = self.speed.get() * 50 * dt      # derajat per langkah, tidak bergantung jitter timer
        keys = self.pressed | self.tapped
        self.tapped.clear()
        for k in keys:
            j, d = KEYS[k]
            v = self.clamp(j, self.current[j] + d * sp)   # basis dari posisi saat ini (tanpa lompatan)
            self.target[j] = self.current[j] = v
        for j in range(4):
            diff = self.target[j] - self.current[j]
            self.current[j] += max(-2 * sp, min(2 * sp, diff))
        cmd = tuple(int(round(v)) for v in self.current)
        if cmd != self.last_sent and time.time() - self.last_send_time >= 0.02:
            self.send(cmd)   # dibatasi maks ~50 kali/detik
        elif self.ser and list(cmd) != self.feedback and time.time() - self.last_send_time > 0.5:
            self.send(cmd)                      # ACK hilang -> kirim ulang
        self.refresh_ui(cmd)

    def refresh_ui(self, cmd):
        if self.ser and self.latency is not None:
            self.lbl_lat.config(text=f"Latensi ACK: {self.latency:.0f} ms")
        t = time.time()
        if t - self.last_ui_t < 0.04:
            return
        self.last_ui_t = t
        self.lbl_cmd.config(text=f"Kirim [B,M,F,G]: {list(cmd)}   ACK ESP32: {self.feedback}")
        self._updating = True
        for j in range(4):
            if abs(self.scales[j].get() - self.target[j]) > 0.5:
                self.scales[j].set(self.target[j])
        self._updating = False
        if self.pressed:
            self.set_entries(self.target)
        for j in range(4):
            tgt = int(round(self.target[j]))
            if abs(self.target[j] - self.current[j]) > 0.5:
                txt, col = f"bergerak... {cmd[j]}° → {tgt}°", "orange"
            elif self.ser and self.feedback[j] != cmd[j]:
                txt, col = "menunggu ACK ESP32", "orange"
            else:
                txt, col = f"✔ tercapai {cmd[j]}°" + ("" if self.ser else " (sim)"), "green"
            self.status[j].config(text=txt, foreground=col)
        key = (cmd, tuple(self.get_L()))
        if key != self.last_drawn:
            self.last_drawn = key
            self.draw(cmd)

    # ---------------------------------------------------------------- gambar
    def draw(self, cmd):
        L = self.get_L()
        (x, y, z), pts = forward_kinematics(cmd, L)
        self.lbl_pos.config(text=f"FK ujung gripper:  X={x:6.1f}  Y={y:6.1f}  Z={z:6.1f} cm")

        c = self.side
        c.delete("all")
        ox, oy, s = 220, 280, 8
        c.create_line(0, oy, 440, oy, fill="#4b515c")
        px = [(ox + p[0] * s, oy - p[1] * s) for p in pts]
        for a, b, col in [(0, 1, self.colors["pink_dark"]), (1, 2, self.colors["pink"]),
                          (2, 3, "#f06292"), (3, 4, "#ad1457")]:
            c.create_line(*px[a], *px[b], width=7, fill=col, capstyle="round")
        for p in px[1:4]:
            c.create_oval(p[0] - 6, p[1] - 6, p[0] + 6, p[1] + 6, fill=self.colors["ink"])
        r = 4 + cmd[3] / 12
        c.create_oval(px[4][0] - r, px[4][1] - r, px[4][0] + r, px[4][1] + r,
                      outline=self.colors["pink_dark"], width=2)
        c.create_text(8, 8, anchor="nw", text="Tampak samping (bidang r-Z)")

        t = self.top
        t.delete("all")
        cx, cy, s2 = 220, 185, 5
        t.create_line(cx, cy, cx, 0, fill="#4b515c")
        for rr in (10, 20, 30):
            t.create_arc(cx - rr * s2, cy - rr * s2, cx + rr * s2, cy + rr * s2,
                         start=0, extent=180, outline=self.colors["pink_light"], style="arc")
        t.create_line(cx, cy, cx - y * s2, cy - x * s2, width=6,
                      fill=self.colors["pink"], capstyle="round")
        t.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill=self.colors["ink"])
        t.create_text(8, 8, anchor="nw", text="Tampak atas (X ke atas, Y+ ke kiri)")


if __name__ == "__main__":
    App().mainloop()
