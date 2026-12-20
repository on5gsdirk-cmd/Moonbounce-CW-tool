# -*- coding: utf-8 -*-
"""
CW-skimmer venster voor Doppler847: waterval + decoders voor zwakke EME-CW.
Audio van de FT-847 via de geluidskaart (dezelfde ingang als voor WSJT-X).
"""

import queue
import tkinter as tk
from tkinter import ttk, messagebox

import numpy as np

import cwengine
from cwengine import Engine, FS

F_LO, F_HI = 200, 1800
WF_H = 320


# ----------------------------------------------------------------- audio ----
class Resampler:
    """Willekeurige samplerate -> 8000 Hz (laagdoorlaat + lineaire interpolatie)."""

    def __init__(self, rate):
        self.rate = float(rate)
        self.ratio = self.rate / FS
        if self.ratio == 1:
            self.taps = None
        else:
            n = 127
            fc = 3500.0 / self.rate
            k = np.arange(n) - (n - 1) / 2
            h = np.sinc(2 * fc * k) * np.hamming(n)
            self.taps = (h / h.sum()).astype(np.float32)
        self.tail = np.zeros(0, dtype=np.float32)
        self.pos = 0.0

    def __call__(self, x):
        if self.taps is None:
            return x
        n = len(self.taps)
        buf = np.concatenate([self.tail, x])
        if len(buf) < n:
            self.tail = buf
            return np.zeros(0, dtype=np.float32)
        y = np.convolve(buf, self.taps, mode="valid")    # len(buf)-n+1
        self.tail = buf[len(buf) - n + 1:]
        idx = np.arange(self.pos, len(y) - 1, self.ratio)
        self.pos = (idx[-1] + self.ratio) - len(y) if len(idx) else self.pos - len(y)
        i0 = idx.astype(int)
        fr = idx - i0
        return (y[i0] * (1 - fr) + y[i0 + 1] * fr).astype(np.float32)


class Audio:
    def __init__(self):
        import sounddevice as sd
        self.sd = sd
        self.q = queue.Queue(maxsize=200)
        self.stream = None
        self.res = None

    def inputs(self):
        out = []
        for i, d in enumerate(self.sd.query_devices()):
            if d["max_input_channels"] > 0:
                api = self.sd.query_hostapis(d["hostapi"])["name"]
                out.append((i, f"{d['name']}  [{api}]"))
        return out

    def start(self, dev):
        self.stop()
        last = None
        for rate in (8000, 48000, 16000, 44100, None):
            try:
                if rate is None:
                    rate = int(self.sd.query_devices(dev)["default_samplerate"])
                self.res = Resampler(rate)
                self.stream = self.sd.InputStream(
                    device=dev, channels=1, samplerate=rate, dtype="float32",
                    blocksize=int(rate * 0.05), callback=self._cb)
                self.stream.start()
                return rate
            except Exception as e:
                last = e
                self.stream = None
        raise RuntimeError(f"Geluidskaart openen mislukt: {last}")

    def _cb(self, indata, frames, t, status):
        try:
            self.q.put_nowait(indata[:, 0].copy())
        except queue.Full:
            pass

    def read(self):
        chunks = []
        while True:
            try:
                chunks.append(self.q.get_nowait())
            except queue.Empty:
                break
        if not chunks:
            return np.zeros(0, dtype=np.float32)
        return self.res(np.concatenate(chunks))

    def stop(self):
        if self.stream:
            try:
                self.stream.stop()
                self.stream.close()
            except Exception:
                pass
        self.stream = None


# --------------------------------------------------------------- kleuren ----
def _palette():
    pts = [(0.0, (8, 10, 30)), (0.35, (20, 40, 140)), (0.6, (0, 170, 200)),
           (0.8, (250, 220, 60)), (1.0, (255, 255, 255))]
    lut = np.zeros((256, 3), np.uint8)
    for i in range(256):
        v = i / 255
        for (a, ca), (b, cb) in zip(pts, pts[1:]):
            if a <= v <= b:
                t = (v - a) / (b - a)
                lut[i] = [int(ca[j] + t * (cb[j] - ca[j])) for j in range(3)]
                break
    return lut


# ----------------------------------------------------------------- venster --
class SkimmerWindow:
    def __init__(self, root, cfg, save_cfg, is_tx, on_space=None, audio_factory=None):
        self.root, self.cfg, self.save_cfg, self.is_tx = root, cfg, save_cfg, is_tx
        self.audio_factory = audio_factory or Audio
        self.audio = None
        self.running = False
        self.was_tx = False
        self.engine = Engine(F_LO, F_HI, wpm=cfg.get("cw_wpm", 12))
        self.engine.set_auto_speed(cfg.get("cw_auto_speed", True))
        self.engine.auto = cfg.get("cw_auto_detect", True)
        self.engine.squelch_db = cfg.get("cw_squelch_db", 5.0)
        self.freqs = self.engine.band_freqs()
        self.W = len(self.freqs)
        self.img = np.zeros((WF_H, self.W, 3), np.uint8)
        self.lut = _palette()
        self.acc, self.nacc = None, 0

        w = self.w = tk.Toplevel(root)
        w.title("CW-skimmer  -  Doppler847")
        w.configure(bg="#14181f")
        w.resizable(False, False)
        try:
            w.iconbitmap(root.iconbitmap_path)
        except Exception:
            pass

        bar = ttk.Frame(w, padding=6)
        bar.pack(fill="x")
        ttk.Label(bar, text="Geluidskaart").pack(side="left")
        self.v_dev = tk.StringVar()
        self.cb_dev = ttk.Combobox(bar, textvariable=self.v_dev, width=42, state="readonly")
        self.cb_dev.pack(side="left", padx=4)
        self.b_run = ttk.Button(bar, text="Start", command=self.toggle, takefocus=0)
        self.b_run.pack(side="left", padx=4)
        ttk.Label(bar, text="  wpm").pack(side="left")
        self.v_wpm = tk.StringVar(value=str(int(self.engine.wpm)))
        sp = ttk.Spinbox(bar, from_=5, to=25, width=4, textvariable=self.v_wpm,
                         command=self.apply)
        sp.pack(side="left", padx=2)
        sp.bind("<Return>", lambda e: self.apply())
        self.v_auto = tk.BooleanVar(value=self.engine.auto_speed)
        ttk.Checkbutton(bar, text="Auto-snelheid", variable=self.v_auto,
                        command=self.apply, takefocus=0).pack(side="left", padx=6)
        self.v_det = tk.BooleanVar(value=self.engine.auto)
        ttk.Checkbutton(bar, text="Signalen zoeken", variable=self.v_det,
                        command=self.apply, takefocus=0).pack(side="left", padx=6)

        bar2 = ttk.Frame(w, padding=(6, 0, 6, 4))
        bar2.pack(fill="x")
        ttk.Label(bar2, text="Squelch (dB)").pack(side="left")
        self.v_sq = tk.DoubleVar(value=self.engine.squelch_db)
        ttk.Scale(bar2, from_=2, to=12, variable=self.v_sq, length=110,
                  command=lambda e: self.apply()).pack(side="left", padx=4)
        ttk.Label(bar2, text="  Contrast").pack(side="left")
        self.v_con = tk.DoubleVar(value=cfg.get("cw_contrast", 15.0))
        ttk.Scale(bar2, from_=4, to=30, variable=self.v_con, length=110).pack(side="left", padx=4)
        ttk.Label(bar2, text="  Integratie").pack(side="left")
        self.v_int = tk.StringVar(value=str(cfg.get("cw_integr", 2)))
        ttk.Combobox(bar2, textvariable=self.v_int, values=["1", "2", "4", "8"],
                     width=3, state="readonly").pack(side="left", padx=4)
        ttk.Button(bar2, text="Tekst wissen", command=self.clear, takefocus=0).pack(side="right")
        ttk.Label(bar2, text="Klik = decoder hier   Rechtsklik = decoder weg",
                  style="Dim.TLabel").pack(side="right", padx=10)

        self.cv = tk.Canvas(w, width=self.W, height=WF_H + 22, bg="#08091e",
                            highlightthickness=0)
        self.cv.pack(padx=6)
        self._scale()
        hdr = f"P6 {self.W} {WF_H} 255\n".encode()
        self.hdr = hdr
        self.photo = tk.PhotoImage(data=hdr + self.img.tobytes(), format="PPM")
        self.cv.create_image(0, 22, image=self.photo, anchor="nw")
        self.cv.bind("<Button-1>", self.on_click)
        self.cv.bind("<Button-3>", self.on_rclick)

        self.txt = tk.Text(w, height=8, width=96, bg="#0e1117", fg="#e8ecf2",
                           font=("Consolas", 11), relief="flat", takefocus=0)
        self.txt.pack(padx=6, pady=6, fill="x")
        self.txt.tag_configure("dim", foreground="#6b7487")
        self.txt.tag_configure("hot", foreground="#ffd166")
        self.l_stat = ttk.Label(w, text="Gestopt", style="Dim.TLabel")
        self.l_stat.pack(anchor="w", padx=8, pady=(0, 6))

        w.protocol("WM_DELETE_WINDOW", self.close)
        if on_space:                       # spatiebalk = TX, ook in dit venster
            def bind_all_children(x):
                for c in x.winfo_children():
                    c.bind("<space>", on_space)
                    bind_all_children(c)
            bind_all_children(w)
            w.bind("<space>", on_space)
        self.fill_devices()
        self.tick()

    # ------------------------------------------------------------------
    def fill_devices(self):
        try:
            self.audio = self.audio_factory()
            self.devs = self.audio.inputs()
        except Exception as e:
            self.devs = []
            self.l_stat.config(text=f"Geen audio: {e}")
            return
        names = [n for _, n in self.devs]
        self.cb_dev["values"] = names
        want = self.cfg.get("cw_device", "")
        self.v_dev.set(want if want in names else (names[0] if names else ""))

    def toggle(self):
        if self.running:
            self.audio.stop()
            self.running = False
            self.b_run.config(text="Start")
            self.l_stat.config(text="Gestopt")
            return
        names = [n for _, n in self.devs]
        if self.v_dev.get() not in names:
            messagebox.showerror("CW-skimmer", "Kies eerst een geluidskaart.", parent=self.w)
            return
        dev = self.devs[names.index(self.v_dev.get())][0]
        try:
            rate = self.audio.start(dev)
        except Exception as e:
            messagebox.showerror("CW-skimmer", str(e), parent=self.w)
            return
        self.cfg["cw_device"] = self.v_dev.get()
        self.save_cfg(self.cfg)
        self.running = True
        self.b_run.config(text="Stop")
        self.l_stat.config(text=f"Ontvangt ({rate} Hz -> 8000 Hz)")

    def apply(self):
        try:
            wpm = int(float(self.v_wpm.get()))
        except ValueError:
            return
        wpm = min(max(wpm, 5), 25)
        self.engine.set_wpm(wpm)
        self.engine.set_auto_speed(bool(self.v_auto.get()))
        self.engine.auto = bool(self.v_det.get())
        self.engine.squelch_db = float(self.v_sq.get())
        self.cfg.update(cw_wpm=wpm, cw_auto_speed=self.engine.auto_speed,
                        cw_auto_detect=self.engine.auto,
                        cw_squelch_db=round(self.engine.squelch_db, 1))

    def clear(self):
        for c in self.engine.channels:
            c.text = ""

    def x_to_f(self, x):
        return F_LO + (F_HI - F_LO) * x / (self.W - 1)

    def f_to_x(self, f):
        return (f - F_LO) / (F_HI - F_LO) * (self.W - 1)

    def on_click(self, e):
        self.engine.add_channel(self.x_to_f(e.x))

    def on_rclick(self, e):
        f = self.x_to_f(e.x)
        if self.engine.channels:
            c = min(self.engine.channels, key=lambda c: abs(c.freq - f))
            if abs(c.freq - f) < 30:
                self.engine.remove_channel(c)

    def _scale(self):
        self.cv.delete("scale")
        for f in range(200, 1801, 100):
            x = self.f_to_x(f)
            self.cv.create_line(x, 14, x, 22, fill="#6b7487", tags="scale")
            if f % 200 == 0 and F_LO < f < F_HI:
                self.cv.create_text(x, 7, text=str(f), fill="#8a94a6",
                                    font=("Segoe UI", 8), tags="scale")

    # ------------------------------------------------------------------
    def tick(self):
        try:
            self._tick()
        except Exception as e:
            self.l_stat.config(text=f"Fout: {e}")
        if self.w.winfo_exists():
            self.w.after(100, self.tick)

    def _tick(self):
        if self.running:
            x = self.audio.read()
            tx = bool(self.is_tx())
            if tx:
                self.was_tx = True                         # eigen TX: niet decoderen
            else:
                if self.was_tx:
                    self.engine.pause_reset()
                    self.was_tx = False
                if len(x):
                    self.engine.feed(x)
            if tx:
                self.l_stat.config(text="TX - decoder wacht")
            elif self.l_stat.cget("text").startswith("TX"):
                self.l_stat.config(text="Ontvangt")
        lines = self.engine.take_lines()
        if lines:
            self._waterfall(lines)
        self._markers()
        self._text()

    def _waterfall(self, lines):
        n = max(1, int(self.v_int.get() or 1))
        rows = []
        for ln in lines:
            p = 10 ** (ln / 10)
            self.acc = p if self.acc is None else self.acc + p
            self.nacc += 1
            if self.nacc >= n:
                rows.append(10 * np.log10(self.acc / self.nacc))
                self.acc, self.nacc = None, 0
        if not rows:
            return
        con = float(self.v_con.get())
        for r in rows:
            v = np.clip((r + 1.5) / con, 0, 1)
            # integratie verlaagt de ruisspreiding: gevoeliger kleuren
            row = self.lut[(v * 255).astype(np.uint8)]
            self.img[1:] = self.img[:-1]
            self.img[0] = row
        self.photo.configure(data=self.hdr + self.img.tobytes(), format="PPM")

    def _markers(self):
        self.cv.delete("mark")
        for c in self.engine.channels:
            x = self.f_to_x(c.freq)
            good = c.snr_db >= self.engine.squelch_db
            col = "#ffd166" if good else "#6b7487"
            self.cv.create_polygon(x - 5, 14, x + 5, 14, x, 22, fill=col, outline="",
                                   tags="mark")
            if c.pinned:
                self.cv.create_line(x, 22, x, 30, fill=col, width=2, tags="mark")

    def _text(self):
        self.txt.config(state="normal")
        self.txt.delete("1.0", "end")
        chans = sorted(self.engine.channels, key=lambda c: c.freq)
        if not chans:
            self.txt.insert("end", "Nog geen signalen. Klik in de waterval om op een spoor te decoderen.",
                            "dim")
        for c in chans:
            good = c.snr_db >= self.engine.squelch_db
            pin = "*" if c.pinned else " "
            head = f"{pin}{c.freq:5.0f} Hz {max(c.snr_db, -9):+5.1f} dB {c.wpm:4.1f} wpm | "
            self.txt.insert("end", head, "hot" if good else "dim")
            self.txt.insert("end", c.text.strip()[-70:] + "\n")
        self.txt.config(state="disabled")

    def close(self):
        if self.audio:
            self.audio.stop()
        self.cfg["cw_contrast"] = round(float(self.v_con.get()), 1)
        self.cfg["cw_integr"] = int(self.v_int.get() or 2)
        self.save_cfg(self.cfg)
        self.w.destroy()
