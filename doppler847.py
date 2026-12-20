# -*- coding: utf-8 -*-
"""
Doppler847 - EME Doppler TX-correctie voor Yaesu FT-847 en FT-991 (met transverter)
ON5GS

Principe
--------
De FT-847 kent via CAT geen SPLIT; SAT mode werkt niet op één band.
Voor beide rigs gebruikt het programma daarom dezelfde methode:
Daarom schakelt dit programma zelf de MAIN VFO om:

  RX  : VFO staat vast op de skedfrequentie (geen correctie).
  TX  : spatiebalk -> VFO naar de berekende TX-frequentie -> wachten -> PTT aan
        (PTT stuurt de sequencer; de keyer seint zelf op de key-ingang).
  RX  : spatiebalk -> PTT uit -> wachten -> VFO terug naar de RX-frequentie.

TX-correctie (RX blijft vast op f0):
  Echo : f_tx = f0 - 2*D_eigen          (je eigen echo komt terug op f0)
  QSO  : f_tx = f0 - D_eigen - D_dx     (het tegenstation hoort je op f0)
met D = -f * (afstandsverandering) / c   per station (eenrichtings-Doppler).
"""

import json
import math
import os
import sys
import threading
import time
import warnings
from datetime import datetime, timezone

import serial
import serial.tools.list_ports

C = 299_792_458.0
APP_NAME = "Doppler847"

DEFAULTS = {
    "my_locator": "JO21",
    "cat_port": "COM3",
    "rig": "FT-847",              # FT-847 of FT-991
    "cat_baud": 9600,
    "cat_stopbits": 2,
    "ptt_method": "RTS",          # RTS, DTR of CAT
    "ptt_port": "COM1",
    "lo_mhz": 1152.0,             # transverter-LO: 1296 - 144
    "cal_hz": 0,                  # correctie voor LO-afwijking (Hz, op de IF)
    "delay_vfo_ptt_ms": 150,      # VFO omzetten -> PTT aan
    "delay_ptt_vfo_ms": 250,      # PTT uit -> VFO terug naar RX
    "max_tx_s": 180,              # veiligheid: TX automatisch uit
    "set_cw_on_connect": True,
    "sked_mhz": 1296.050,
    "dx_locator": "",
    "mode": "QSO",                # QSO of ECHO
}


# ----------------------------------------------------------------- algemeen --
def resource_path(name):
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, name)


def config_path():
    base = os.environ.get("APPDATA") or os.path.expanduser("~")
    folder = os.path.join(base, APP_NAME)
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, "config.json")


def load_config():
    cfg = dict(DEFAULTS)
    try:
        with open(config_path(), "r", encoding="utf-8") as f:
            cfg.update(json.load(f))
    except Exception:
        pass
    return cfg


def save_config(cfg):
    try:
        with open(config_path(), "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception:
        pass


def locator_to_latlon(loc):
    """Maidenhead (4, 6 of 8 tekens) -> (lat, lon) van het midden van het vak."""
    loc = loc.strip().upper()
    if len(loc) not in (4, 6, 8):
        raise ValueError("locator moet 4, 6 of 8 tekens hebben")
    if not (loc[0:2].isalpha() and "A" <= loc[0] <= "R" and "A" <= loc[1] <= "R"
            and loc[2:4].isdigit()):
        raise ValueError("ongeldige locator")
    lon = (ord(loc[0]) - 65) * 20 - 180 + int(loc[2]) * 2
    lat = (ord(loc[1]) - 65) * 10 - 90 + int(loc[3])
    w_lon, w_lat = 2.0, 1.0
    if len(loc) >= 6:
        a, b = loc[4], loc[5]
        if not ("A" <= a <= "X" and "A" <= b <= "X"):
            raise ValueError("ongeldige subvak-letters")
        lon += (ord(a) - 65) * (2 / 24)
        lat += (ord(b) - 65) * (1 / 24)
        w_lon, w_lat = 2 / 24, 1 / 24
    if len(loc) == 8:
        if not loc[6:8].isdigit():
            raise ValueError("ongeldig uitgebreid vak")
        lon += int(loc[6]) * (2 / 240)
        lat += int(loc[7]) * (1 / 240)
        w_lon, w_lat = 2 / 240, 1 / 240
    return lat + w_lat / 2, lon + w_lon / 2


# ------------------------------------------------------------------ maan ----
class Moon:
    def __init__(self):
        warnings.filterwarnings("ignore", category=RuntimeWarning)
        from skyfield.api import Loader, wgs84
        try:
            from skyfield_data import get_skyfield_data_path
            path = get_skyfield_data_path()
        except Exception:
            path = resource_path("skyfield_data")
        load = Loader(path, verbose=False)
        self.ts = load.timescale(builtin=True)
        eph = load("de421.bsp")
        self.earth, self.moon = eph["earth"], eph["moon"]
        self.wgs84 = wgs84

    def observe(self, lat, lon, when=None):
        """-> (az graden, el graden, afstandsverandering m/s)"""
        t = self.ts.from_datetime(when or datetime.now(timezone.utc))
        site = self.wgs84.latlon(lat, lon, elevation_m=0)
        app = (self.earth + site).at(t).observe(self.moon).apparent()
        el, az, _dist, _r1, _r2, rr = app.frame_latlon_and_rates(site)
        return az.degrees, el.degrees, rr.km_per_s * 1000.0


def one_way_doppler(f_hz, range_rate_ms):
    return -f_hz * range_rate_ms / C


def tx_frequency(f0_hz, d_me, d_dx, mode):
    if mode == "ECHO":
        return f0_hz - 2 * d_me
    return f0_hz - d_me - d_dx


# --------------------------------------------------------------- FT-847 CAT --
class FT847:
    """FT-847 CAT: 5-byte commando's, 8N2. Frequentie in 10 Hz-stappen, BCD."""

    MODE_CW = 0x02

    name = "FT-847"

    def __init__(self, port, baud, stopbits=2):
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N",
                                 stopbits=stopbits, timeout=0.3, write_timeout=1,
                                 rtscts=False, dsrdtr=False)
        self.ser.rts = False
        self.ser.dtr = False
        self.lock = threading.Lock()
        self._send(bytes([0, 0, 0, 0, 0x00]))          # CAT ON

    def _send(self, cmd):
        with self.lock:
            self.ser.write(cmd)
            self.ser.flush()
            time.sleep(0.06)

    @staticmethod
    def freq_bytes(f_hz):
        n = int(round(f_hz / 10.0))
        if not 0 <= n <= 99_999_999:
            raise ValueError("frequentie buiten bereik")
        s = f"{n:08d}"
        return bytes(int(s[i]) << 4 | int(s[i + 1]) for i in range(0, 8, 2))

    def set_freq(self, f_hz):
        self._send(self.freq_bytes(f_hz) + bytes([0x01]))

    def get_freq(self):
        """MAIN VFO uitlezen (opcode 03). -> Hz, of None als er geen antwoord is."""
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(bytes([0, 0, 0, 0, 0x03]))
            self.ser.flush()
            data = self.ser.read(5)
        if len(data) != 5:
            return None
        digits = "".join(f"{b >> 4}{b & 0x0F}" for b in data[:4])
        if not digits.isdigit():
            return None
        return int(digits) * 10

    def set_mode_cw(self):
        self._send(bytes([self.MODE_CW, 0, 0, 0, 0x07]))

    def ptt(self, on):
        self._send(bytes([0, 0, 0, 0, 0x08 if on else 0x88]))

    def close(self):
        try:
            self._send(bytes([0, 0, 0, 0, 0x80]))      # CAT OFF
        finally:
            self.ser.close()


class FT991:
    """FT-991 / FT-991A CAT: ASCII-commando's afgesloten met ';'.
    FA = VFO-A frequentie (9 cijfers, Hz), TX1/TX0 = PTT, MD03 = CW."""

    name = "FT-991"

    def __init__(self, port, baud, stopbits=2):
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N",
                                 stopbits=stopbits, timeout=0.3, write_timeout=1,
                                 rtscts=False, dsrdtr=False)
        self.ser.rts = False
        self.ser.dtr = False
        self.lock = threading.Lock()

    def _send(self, txt):
        with self.lock:
            self.ser.write(txt.encode("ascii"))
            self.ser.flush()
            time.sleep(0.03)

    @staticmethod
    def freq_cmd(f_hz):
        n = int(round(f_hz / 10.0)) * 10
        if not 0 <= n <= 999_999_999:
            raise ValueError("frequentie buiten bereik")
        return f"FA{n:09d};"

    def set_freq(self, f_hz):
        self._send(self.freq_cmd(f_hz))

    def get_freq(self):
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(b"FA;")
            self.ser.flush()
            data = self.ser.read_until(b";", 16)
        try:
            txt = data.decode("ascii").strip()
        except UnicodeDecodeError:
            return None
        if txt.startswith("FA") and txt.endswith(";") and txt[2:-1].isdigit():
            return int(txt[2:-1])
        return None

    def set_mode_cw(self):
        self._send("MD03;")

    def ptt(self, on):
        self._send("TX1;" if on else "TX0;")

    def close(self):
        try:
            self._send("TX0;")
        finally:
            self.ser.close()


RIGS = {"FT-847": FT847, "FT-991": FT991}


class PttLine:
    """PTT via RTS of DTR van een COM-poort (eventueel dezelfde als CAT)."""

    def __init__(self, method, port, rig):
        self.method = method
        self.own = None
        if method == "CAT":
            self.ser = None
        elif rig is not None and port.upper() == rig.ser.port.upper():
            self.ser = rig.ser
        else:
            self.own = serial.Serial()
            self.own.port = port
            self.own.rts = False
            self.own.dtr = False
            self.own.open()
            self.ser = self.own
        self.rig = rig
        self.set(False)

    def set(self, on):
        if self.method == "CAT":
            self.rig.ptt(on)
        elif self.method == "RTS":
            self.ser.rts = on
        else:
            self.ser.dtr = on

    def close(self):
        try:
            self.set(False)
        except Exception:
            pass
        if self.own:
            self.own.close()


# --------------------------------------------------------------------- GUI ---
def main():
    import tkinter as tk
    from tkinter import ttk, messagebox

    cfg = load_config()
    moon = Moon()

    root = tk.Tk()
    root.title(f"Doppler847  -  EME TX-Doppler voor {cfg.get('rig', 'FT-847')}")
    root.iconbitmap_path = resource_path("doppler847.ico")
    try:
        root.iconbitmap(root.iconbitmap_path)
    except Exception:
        pass
    root.configure(bg="#14181f")
    root.resizable(False, False)

    st = {"rig": None, "ptt": None, "tx": False, "busy": False,
          "tx_start": 0.0, "rx_set": None, "last": None,
          "poll": True, "poll_fail": 0, "base": None, "cand": None}

    FG, BG, DIM, ACC = "#e8ecf2", "#14181f", "#8a94a6", "#ffd166"
    style = ttk.Style()
    style.theme_use("clam")
    style.configure(".", background=BG, foreground=FG, fieldbackground="#222833")
    style.configure("TLabel", background=BG, foreground=FG, font=("Segoe UI", 10))
    style.configure("Dim.TLabel", foreground=DIM)
    style.configure("Big.TLabel", font=("Consolas", 20, "bold"), foreground=ACC)
    style.configure("Mid.TLabel", font=("Consolas", 13))
    style.configure("TRadiobutton", background=BG, foreground=FG)
    style.configure("TCheckbutton", background=BG, foreground=FG)
    style.configure("TLabelframe", background=BG, foreground=DIM)
    style.configure("TLabelframe.Label", background=BG, foreground=DIM)

    # --- invoer
    top = ttk.Frame(root, padding=10)
    top.pack(fill="x")
    ttk.Label(top, text="Skedfrequentie (MHz)").grid(row=0, column=0, sticky="w")
    v_sked = tk.StringVar(value=f"{cfg['sked_mhz']:.5f}")
    e_sked = ttk.Entry(top, textvariable=v_sked, width=14, font=("Consolas", 12))
    e_sked.grid(row=0, column=1, padx=6)
    ttk.Label(top, text="DX-locator").grid(row=0, column=2, sticky="w", padx=(12, 0))
    v_dx = tk.StringVar(value=cfg["dx_locator"])
    e_dx = ttk.Entry(top, textvariable=v_dx, width=9, font=("Consolas", 12))
    e_dx.grid(row=0, column=3, padx=6)
    v_mode = tk.StringVar(value=cfg["mode"])
    ttk.Radiobutton(top, text="QSO", variable=v_mode, value="QSO").grid(row=0, column=4)
    ttk.Radiobutton(top, text="Eigen echo", variable=v_mode, value="ECHO").grid(row=0, column=5)

    # --- weergave
    mid = ttk.Frame(root, padding=(10, 0, 10, 4))
    mid.pack(fill="x")
    lf_moon = ttk.LabelFrame(mid, text=" Maan ", padding=8)
    lf_moon.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
    l_utc = ttk.Label(lf_moon, style="Mid.TLabel")
    l_utc.pack(anchor="w")
    l_me = ttk.Label(lf_moon, style="Mid.TLabel")
    l_me.pack(anchor="w")
    l_dxm = ttk.Label(lf_moon, style="Mid.TLabel")
    l_dxm.pack(anchor="w")

    lf_dop = ttk.LabelFrame(mid, text=" Doppler op RF ", padding=8)
    lf_dop.grid(row=0, column=1, sticky="nsew")
    l_dme = ttk.Label(lf_dop, style="Mid.TLabel")
    l_dme.pack(anchor="w")
    l_ddx = ttk.Label(lf_dop, style="Mid.TLabel")
    l_ddx.pack(anchor="w")
    l_echo = ttk.Label(lf_dop, style="Mid.TLabel")
    l_echo.pack(anchor="w")

    lf_f = ttk.LabelFrame(root, text=f" Frequenties (RF  /  IF op de {cfg.get('rig', 'FT-847')}) ", padding=8)
    lf_f.pack(fill="x", padx=10, pady=4)
    l_rx = ttk.Label(lf_f, style="Big.TLabel")
    l_rx.pack(anchor="w")
    l_tx = ttk.Label(lf_f, style="Big.TLabel")
    l_tx.pack(anchor="w")
    l_off = ttk.Label(lf_f, style="Mid.TLabel")
    l_off.pack(anchor="w")

    # --- TX-knop
    b_tx = tk.Button(root, text="RX   (spatiebalk = zenden)", font=("Segoe UI", 18, "bold"),
                     bg="#1f6f3f", fg="white", activebackground="#2b8a50",
                     relief="flat", height=2)
    b_tx.pack(fill="x", padx=10, pady=6)

    bot = ttk.Frame(root, padding=(10, 0, 10, 10))
    bot.pack(fill="x")
    b_conn = ttk.Button(bot, text="Verbinden")
    b_conn.pack(side="left")
    b_set = ttk.Button(bot, text="Instellingen")
    b_set.pack(side="left", padx=6)
    b_cw = ttk.Button(bot, text="CW-skimmer")
    b_cw.pack(side="left")
    l_status = ttk.Label(bot, text="Niet verbonden", style="Dim.TLabel")
    l_status.pack(side="left", padx=10)

    # --------------------------------------------------------- berekening --
    def compute():
        f0 = float(v_sked.get().replace(",", ".")) * 1e6
        my = locator_to_latlon(cfg["my_locator"])
        az, el, rr = moon.observe(*my)
        d_me = one_way_doppler(f0, rr)
        dx = None
        d_dx = 0.0
        loc = v_dx.get().strip()
        if v_mode.get() == "QSO" and loc:
            dlat, dlon = locator_to_latlon(loc)
            daz, del_, drr = moon.observe(dlat, dlon)
            d_dx = one_way_doppler(f0, drr)
            dx = (daz, del_)
        mode = v_mode.get() if (v_mode.get() == "ECHO" or dx) else "ECHO"
        ftx = tx_frequency(f0, d_me, d_dx, mode)
        return dict(f0=f0, az=az, el=el, d_me=d_me, dx=dx, d_dx=d_dx,
                    ftx=ftx, mode=mode, echo=ftx + 2 * d_me)

    def to_if(f_rf):
        return f_rf - cfg["lo_mhz"] * 1e6 + cfg["cal_hz"]

    def fmt(f):
        s = f"{f / 1e6:.5f}"
        a, b = s.split(".")
        return f"{a}.{b[:3]}.{b[3:]}"

    def update():
        try:
            r = compute()
            st["last"] = r
            now = datetime.now(timezone.utc)
            l_utc.config(text=f"UTC        {now:%H:%M:%S}")
            l_me.config(text=f"{cfg['my_locator']:<8} AZ {r['az']:6.1f}  EL {r['el']:5.1f}")
            if r["dx"]:
                l_dxm.config(text=f"{v_dx.get().upper():<8} AZ {r['dx'][0]:6.1f}  EL {r['dx'][1]:5.1f}")
                l_ddx.config(text=f"DX         {r['d_dx']:+8.0f} Hz")
            else:
                l_dxm.config(text="DX         -")
                l_ddx.config(text="DX         -")
            l_dme.config(text=f"Eigen      {r['d_me']:+8.0f} Hz")
            l_echo.config(text=f"Eigen echo {fmt(r['echo'])}")
            l_rx.config(text=f"RX  {fmt(r['f0'])}   IF {fmt(to_if(r['f0']))}")
            l_tx.config(text=f"TX  {fmt(r['ftx'])}   IF {fmt(to_if(r['ftx']))}")
            tag = "eigen echo" if r["mode"] == "ECHO" else "QSO"
            l_off.config(text=f"TX-correctie {r['ftx'] - r['f0']:+.0f} Hz  ({tag})")
            # RX-frequentie zetten als die veranderd is (alleen in RX)
            if st["rig"] and not st["tx"] and not st["busy"]:
                fif = round(to_if(r["f0"]), -1)
                if st["rx_set"] != fif:
                    st["rig"].set_freq(fif)
                    st["rx_set"] = fif
                    st["base"] = None
            if st["tx"] and time.time() - st["tx_start"] > cfg["max_tx_s"]:
                go_rx()
                l_status.config(text=f"TX na {cfg['max_tx_s']} s automatisch gestopt")
        except ValueError as e:
            l_off.config(text=f"Invoerfout: {e}")
        except Exception as e:
            l_status.config(text=f"Fout: {e}")

    def refresh():
        update()
        root.after(1000, refresh)

    def read_baseline():
        """Na elk eigen VFO-commando: uitlezen wat de FT-847 dan meldt.
        Een knopdraai is pas een *verandering* t.o.v. die waarde; zo speelt
        het geen rol als de rig iets anders terugmeldt dan wat we zetten."""
        st["base"] = None
        st["cand"] = None
        if st["rig"] and st["poll"]:
            try:
                st["base"] = st["rig"].get_freq()
            except Exception:
                st["base"] = None

    def follow_knob():
        """Tijdens RX de VFO uitlezen; draait de operator aan de knop,
        dan schuift de skedfrequentie evenveel mee."""
        rig = st["rig"]
        if (rig and st["poll"] and not st["tx"] and not st["busy"]
                and st["rx_set"] is not None and root.focus_get() is not e_sked):
            if st["base"] is None:
                read_baseline()
            else:
                try:
                    f = rig.get_freq()
                except Exception:
                    f = None
                if f is None:
                    st["poll_fail"] += 1
                    if st["poll_fail"] >= 5:
                        st["poll"] = False
                        l_status.config(text=f"{cfg['rig']} antwoordt niet op uitlezen: VFO-knop wordt niet gevolgd")
                else:
                    st["poll_fail"] = 0
                    delta = f - st["base"]
                    if abs(delta) < 10:
                        st["cand"] = None
                    elif st["cand"] != f:
                        st["cand"] = f            # eerst nog eens bevestigen
                    else:
                        f0 = float(v_sked.get().replace(",", ".")) * 1e6 + delta
                        v_sked.set(f"{f0 / 1e6:.5f}")
                        st["rx_set"] += delta     # VFO staat er al: niet terugzetten
                        st["base"] = f
                        st["cand"] = None
                        update()
        root.after(300, follow_knob)

    # ------------------------------------------------------------ zenden ---
    def set_tx_look(on):
        if on:
            b_tx.config(text="TX   (spatiebalk = ontvangen)", bg="#b3261e",
                        activebackground="#d0342b")
        else:
            b_tx.config(text="RX   (spatiebalk = zenden)", bg="#1f6f3f",
                        activebackground="#2b8a50")

    def go_tx():
        if not st["rig"]:
            l_status.config(text="Eerst verbinden")
            return
        try:
            r = compute()
        except Exception as e:
            l_status.config(text=f"Invoerfout: {e}")
            return
        st["busy"] = True
        st["rig"].set_freq(round(to_if(r["ftx"]), -1))
        st["rx_set"] = None
        st["base"] = None

        def ptt_on():
            st["ptt"].set(True)
            st["tx"] = True
            st["busy"] = False
            st["tx_start"] = time.time()
            set_tx_look(True)
        root.after(int(cfg["delay_vfo_ptt_ms"]), ptt_on)

    def go_rx():
        if st["ptt"]:
            st["ptt"].set(False)
        st["tx"] = False
        st["busy"] = True
        set_tx_look(False)

        def vfo_back():
            st["busy"] = False
            st["rx_set"] = None
            update()                     # zet meteen de RX-frequentie
        root.after(int(cfg["delay_ptt_vfo_ms"]), vfo_back)

    def toggle(_e=None):
        if st["busy"]:
            return "break"
        go_rx() if st["tx"] else go_tx()
        return "break"

    def on_space(e):
        if isinstance(root.focus_get(), (ttk.Entry, tk.Entry)):
            root.focus_set()        # spatiebalk niet in een invoerveld laten typen
        return toggle()

    def no_focus_and_space(w):
        for c in w.winfo_children():
            if isinstance(c, (ttk.Button, ttk.Radiobutton, ttk.Checkbutton, tk.Button)):
                c.configure(takefocus=0)
            c.bind("<space>", on_space)          # vóór de standaard knop-actie
            no_focus_and_space(c)

    no_focus_and_space(root)
    root.bind("<space>", on_space)
    root.bind("<Escape>", lambda e: go_rx() if st["tx"] else None)
    b_tx.config(command=toggle)
    for e in (e_sked, e_dx):
        e.bind("<Return>", lambda ev: root.focus_set())

    # --------------------------------------------------------- verbinden ---
    def disconnect():
        if st["tx"]:
            go_rx()
        if st["ptt"]:
            st["ptt"].close()
        if st["rig"]:
            try:
                st["rig"].close()
            except Exception:
                pass
        st.update(rig=None, ptt=None, rx_set=None)
        b_conn.config(text="Verbinden")
        l_status.config(text="Niet verbonden")

    def connect():
        if st["rig"]:
            disconnect()
            return
        try:
            rig = RIGS.get(cfg["rig"], FT847)(cfg["cat_port"], int(cfg["cat_baud"]),
                                              int(cfg["cat_stopbits"]))
            ptt = PttLine(cfg["ptt_method"], cfg["ptt_port"], rig)
            if cfg["set_cw_on_connect"]:
                rig.set_mode_cw()
            st.update(rig=rig, ptt=ptt, rx_set=None, poll=True, poll_fail=0,
                      base=None, cand=None)
            root.focus_set()
            b_conn.config(text="Verbreken")
            pinfo = "CAT" if cfg["ptt_method"] == "CAT" else f"{cfg['ptt_method']} op {cfg['ptt_port']}"
            l_status.config(text=f"Verbonden met {cfg['rig']}: CAT {cfg['cat_port']}, PTT {pinfo}")
        except Exception as e:
            messagebox.showerror(APP_NAME, f"Verbinden mislukt:\n{e}")

    b_conn.config(command=connect)

    # ----------------------------------------------------- instellingen ----
    def settings():
        if st["rig"]:
            messagebox.showinfo(APP_NAME, "Verbreek eerst de verbinding.")
            return
        w = tk.Toplevel(root)
        w.title("Instellingen")
        w.configure(bg=BG)
        w.transient(root)
        w.grab_set()
        ports = [p.device for p in serial.tools.list_ports.comports()] or ["COM1", "COM3"]
        fields = [
            ("Eigen locator (6 tekens aanbevolen)", "my_locator", "entry", None),
            ("Transceiver", "rig", "combo", list(RIGS)),
            ("CAT-poort", "cat_port", "combo", ports),
            ("CAT-baudrate", "cat_baud", "combo", ["4800", "9600", "19200", "38400", "57600"]),
            ("CAT-stopbits", "cat_stopbits", "combo", ["1", "2"]),
            ("PTT-methode (sequencer)", "ptt_method", "combo", ["RTS", "DTR", "CAT"]),
            ("PTT-poort", "ptt_port", "combo", ports),
            ("Transverter-LO (MHz)", "lo_mhz", "entry", None),
            ("LO-correctie (Hz)", "cal_hz", "entry", None),
            ("Wachttijd VFO -> PTT (ms)", "delay_vfo_ptt_ms", "entry", None),
            ("Wachttijd PTT uit -> VFO (ms)", "delay_ptt_vfo_ms", "entry", None),
            ("Maximale zendtijd (s)", "max_tx_s", "entry", None),
        ]
        vars_ = {}
        for i, (lab, key, kind, opts) in enumerate(fields):
            ttk.Label(w, text=lab).grid(row=i, column=0, sticky="w", padx=10, pady=3)
            v = tk.StringVar(value=str(cfg[key]))
            wid = (ttk.Combobox(w, textvariable=v, values=opts, width=14)
                   if kind == "combo" else ttk.Entry(w, textvariable=v, width=16))
            wid.grid(row=i, column=1, padx=10, pady=3)
            vars_[key] = v
        v_cw = tk.BooleanVar(value=cfg["set_cw_on_connect"])
        ttk.Checkbutton(w, text="Rig op CW zetten bij verbinden", variable=v_cw).grid(
            row=len(fields), column=0, columnspan=2, sticky="w", padx=10, pady=4)

        def ok():
            try:
                new = dict(cfg)
                new["my_locator"] = vars_["my_locator"].get().strip().upper()
                locator_to_latlon(new["my_locator"])
                for k in ("cat_port", "ptt_port"):
                    new[k] = vars_[k].get().strip()
                new["ptt_method"] = vars_["ptt_method"].get().strip().upper()
                if new["ptt_method"] not in ("RTS", "DTR", "CAT"):
                    raise ValueError("PTT-methode moet RTS, DTR of CAT zijn")
                new["cat_baud"] = int(vars_["cat_baud"].get())
                new["cat_stopbits"] = int(vars_["cat_stopbits"].get())
                if new["cat_stopbits"] not in (1, 2):
                    raise ValueError("stopbits moet 1 of 2 zijn")
                new["rig"] = vars_["rig"].get().strip()
                if new["rig"] not in RIGS:
                    raise ValueError("kies FT-847 of FT-991")
                new["lo_mhz"] = float(vars_["lo_mhz"].get().replace(",", "."))
                for k in ("cal_hz", "delay_vfo_ptt_ms", "delay_ptt_vfo_ms", "max_tx_s"):
                    new[k] = int(float(vars_[k].get().replace(",", ".")))
                new["set_cw_on_connect"] = bool(v_cw.get())
            except Exception as e:
                messagebox.showerror(APP_NAME, f"Ongeldige waarde:\n{e}", parent=w)
                return
            cfg.update(new)
            save_config(cfg)
            root.title(f"Doppler847  -  EME TX-Doppler voor {cfg['rig']}")
            lf_f.config(text=f" Frequenties (RF  /  IF op de {cfg['rig']}) ")
            w.destroy()

        ttk.Button(w, text="OK", command=ok).grid(row=len(fields) + 1, column=1,
                                                   sticky="e", padx=10, pady=8)

    b_set.config(command=settings)

    sk = {"win": None}

    def open_skimmer():
        if sk["win"] is not None and sk["win"].w.winfo_exists():
            sk["win"].w.lift()
            return
        from cwskimmer import SkimmerWindow
        sk["win"] = SkimmerWindow(root, cfg, save_config,
                                  is_tx=lambda: st["tx"] or st["busy"],
                                  on_space=on_space)

    b_cw.config(command=open_skimmer)
    st["open_skimmer"] = open_skimmer

    def on_close():
        try:
            cfg["sked_mhz"] = float(v_sked.get().replace(",", "."))
        except ValueError:
            pass
        cfg["dx_locator"] = v_dx.get().strip().upper()
        cfg["mode"] = v_mode.get()
        if sk["win"] is not None and sk["win"].w.winfo_exists():
            sk["win"].close()
        save_config(cfg)
        disconnect()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    refresh()
    follow_knob()
    root.mainloop()


if __name__ == "__main__":
    main()
