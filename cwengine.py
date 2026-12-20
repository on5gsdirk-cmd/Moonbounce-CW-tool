# -*- coding: utf-8 -*-
"""
CW-engine voor zwakke (EME) signalen: waterval, signaaldetectie en decoders.
Werkt op 8000 Hz mono audio, aangeleverd in willekeurige blokken via feed().
"""

import numpy as np

FS = 8000
NFFT = 4096                 # 0,51 s venster -> ~2 Hz per bin
HOP = 1024                  # 128 ms per watervallijn
STEP = 40                   # decoder-tijdstap 5 ms
WINF = 0.75                 # filterlengte als fractie van een dit

MORSE = {
    ".-": "A", "-...": "B", "-.-.": "C", "-..": "D", ".": "E", "..-.": "F",
    "--.": "G", "....": "H", "..": "I", ".---": "J", "-.-": "K", ".-..": "L",
    "--": "M", "-.": "N", "---": "O", ".--.": "P", "--.-": "Q", ".-.": "R",
    "...": "S", "-": "T", "..-": "U", "...-": "V", ".--": "W", "-..-": "X",
    "-.--": "Y", "--..": "Z", "-----": "0", ".----": "1", "..---": "2",
    "...--": "3", "....-": "4", ".....": "5", "-....": "6", "--...": "7",
    "---..": "8", "----.": "9", ".-.-.-": ".", "--..--": ",", "..--..": "?",
    "-..-.": "/", "-...-": "=", ".-.-.": "+", "-....-": "-", "...-.-": "<SK>",
    ".-...": "<AS>", "-.--.": "<KN>",
}


class _Narrow:
    """Mengen naar basisband + coherent integreren over `win` stappen."""

    def __init__(self, freq):
        self.freq = freq
        self.phase = 0.0
        self.buf = np.zeros(0, dtype=np.complex64)
        self.cbuf = np.zeros(0, dtype=np.complex64)

    def run(self, x, win):
        n = len(x)
        w = 2 * np.pi * self.freq / FS
        bb = x * np.exp(-1j * (self.phase + w * np.arange(n)))
        self.phase = (self.phase + w * n) % (2 * np.pi)
        self.buf = np.concatenate([self.buf, bb.astype(np.complex64)])
        m = len(self.buf) // STEP
        if m == 0:
            return np.zeros(0)
        steps = self.buf[: m * STEP].reshape(m, STEP).sum(axis=1)
        self.buf = self.buf[m * STEP:]
        c = np.concatenate([self.cbuf, steps])
        if len(c) < win:
            self.cbuf = c
            return np.zeros(0)
        cs = np.cumsum(np.concatenate([[0], c]))
        env = np.abs(cs[win:] - cs[:-win]) ** 2            # vermogen
        self.cbuf = c[-(win - 1):]
        return env


class Channel:
    """Decoder voor één toon.
    - smal filter afgestemd op de seinsnelheid (bandbreedte ~2/dit)
    - ruisreferentie: hetzelfde filter 50 Hz naast het signaal
    - snelheid vast (instelbaar) of automatisch geschat bij voldoende signaal
    """

    def __init__(self, freq, wpm, auto_speed=True, pinned=False):
        self.freq = float(freq)
        self.pinned = pinned
        self.auto_speed = auto_speed
        self.text = ""
        self.last_good = 0.0
        self.snr_db = -99.0
        self.sig = _Narrow(self.freq)
        off = 50.0 if self.freq < 1700 else -50.0
        self.ref = _Narrow(self.freq + off)
        self.p_sig, self.p_ref = [], []
        self.marks = []                # gemeten toonlengtes (stappen)
        self.state = False
        self.run = 0
        self.pend = 0
        self.code = ""
        self.char_done = True
        self.word_done = True
        self.set_wpm(wpm)

    def set_wpm(self, wpm, keep_manual=True):
        wpm = min(max(float(wpm), 4.0), 35.0)
        if keep_manual:
            self.wpm_set = wpm
        self.wpm = wpm
        self.dit_steps = 1.2 / wpm * FS / STEP
        win = max(2, int(round(WINF * 1.2 / wpm * FS / STEP)))
        if getattr(self, "win", None) != win:
            self.win = win
            self.sig.cbuf = self.sig.cbuf[:0]
            self.ref.cbuf = self.ref.cbuf[:0]

    def retune(self, freq):
        self.freq = freq
        self.sig.freq = freq
        self.ref.freq = freq + (50.0 if freq < 1700 else -50.0)

    def process(self, x, t_now, squelch_db):
        es = self.sig.run(x, self.win)
        er = self.ref.run(x, self.win)
        k = min(len(es), len(er))
        self.p_sig.extend(es[:k].tolist())
        self.p_ref.extend(er[:k].tolist())
        keep = int(15 * FS / STEP)
        if len(self.p_sig) > keep:
            self.p_sig = self.p_sig[-keep:]
            self.p_ref = self.p_ref[-keep:]
        if len(self.p_sig) < 400:
            return
        ps = np.asarray(self.p_sig)
        pn = float(np.median(self.p_ref)) / np.log(2) + 1e-20    # gem. ruisvermogen
        pk = float(np.percentile(ps, 90))
        self.snr_db = 10 * np.log10(max(pk - pn, 1e-20) / pn)
        good = self.snr_db >= squelch_db
        if good:
            self.last_good = t_now
        a_n = np.sqrt(pn)
        # piekvolger (snel omhoog, ~1,5 s omlaag) volgt fading van de toon
        decay = np.exp(-STEP / FS / 1.5)
        if not hasattr(self, "peak"):
            self.peak = np.sqrt(max(pk, pn))
        for p in es[:k]:
            a = np.sqrt(p)
            self.peak = max(a, self.peak * decay, 2.0 * a_n)
            span = self.peak - a_n
            on_th = max(a_n + 0.5 * span, 1.9 * a_n)
            off_th = max(a_n + 0.35 * span, 1.5 * a_n)
            self._step(a, on_th, off_th, good)

    def _step(self, e, on_th, off_th, good):
        if not good:
            self.state, self.run, self.code, self.pend = False, 0, "", 0
            return
        new = e > on_th if not self.state else e > off_th
        minrun = max(1, int(0.3 * self.dit_steps))
        if new == self.state:
            self.run += self.pend + 1
            self.pend = 0
        else:
            self.pend += 1
            if self.pend >= minrun:                       # overgang bevestigd
                dur = self.run
                if self.state:
                    self.code += "." if dur < 2.0 * self.dit_steps else "-"
                    self.char_done = self.word_done = False
                    self._learn(dur)
                self.state = new
                self.run = self.pend
                self.pend = 0
        if not self.state:
            self._check_gap(self.run + self.pend)

    def _learn(self, dur):
        self.marks.append(dur)
        self.marks = self.marks[-40:]
        if not self.auto_speed or len(self.marks) < 10:
            return
        m = np.sort(np.asarray(self.marks, float))
        # beste dit-lengte zoeken: punten ~1, strepen ~3 dit
        best, err = None, 1e18
        for d in np.linspace(m[0] * 0.7, m[-1] * 0.6 + 1, 60):
            r = np.minimum(np.abs(m - d), np.abs(m - 3 * d) / 1.5)
            e = np.sum(r ** 2) / d ** 2
            if e < err:
                best, err = d, e
        wpm = 1.2 / (best * STEP / FS)
        if 4 <= wpm <= 35:
            self.set_wpm(0.8 * self.wpm + 0.2 * wpm, keep_manual=False)

    def _check_gap(self, gap):
        if not self.char_done and gap >= 2.5 * self.dit_steps:
            self.text += MORSE.get(self.code, "_") if self.code else ""
            self.code = ""
            self.char_done = True
        if self.char_done and not self.word_done and gap >= 5.5 * self.dit_steps:
            self.text += " "
            self.word_done = True
        if len(self.text) > 400:
            self.text = self.text[-300:]


class Engine:
    def __init__(self, f_lo=200, f_hi=1800, wpm=12):
        self.f_lo, self.f_hi = f_lo, f_hi
        self.wpm = wpm
        self.squelch_db = 5.0
        self.detect_sigma = 6.0
        self.auto_speed = True
        self.max_channels = 6
        self.auto = True
        self.t = 0.0
        self.ring = np.zeros(0, dtype=np.float32)
        self.win = np.hanning(NFFT).astype(np.float32)
        self.freqs = np.fft.rfftfreq(NFFT, 1 / FS)
        self.band = (self.freqs >= f_lo) & (self.freqs <= f_hi)
        self.avg = None                                    # langzaam gemiddeld spectrum
        self.lines = []                                    # nieuwe watervallijnen (dB)
        self.channels = []

    # ------------------------------------------------------------ invoer --
    def feed(self, x):
        x = np.asarray(x, dtype=np.float32)
        self.ring = np.concatenate([self.ring, x])
        while len(self.ring) >= NFFT:
            blk = self.ring[:NFFT]
            new = blk[NFFT - HOP:]
            self.ring = self.ring[HOP:]
            self.t += HOP / FS
            spec = np.abs(np.fft.rfft(blk * self.win)) ** 2
            self._spectrum(spec)
            for ch in self.channels:
                ch.process(new, self.t, self.squelch_db)
            self._prune()

    def pause_reset(self):
        """Na eigen TX: lopende tekens wissen (geen geschiedenis kwijt)."""
        self.ring = self.ring[:0]
        for ch in self.channels:
            ch.state, ch.run, ch.code = False, 0, ""

    # -------------------------------------------------------- spectrum ----
    def _spectrum(self, spec):
        s = spec[self.band]
        a = 0.03                                           # ~4 s tijdconstante
        self.avg = s.copy() if self.avg is None else (1 - a) * self.avg + a * s
        noise = np.median(s) + 1e-20
        self.lines.append(10 * np.log10(s / noise + 1e-12))
        if len(self.lines) > 50:
            self.lines = self.lines[-50:]
        if self.auto:
            self._detect()
        self._track()

    def band_freqs(self):
        return self.freqs[self.band]

    def _thr(self):
        avg = self.avg
        med = np.median(avg)
        mad = np.median(np.abs(avg - med)) * 1.4826 + 1e-20
        return med + self.detect_sigma * mad

    def _detect(self):
        if self.t < 6:
            return
        f = self.band_freqs()
        avg = self.avg
        thr = self._thr()
        cand = np.where((avg[1:-1] > thr) & (avg[1:-1] >= avg[:-2]) & (avg[1:-1] >= avg[2:]))[0] + 1
        cand = cand[np.argsort(avg[cand])[::-1]]
        for i in cand:
            fr = f[i]
            if any(abs(ch.freq - fr) < 40 for ch in self.channels):
                continue
            if len(self.channels) >= self.max_channels:
                # zwakste niet-vastgezette kanaal vervangen als dit sterker is
                loose = [c for c in self.channels if not c.pinned]
                if not loose:
                    break
                weakest = min(loose, key=lambda c: c.snr_db)
                if weakest.snr_db >= self.squelch_db:
                    break
                self.channels.remove(weakest)
            ch = Channel(fr, self.wpm, self.auto_speed)
            ch.last_good = self.t
            self.channels.append(ch)

    def _track(self):
        """Kanaalfrequentie zacht op de piek van het gemiddelde spectrum
        houden (Doppler verloopt langzaam)."""
        f = self.band_freqs()
        for ch in self.channels:
            sel = np.where(np.abs(f - ch.freq) <= 12)[0]
            if len(sel) < 3:
                continue
            i = sel[np.argmax(self.avg[sel])]
            if self.avg[i] > self._thr():
                ch.retune(ch.freq + 0.05 * (f[i] - ch.freq))

    def _prune(self):
        self.channels = [c for c in self.channels
                         if c.pinned or self.t - c.last_good < 45]

    # -------------------------------------------------------- bediening ---
    def add_channel(self, freq):
        for c in self.channels:
            if abs(c.freq - freq) < 15:
                c.pinned = True
                return c
        c = Channel(freq, self.wpm, self.auto_speed, pinned=True)
        c.last_good = self.t
        self.channels.append(c)
        return c

    def remove_channel(self, ch):
        if ch in self.channels:
            self.channels.remove(ch)

    def set_wpm(self, wpm):
        self.wpm = wpm
        for c in self.channels:
            c.set_wpm(wpm)

    def set_auto_speed(self, on):
        self.auto_speed = on
        for c in self.channels:
            c.auto_speed = on
            if not on:
                c.set_wpm(self.wpm)

    def take_lines(self):
        l, self.lines = self.lines, []
        return l
