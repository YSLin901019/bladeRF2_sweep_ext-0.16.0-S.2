#!/usr/bin/env python3
"""Why do all bands look alike?  Compare retune flows on one bladeRF 2.0 micro.

Dual RX, OVERSAMPLE 76.8 MS/s, SC8_Q7 (+META), one 15.36 ms capture per band.
For every flow each capture is fingerprinted (RX1 mean PSD, 1024-pt) and matched
to reference PSDs taken with a fresh stream per band (flow A).  It also prints
how far the returned samples lag behind "now" (bladerf_get_timestamp - meta.ts).

Flows
  A  set_frequency, stream restarted per band  (reference)
  B  set_frequency inside one running stream, RX_NOW, no extra delay
  C  like B but the consumer is slow (sleep between captures)       -> stale buffers
  D  quick tune (schedule_retune NOW) *before* enable_module, stream restarted
  E  quick tune inside one running stream, settle 1 ms (stage9 flow)
"""
import argparse
import sys
import time

import numpy as np
from bladerf import _bladerf

RX_NOW = 1 << 31
STATUS_OVERRUN = 1
libb = _bladerf.libbladeRF
ffi = _bladerf.ffi


def get_ts(dev):
    p = ffi.new("uint64_t *")
    _bladerf._check_error(libb.bladerf_get_timestamp(dev.dev[0], 0, p))   # 0 = BLADERF_RX
    return int(p[0])


def psd(buf, n_per_ch, ch=0, nfft=1024):
    x = np.frombuffer(buf, dtype=np.int8, count=n_per_ch * 4).reshape(-1, 4).astype(np.float32)
    z = x[:, 2 * ch] + 1j * x[:, 2 * ch + 1]
    nseg = len(z) // nfft
    z = z[: nseg * nfft].reshape(nseg, nfft) * np.hanning(nfft)
    p = np.abs(np.fft.fftshift(np.fft.fft(z, axis=1), axes=1)) ** 2 / nfft
    mean_db = 10 * np.log10(p.mean(axis=0) + 1e-3)
    seg_db = 10 * np.log10(p.mean(axis=1) + 1e-3)        # time slices
    occ = float(np.mean(seg_db > np.median(seg_db) + 6))  # burst occupancy
    return mean_db, occ


def corr(a, b):
    a = a - a.mean(); b = b - b.mean()
    return float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-9))


class Check:
    def __init__(self, a):
        self.a = a
        self.bands = [int(float(b) * 1e6) for b in a.bands.split(",")]
        self.n = int(round(a.rate * a.block_ms / 1000 / 2)) * 2
        self.buf = bytearray(self.n * 2 * 2)
        self.meta = ffi.new("struct bladerf_metadata *")
        self.ref = {}
        self.dev = None

    # -- device ---------------------------------------------------------------
    def open(self):
        self.dev = _bladerf.BladeRF(f"*:serial={self.a.serial}")
        rx0, rx1 = _bladerf.CHANNEL_RX(0), _bladerf.CHANNEL_RX(1)
        d = self.dev
        d.enable_feature(_bladerf.Feature.Oversample, True)
        rate = d.set_sample_rate(rx0, int(self.a.rate))
        for ch in (rx0, rx1):
            d.set_bandwidth(ch, 56000000)
            d.set_gain_mode(ch, _bladerf.GainMode.Manual)
            d.set_gain(ch, self.a.gain)
        return rate

    def close(self):
        if self.dev is not None:
            try:
                self.dev.enable_feature(_bladerf.Feature.Oversample, False)
            except Exception:
                pass
            self.dev.close()
            self.dev = None

    def reopen(self):
        """fresh host + RFIC state (device_reset re-enumerates the board)"""
        self.close()
        d = _bladerf.BladeRF(f"*:serial={self.a.serial}")
        d.device_reset()
        d.close()
        for _ in range(30):
            time.sleep(0.5)
            try:
                return self.open()
            except Exception:
                pass
        raise RuntimeError("device did not come back after reset")

    def stream(self, on):
        if on:
            # enable_module(…, False) on the last RX channel tears the sync interface
            # down (rfic_host.c: sync_deinit), so it must be configured again per start
            self.dev.sync_config(_bladerf.ChannelLayout.RX_X2, _bladerf.Format.SC8_Q7_META,
                                 self.a.num_buffers, self.a.buffer_size, self.a.num_transfers, 3000)
        for c in (0, 1):
            self.dev.enable_module(_bladerf.CHANNEL_RX(c), on)

    def capture(self):
        m = self.meta
        m.flags = RX_NOW; m.timestamp = 0; m.status = 0
        t0 = time.time()
        self.dev.sync_rx(self.buf, self.n * 2, 3000, m)
        dt = (time.time() - t0) * 1000
        now = get_ts(self.dev)
        lag_ms = (now - int(m.timestamp)) / self.a.rate * 1000
        return int(m.timestamp), lag_ms, bool(m.status & STATUS_OVERRUN), dt

    def capture_at(self, settle_s):
        """timestamped read: ask for samples that start settle_s after *now* (no RX_NOW);
        libbladeRF discards the buffered backlog up to that timestamp"""
        m = self.meta
        target = get_ts(self.dev) + int(settle_s * self.a.rate)
        m.flags = 0; m.timestamp = target; m.status = 0
        t0 = time.time()
        self.dev.sync_rx(self.buf, self.n * 2, 3000, m)
        dt = (time.time() - t0) * 1000
        now = get_ts(self.dev)
        return target, (now - target) / self.a.rate * 1000, bool(m.status & STATUS_OVERRUN), dt

    def flow_G(self, prof, name, quick):
        rx0 = _bladerf.CHANNEL_RX(0)
        rows = []
        self.stream(True)
        for f in self.bands * 2:
            if quick:
                self.dev.schedule_retune(rx0, self.dev.RETUNE_NOW, f, prof[f])
            else:
                self.dev.set_frequency(rx0, f)
            ts, lag, ovr, dt = self.capture_at(0.001)
            p, occ = psd(self.buf, self.n)
            best, c = self.classify(p)
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), best, c))
        self.stream(False)
        self.report(name + "（lag 欄 = 讀完時 now − 要求的起始時戳）", rows)

    # -- reporting ------------------------------------------------------------
    def classify(self, p):
        best = max(self.ref, key=lambda f: corr(self.ref[f], p)) if self.ref else None
        return best, (corr(self.ref[best], p) if best else 0.0)

    def report(self, name, rows):
        print(f"\n=== {name}")
        print(f"{'要求頻率':>10} {'判定為':>10} {'corr':>6} {'總功率dB':>9} {'占空比':>7} {'lag ms':>8} {'sync_rx ms':>10} {'LO讀回MHz':>10} ovr")
        for f, p, occ, lag, dt, ovr, lo, best, c in rows:
            print(f"{f/1e6:10.1f} {best/1e6 if best else 0:10.1f} {c:6.3f} {10*np.log10(np.mean(10**(p/10))):9.1f} "
                  f"{occ:7.3f} {lag:8.1f} {dt:10.1f} {lo/1e6:10.1f} {'Y' if ovr else '-'}")
        ps = [r[1] for r in rows]
        if len(ps) > 1:
            m = np.array([[corr(x, y) for y in ps] for x in ps])
            off = m[~np.eye(len(ps), dtype=bool)]
            print(f"  各頻段 PSD 兩兩相關係數：min {off.min():.3f}  mean {off.mean():.3f}  max {off.max():.3f}")

    # -- flows ----------------------------------------------------------------
    def flow_A(self):
        rows = []
        rx0 = _bladerf.CHANNEL_RX(0)
        for f in self.bands:
            self.dev.set_frequency(rx0, f)
            self.stream(True)
            ts, lag, ovr, dt = self.capture()
            self.stream(False)
            p, occ = psd(self.buf, self.n)
            self.ref[f] = p
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), f, 1.0))
        self.report("A  set_frequency，每頻段重新 enable/disable 串流（參考指紋）", rows)

    def flow_B(self, slow_s=0.0, name=""):
        rows = []
        rx0 = _bladerf.CHANNEL_RX(0)
        self.stream(True)
        t0 = time.time()
        for f in self.bands * 2:
            t = time.time()
            self.dev.set_frequency(rx0, f)
            tune_ms = (time.time() - t) * 1000
            if slow_s:
                time.sleep(slow_s)
            ts, lag, ovr, dt = self.capture()
            p, occ = psd(self.buf, self.n)
            best, c = self.classify(p)
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), best, c))
            rows[-1] = rows[-1][:4] + (tune_ms,) + rows[-1][5:]
        self.stream(False)
        self.report(name + "（sync_rx ms 欄 = set_frequency 耗時）", rows)

    def flow_D(self):
        rx0 = _bladerf.CHANNEL_RX(0)
        prof = {}
        for f in self.bands:
            self.dev.set_frequency(rx0, f)
            prof[f] = self.dev.get_quick_tune(rx0)
        rows = []
        for f in self.bands:
            self.dev.schedule_retune(rx0, self.dev.RETUNE_NOW, f, prof[f])
            self.stream(True)
            ts, lag, ovr, dt = self.capture()
            self.stream(False)
            p, occ = psd(self.buf, self.n)
            best, c = self.classify(p)
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), best, c))
        self.report("D  quick tune (schedule_retune NOW) 在 enable_module 之前，每頻段重啟串流", rows)
        return prof

    def flow_E(self, prof):
        rx0 = _bladerf.CHANNEL_RX(0)
        rows = []
        self.stream(True)
        for f in self.bands * 2:
            self.dev.schedule_retune(rx0, self.dev.RETUNE_NOW, f, prof[f])
            time.sleep(0.001)
            ts, lag, ovr, dt = self.capture()
            p, occ = psd(self.buf, self.n)
            best, c = self.classify(p)
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), best, c))
        self.stream(False)
        self.report("E  quick tune 在串流進行中 + 1 ms settle（stage9 流程）", rows)

    def flow_A_after_quick_tune(self):
        """normal set_frequency after fastlock was used (no reopen)"""
        rows = []
        rx0 = _bladerf.CHANNEL_RX(0)
        for f in self.bands:
            self.dev.set_frequency(rx0, f)
            self.stream(True)
            ts, lag, ovr, dt = self.capture()
            self.stream(False)
            p, occ = psd(self.buf, self.n)
            best, c = self.classify(p)
            rows.append((f, p, occ, lag, dt, ovr, self.dev.get_frequency(rx0), best, c))
        self.report("F  用過 quick tune 之後（未重開裝置）再用 set_frequency + 重啟串流", rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial", default="d8a5")
    ap.add_argument("--bands", default="2445,5174,5226,5745,5787.5,5830")
    ap.add_argument("--rate", type=float, default=76.8e6)
    ap.add_argument("--block-ms", type=float, default=15.36)
    ap.add_argument("--gain", type=int, default=50)
    ap.add_argument("--num-buffers", type=int, default=256)
    ap.add_argument("--buffer-size", type=int, default=32768)
    ap.add_argument("--num-transfers", type=int, default=32)
    ap.add_argument("--slow-s", type=float, default=0.1)
    ap.add_argument("--flows", default="ABCDEFGH")
    a = ap.parse_args()
    c = Check(a)
    rate = c.reopen()
    print(f"device {a.serial}  rate {rate/1e6:.2f} MS/s oversample SC8  block {c.n} samples/ch = {c.n/rate*1e3:.2f} ms  "
          f"buffers {a.num_buffers}x{a.buffer_size} transfers {a.num_transfers}  gain {a.gain} dB (MGC)  "
          f"buffered capacity = {a.num_buffers*a.buffer_size/2/rate*1e3:.1f} ms per channel")
    print(f"FPGA {c.dev.fpga_version}  lib {_bladerf.version()}")
    try:
        if "A" in a.flows: c.flow_A()
        if "B" in a.flows: c.flow_B(0.0, "B  set_frequency 在串流進行中（不停串流），RX_NOW")
        if "C" in a.flows: c.flow_B(a.slow_s, f"C  同 B，但每筆之間主機處理 {a.slow_s*1e3:.0f} ms（慢消費者）")
        prof = None
        if "D" in a.flows: prof = c.flow_D()
        if "E" in a.flows:
            if prof is None:
                prof = c.flow_D()
            c.flow_E(prof)
        if "F" in a.flows: c.flow_A_after_quick_tune()
        if "G" in a.flows:
            if prof is None:
                prof = c.flow_D()
            c.flow_G(prof, "G  quick tune 在串流中 + 時戳讀取（timestamp = now + 1 ms，不用 RX_NOW）", True)
        if "H" in a.flows: c.flow_G(None, "H  set_frequency 在串流中 + 時戳讀取（timestamp = now + 1 ms）", False)
    finally:
        try:
            c.stream(False)
        except Exception:
            pass
        c.close()


if __name__ == "__main__":
    sys.exit(main())
