#!/usr/bin/env python3
"""Real-time spectrum sweep viewer: runs bladerf_sweep_run() in a loop and
serves the stitched spectrum to a browser (plain HTML/JS, no extra Python
packages beyond cffi and numpy).

    python3 sweep_web.py [--serial PREFIX] [--port 8080] [--start 400e6]
                         [--stop 6e9] [--gain 50] [--channel rx1|rx2|both]

Then open http://<host>:<port>/ . The page can change the sweep range,
usable bandwidth, dwell, gain, channel(s) and LO-bin handling; every change
re-plans the sweep (about 2 s for 141 LO positions).

Requires a bladeRF 2.0 with the 'sweep' FPGA revision loaded.
"""
import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from bladerf import _bladerf

HERE = os.path.dirname(os.path.abspath(__file__))

CHANNELS = {"rx1": (0, False), "rx2": (1, False), "both": (0, True)}


class SweepWorker(threading.Thread):
    """Owns the device: plans, runs sweeps continuously and keeps the
    latest result for the HTTP side."""

    def __init__(self, serial, cfg):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.cfg = dict(cfg)
        self.pending = None      # new configuration requested by the UI
        self.running = True
        self.paused = False
        self.serial = serial
        self.dev = None
        self.plan = None
        self.result = None
        self.power = None        # numpy view of the result buffer
        self.latest = None       # (freqs, planes dict, info dict)
        self.max_hold = None
        self.error = None
        self.rate_hist = []
        self.stats = {}

    # device side -----------------------------------------------------
    def _open(self):
        ident = f"*:serial={self.serial}" if self.serial else None
        self.dev = _bladerf.BladeRF(ident)
        self.dev.set_tuning_mode(_bladerf.TuningMode.Host)

    def _apply_gain(self, cfg):
        chans = [cfg["ch_index"]] + ([1] if cfg["rx_both"] else [])
        for c in chans:
            ch = _bladerf.CHANNEL_RX(c)
            self.dev.set_gain_mode(ch, _bladerf.GainMode.Manual)
            self.dev.set_gain(ch, int(cfg["gain"]))

    def _plan(self, cfg):
        self.dev.sweep_stop()
        self._apply_gain(cfg)
        self.dev.sweep_set_timing_policy(int(cfg.get("settle_us", 0)), 0)
        ch = _bladerf.CHANNEL_RX(cfg["ch_index"])
        filt = self.dev.SWEEP_SPUR_ALL
        if cfg.get("keep_lo"):
            filt &= ~self.dev.SWEEP_SPUR_LO
        if cfg.get("keep_clock"):
            filt &= ~self.dev.SWEEP_SPUR_CLOCK
        if cfg.get("no_cal"):
            filt &= ~self.dev.SWEEP_SPUR_CAL
        plan = self.dev.sweep_plan(
            ch, cfg["start_hz"], cfg["stop_hz"], cfg["rate_hz"], cfg["bw_hz"],
            cfg["dwell_ns"], 1024, None, cfg["rx_both"],
            filt if filt else self.dev.SWEEP_SPUR_NONE,
            int(cfg.get("lo_bins", 0)), int(cfg.get("clock_bins", 0)),
            smooth_edges=not cfg.get("keep_edges"))
        try:
            self.cal_info = self.dev.sweep_spur_cal_info()
        except Exception:   # noqa: BLE001
            self.cal_info = {"present": False}
        res, buf = self.dev.sweep_alloc_result(plan)
        self.plan, self.result = plan, res
        self.power = np.frombuffer(buf, dtype=np.float32)
        self.ch = ch
        self.max_hold = None
        self.rate_hist = []

    def plan_info(self):
        p = self.plan
        if p is None:
            return {}
        return {
            "steps": p.step_count, "bin_hz": p.bin_width_hz, "bins": p.output_bin_count,
            "usable_bins": p.usable_bins, "frames": p.fft_frames_per_step,
            "dwell_ns": p.actual_dwell_time_ns, "channels": p.channel_count,
            "start_hz": p.output_start_freq_hz, "rate_hz": p.actual_sample_rate_hz,
            "rf_bw_hz": p.actual_rx_rf_bandwidth_hz,
        }

    def run(self):
        try:
            self._open()
            self._plan(self.cfg)
        except Exception as e:   # noqa: BLE001 - report to the UI
            self.error = f"open/plan failed: {e}"
            return
        while self.running:
            if self.pending is not None:
                with self.lock:
                    cfg, self.pending = self.pending, None
                try:
                    self._plan(cfg)
                    self.cfg = cfg
                    self.error = None
                except Exception as e:   # noqa: BLE001
                    self.error = f"plan failed: {e}"
                    time.sleep(0.5)
                    continue
            if self.paused:
                time.sleep(0.05)
                continue
            t0 = time.monotonic()
            try:
                self.dev.sweep_run(self.ch, self.plan, self.result, 3000)
            except Exception as e:   # noqa: BLE001
                self.error = f"sweep_run: {e}"
                time.sleep(0.2)
                continue
            dt = time.monotonic() - t0
            self._publish(dt)

    def _publish(self, dt):
        p, r = self.plan, self.result
        b = p.output_bin_count
        planes = self.power[: r.power_count_values].reshape(p.channel_count, 2, b) \
            if r.power_count_values else None
        if planes is None:
            return
        snap = planes.copy()
        with self.lock:
            if self.max_hold is None or self.max_hold.shape != snap.shape:
                self.max_hold = snap.copy()
            else:
                np.maximum(self.max_hold, snap, out=self.max_hold)
            self.rate_hist = (self.rate_hist + [dt])[-20:]
            try:
                st = self.dev.sweep_get_stream_stats()
                self.stats = {k: getattr(st, k) for k in (
                    "frames_received", "frames_corrupt", "resyncs", "steps_missing",
                    "dwells_restarted", "fft_overflows", "bytes_received")}
            except Exception:   # noqa: BLE001
                pass
            self.latest = {
                "planes": snap, "seq": r.sequence, "flags": r.status_flags,
                "steps": r.completed_steps, "latency_ms": dt * 1e3, "t": time.time(),
            }

    def request(self, cfg):
        with self.lock:
            self.pending = cfg

    def stop(self):
        self.running = False
        try:
            if self.dev is not None:
                self.dev.sweep_stop()
                self.dev.close()
        except Exception:   # noqa: BLE001
            pass


def decimate(x, points):
    """Max-hold decimation to `points` buckets so narrow peaks survive on a
    display narrower than the bin count; also returns the bucket means."""
    n = x.shape[-1]
    if n <= points:
        return x, x
    edges = np.linspace(0, n, points + 1).astype(int)
    mx = np.empty(points, dtype=np.float32)
    mean = np.empty(points, dtype=np.float32)
    for i in range(points):
        seg = x[edges[i]:edges[i + 1]]
        mx[i] = seg.max() if seg.size else np.nan
        mean[i] = seg.mean() if seg.size else np.nan
    return mx, mean


def make_handler(worker):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, obj, code=200):
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == "/":
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif u.path == "/api/status":
                with worker.lock:
                    lat = worker.latest
                    hist = list(worker.rate_hist)
                    stats = dict(worker.stats)
                self._json({
                    "config": worker.cfg, "plan": worker.plan_info(), "error": worker.error,
                    "cal": getattr(worker, "cal_info", {"present": False}),
                    "paused": worker.paused,
                    "seq": lat["seq"] if lat else 0,
                    "flags": lat["flags"] if lat else 0,
                    "steps": lat["steps"] if lat else 0,
                    "latency_ms": lat["latency_ms"] if lat else None,
                    "sweeps_per_s": (len(hist) / sum(hist)) if hist else None,
                    "stats": stats,
                })
            elif u.path == "/api/spectrum":
                q = parse_qs(u.query)
                points = int(q.get("points", ["1500"])[0])
                points = max(100, min(points, 20000))
                with worker.lock:
                    lat = worker.latest
                    mh = worker.max_hold
                    p = worker.plan
                if lat is None or p is None:
                    self._json({"ready": False})
                    return
                planes = lat["planes"]
                chans, nplanes, b = planes.shape
                out = {"ready": True, "seq": lat["seq"], "flags": lat["flags"],
                       "start_hz": p.output_start_freq_hz, "bin_hz": p.bin_width_hz,
                       "bins": b, "points": min(points, b), "channels": chans,
                       "traces": {}}
                for c in range(chans):
                    avg_mx, avg_mean = decimate(planes[c, 0], points)
                    max_mx, _ = decimate(planes[c, 1], points)
                    hold_mx, _ = decimate(mh[c, 1], points) if mh is not None else (max_mx, None)
                    out["traces"][str(c)] = {
                        "avg": np.round(avg_mean, 1).tolist(),
                        "avg_peak": np.round(avg_mx, 1).tolist(),
                        "max": np.round(max_mx, 1).tolist(),
                        "hold": np.round(hold_mx, 1).tolist(),
                    }
                self._json(out)
            else:
                self.send_error(404)

        def do_POST(self):
            u = urlparse(self.path)
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if u.path == "/api/config":
                cfg = dict(worker.cfg)
                for k in ("start_hz", "stop_hz", "rate_hz", "bw_hz", "dwell_ns",
                          "gain", "settle_us", "lo_bins", "clock_bins"):
                    if k in body:
                        cfg[k] = int(float(body[k]))
                if "channel" in body and body["channel"] in CHANNELS:
                    cfg["channel"] = body["channel"]
                    cfg["ch_index"], cfg["rx_both"] = CHANNELS[body["channel"]]
                if "keep_lo" in body:
                    cfg["keep_lo"] = bool(body["keep_lo"])
                if "keep_clock" in body:
                    cfg["keep_clock"] = bool(body["keep_clock"])
                if "no_cal" in body:
                    cfg["no_cal"] = bool(body["no_cal"])
                if "keep_edges" in body:
                    cfg["keep_edges"] = bool(body["keep_edges"])
                worker.request(cfg)
                self._json({"ok": True, "config": cfg})
            elif u.path == "/api/pause":
                worker.paused = bool(body.get("paused", not worker.paused))
                self._json({"ok": True, "paused": worker.paused})
            elif u.path == "/api/reset_hold":
                with worker.lock:
                    worker.max_hold = None
                self._json({"ok": True})
            else:
                self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", default=None)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--start", type=float, default=400e6)
    ap.add_argument("--stop", type=float, default=6e9)
    ap.add_argument("--rate", type=float, default=61.44e6)
    ap.add_argument("--bw", type=float, default=40e6, help="usable bandwidth per step")
    ap.add_argument("--dwell-ns", type=int, default=100000)
    ap.add_argument("--gain", type=int, default=50)
    ap.add_argument("--channel", choices=sorted(CHANNELS), default="rx1")
    ap.add_argument("--keep-lo", action="store_true", help="do not replace the LO bins")
    ap.add_argument("--lo-bins", type=int, default=0, help="half-width of the replaced LO region (0 = 1)")
    ap.add_argument("--keep-clock", action="store_true", help="do not replace the sample-clock harmonic bins")
    ap.add_argument("--clock-bins", type=int, default=0, help="half-width around each clock harmonic (0 = 1)")
    ap.add_argument("--no-cal", action="store_true", help="ignore the spur calibration stored in flash")
    ap.add_argument("--keep-edges", action="store_true", help="do not flatten the per-tile response (raw tile edges)")
    ap.add_argument("--settle-us", type=int, default=0, help="0 = library default (400)")
    a = ap.parse_args()

    ch_index, rx_both = CHANNELS[a.channel]
    cfg = {"start_hz": int(a.start), "stop_hz": int(a.stop), "rate_hz": int(a.rate),
           "bw_hz": int(a.bw), "dwell_ns": a.dwell_ns, "gain": a.gain,
           "channel": a.channel, "ch_index": ch_index, "rx_both": rx_both,
           "keep_lo": a.keep_lo, "settle_us": a.settle_us, "lo_bins": a.lo_bins,
           "keep_clock": a.keep_clock, "clock_bins": a.clock_bins, "no_cal": a.no_cal,
           "keep_edges": a.keep_edges}
    worker = SweepWorker(a.serial, cfg)
    worker.start()
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(worker))
    print(f"sweep_web: http://{a.host}:{a.port}/  (Ctrl-C to stop)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        worker.stop()
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
