#!/usr/bin/env python3
"""Stage 9 acceptance — continuous IQ + sweep stability test on the sweep FPGA image.

One round =
  1. IQ_test : both RX channels, OVERSAMPLE feature, 76.8 MS/s, BLADERF_FORMAT_SC8_Q7_META;
               quick-tune round robin over the 5 bands (915 -> 1575.42 -> 2437 -> 3500 -> 5800 MHz
               -> 915 ...): one --block-ms capture (default 15.36 ms = 1 179 648 samples per
               channel) per band, switched with bladerf_schedule_retune(RETUNE_NOW) and a
               quick-tune profile, for --iq-minutes; every capture is checked for overrun
               status, errors and sample sanity (stuck / all-zero / clipped);
  2. sweep   : RX1+RX2 400 MHz–6 GHz sweeps for --sweep-minutes; every sweep is checked for
               status flags and sequence continuity.
--rounds N rounds are run back to back (0 = until Ctrl-C). The device is closed and
reopened between phases; on any error the phase is marked failed, the board is reset
(bladerf_device_reset) and the test continues with the next phase.

    ./run.sh "cd /workspace && PYTHONPATH=bladeRF/host/libraries/libbladeRF_bindings/python \\
      python3 tools/stage9_stability.py --serial d8a5 --rounds 6 --out results/stage9/stability.jsonl"

Pass criteria per phase (exit code 0 only if every phase of every round passes):
  IQ   : no sync_rx errors, 0 overruns, captured time >= --min-duty of elapsed time,
         no stuck channel (RMS > 0, < 90 % zero samples), < 1 % clipped, in every band
  sweep: >= --min-clean of sweeps clean (no status flags other than SPUR_CAL_APPLIED),
         0 sequence gaps, no exceptions
"""
import argparse
import json
import os
import sys
import threading
import time

import numpy as np

from bladerf import _bladerf


def get_rx_timestamp(dev):
    """bladerf_get_timestamp(BLADERF_RX): FPGA sample counter (per-channel samples)"""
    p = _bladerf.ffi.new("uint64_t *")
    _bladerf._check_error(_bladerf.libbladeRF.bladerf_get_timestamp(dev.dev[0], 0, p))
    return int(p[0])

META_FLAG_RX_NOW = 1 << 31
META_STATUS_OVERRUN = 1 << 0
FLAGS = ["NO_SPECTRUM", "LATE", "UNLOCKED", "MISSING_STEPS", "CORRUPT", "FFT_OVERFLOW", "DWELL_RESTARTED", "SPUR_CAL_APPLIED"]


def rss_mb():
    with open("/proc/self/statm") as f:
        return int(f.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1e6


class Stability:
    def __init__(self, a):
        self.a = a
        self.dev = None
        self.ident = f"*:serial={a.serial}"
        self.fo = open(a.out, "a")
        self.lock = threading.Lock()
        self.t_start = time.time()
        self.round_times = []                     # measured seconds per completed round
        self.state = {"round": 0, "phase": "-"}
        self.stop_status = threading.Event()
        self.status_thread = None

    # ------------------------------------------------------------ console
    @staticmethod
    def hms(sec):
        sec = max(0, int(sec))
        return f"{sec // 3600:02d}:{(sec % 3600) // 60:02d}:{sec % 60:02d}"

    def status_line(self):
        a = self.a
        elapsed = time.time() - self.t_start
        planned = (a.iq_minutes + a.sweep_minutes) * 60 + 2 * 3 + len(a.bands) * 0.3   # phase reopen + profile setup
        per_round = sum(self.round_times) / len(self.round_times) if self.round_times else planned
        if a.rounds == 0:
            remaining = "∞"
        else:
            done = len(self.round_times)
            t_round_start = self.t_start + sum(self.round_times)
            in_round = max(0.0, time.time() - t_round_start)
            remaining = self.hms(max(0.0, (a.rounds - done) * per_round - in_round))
        total = a.rounds if a.rounds else "∞"
        return (f"⏱ 已測試 {self.hms(elapsed)} / 預估剩餘 {remaining}  "
                f"[第 {self.state['round']}/{total} 輪 {self.state['phase']}]")

    def _status_loop(self):
        while not self.stop_status.wait(2.0):
            with self.lock:
                sys.stdout.write("\r" + self.status_line() + "   ")
                sys.stdout.flush()

    def say(self, line):
        """print a normal line; the status line is redrawn underneath it"""
        with self.lock:
            sys.stdout.write("\r" + " " * 110 + "\r" + line + "\n" + self.status_line() + "   ")
            sys.stdout.flush()

    # ------------------------------------------------------------ helpers
    def log(self, **rec):
        rec["time"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        self.fo.write(json.dumps(rec) + "\n")
        self.fo.flush()

    def open(self):
        self.dev = _bladerf.BladeRF(self.ident)
        self.dev.set_tuning_mode(_bladerf.TuningMode.Host)
        for c in (0, 1):
            ch = _bladerf.CHANNEL_RX(c)
            self.dev.set_gain_mode(ch, _bladerf.GainMode.Manual)
            self.dev.set_gain(ch, self.a.gain)

    def close(self):
        if self.dev is not None:
            try:
                self.dev.sweep_stop()
            except Exception:   # noqa: BLE001
                pass
            try:
                self.dev.close()
            except Exception:   # noqa: BLE001
                pass
            self.dev = None

    def reset_board(self):
        """FX3 reset: the board re-enumerates and reloads the FPGA from flash."""
        try:
            if self.dev is None:
                self.open()
            self.dev.device_reset()
        except Exception:   # noqa: BLE001
            pass
        self.dev = None
        time.sleep(10)
        for _ in range(12):
            try:
                self.open()
                return True
            except Exception:   # noqa: BLE001
                time.sleep(5)
        return False

    # ------------------------------------------------------------ phase 1: IQ
    def iq_phase(self, round_no):
        """Quick-tune round robin: 915 → 1575.42 → 2437 → 3500 → 5800 MHz → 915 …, one
        --block-ms capture per band, for --iq-minutes. Each band is tuned once normally
        and snapshotted with bladerf_get_quick_tune(); afterwards every switch is a
        bladerf_schedule_retune(RETUNE_NOW) with that profile (AD9361 Fastlock via the
        Nios), followed by a timestamped read starting --settle-us after the retune
        (meta.timestamp = bladerf_get_timestamp(RX) + settle; RX_NOW would return the
        oldest buffered samples, i.e. the previous band)."""
        a = self.a
        rx0, rx1 = _bladerf.CHANNEL_RX(0), _bladerf.CHANNEL_RX(1)
        n_per_ch = a.block
        n_total = n_per_ch * 2
        buf = bytearray(n_total * 2)                    # SC8: 1 byte I + 1 byte Q
        meta = _bladerf.ffi.new("struct bladerf_metadata *")
        res = {"phase": "iq", "round": round_no, "rate_hz": a.rate, "block_samples_per_ch": n_per_ch,
               "block_ms": a.block_ms, "settle_us": a.settle_us, "bands": [], "ok": True, "errors": []}

        self.dev.enable_feature(_bladerf.Feature.Oversample, True)
        res["rate_actual_hz"] = int(self.dev.set_sample_rate(rx0, int(a.rate)))
        # quick-tune profiles (RX1/RX2 share the LO: tuning RX(0) tunes both)
        profiles = []
        t0 = time.time()
        for f in a.bands:
            self.dev.set_frequency(rx0, int(f))
            profiles.append(self.dev.get_quick_tune(rx0))
        res["profile_setup_ms"] = (time.time() - t0) * 1000
        self.dev.schedule_retune(rx0, self.dev.RETUNE_NOW, int(a.bands[0]), profiles[0])
        self.dev.sync_config(_bladerf.ChannelLayout.RX_X2, _bladerf.Format.SC8_Q7_META, 128, 32768, 32, 3000)
        self.dev.enable_module(rx0, True)
        self.dev.enable_module(rx1, True)

        nb = len(a.bands)
        settle_samples = int(a.settle_us * 1e-6 * a.rate)
        st = [{"freq_hz": f, "calls": 0, "overruns": 0, "errors": 0, "time_past": 0, "retune_ms": 0.0, "sq": np.zeros(2),
               "peak": np.zeros(2), "zeros": np.zeros(2), "clip": np.zeros(2), "nstat": 0} for f in a.bands]
        t_phase = time.time()
        iq_seconds = a.iq_minutes * 60
        t_end = t_phase + iq_seconds
        next_step = 1                                    # progress is printed every 0.5 %
        per_capture_est = a.block_ms / 1000 + a.settle_us / 1e6 + 0.001
        sets_planned = int(iq_seconds / (nb * per_capture_est))
        k = 0
        total_calls = 0
        try:
            while time.time() < t_end:
                bi = k % nb
                k += 1
                b = st[bi]
                f = a.bands[bi]
                t_r = time.time()
                self.dev.schedule_retune(rx0, self.dev.RETUNE_NOW, int(f), profiles[bi])
                b["retune_ms"] += (time.time() - t_r) * 1000
                # timestamped read: samples starting --settle-us after the retune. libbladeRF
                # drops the buffered backlog up to that timestamp, so (unlike RX_NOW, which
                # returns the oldest buffered samples) every capture belongs to its own band.
                try:
                    target = get_rx_timestamp(self.dev) + settle_samples
                    meta.flags = 0
                    meta.timestamp = target
                    meta.status = 0
                    try:
                        self.dev.sync_rx(buf, n_total, 3000, meta)
                    except _bladerf.TimePastError:
                        # target fell inside an overrun gap: retry once with a fresh target
                        b["time_past"] += 1
                        meta.flags = 0
                        meta.timestamp = get_rx_timestamp(self.dev) + settle_samples
                        meta.status = 0
                        self.dev.sync_rx(buf, n_total, 3000, meta)
                except Exception as e:   # noqa: BLE001
                    b["errors"] += 1
                    res["errors"].append(f"band {f/1e6:.2f} MHz sync_rx: {e}")
                    if sum(x["errors"] for x in st) >= 3:
                        raise
                    continue
                b["calls"] += 1
                total_calls += 1
                if meta.status & META_STATUS_OVERRUN:
                    b["overruns"] += 1
                if b["calls"] % 4 == 1:                # sample sanity: first 64 k pairs of every 4th capture
                    x = np.frombuffer(buf, dtype=np.int8, count=65536 * 4).reshape(-1, 4).astype(np.float32)
                    for c in (0, 1):
                        i, q = x[:, 2 * c], x[:, 2 * c + 1]
                        b["sq"][c] += np.mean(i * i + q * q)
                        b["peak"][c] = max(b["peak"][c], np.abs(i).max(), np.abs(q).max())
                        b["zeros"][c] += np.mean((i == 0) & (q == 0))
                        b["clip"][c] += np.mean((np.abs(i) >= 127) | (np.abs(q) >= 127))
                    b["nstat"] += 1
                el = time.time() - t_phase
                if el * 200 / iq_seconds >= next_step:
                    next_step = int(el * 200 / iq_seconds) + 1
                    sets_done = total_calls // nb
                    sets_expected = int(sets_done + (sets_done / el) * max(0.0, iq_seconds - el)) if el > 0 and sets_done else sets_planned
                    self.say(f"  IQ 進度 {min(100.0, el*100/iq_seconds):5.1f}%：已收 {sets_done} 組多頻段 IQ / 預計 {sets_expected} 組"
                             f"（每組 {nb} 頻段 × 1 筆 {a.block_ms:.2f} ms），overrun {sum(x['overruns'] for x in st)}，"
                             f"錯誤 {sum(x['errors'] for x in st)}")
        finally:
            try:
                self.dev.enable_module(rx0, False)
                self.dev.enable_module(rx1, False)
                self.dev.enable_feature(_bladerf.Feature.Oversample, False)
            except Exception:   # noqa: BLE001
                pass
        elapsed = time.time() - t_phase
        for b in st:
            n = max(b["nstat"], 1)
            out = {"freq_hz": b["freq_hz"], "calls": b["calls"], "captured_s": b["calls"] * a.block_ms / 1000,
                   "overruns": b["overruns"], "errors": b["errors"], "time_past": b["time_past"],
                   "retune_ms_mean": b["retune_ms"] / max(b["calls"], 1),
                   "ch": [{"rms": float(np.sqrt(b["sq"][c] / n)), "peak": float(b["peak"][c]),
                           "zero_pct": float(100 * b["zeros"][c] / n), "clip_pct": float(100 * b["clip"][c] / n)} for c in (0, 1)]}
            out["ok"] = (b["errors"] == 0 and b["overruns"] == 0 and b["calls"] > 0
                         and all(ch["rms"] > 0 and ch["zero_pct"] < 90 and ch["clip_pct"] < 1 for ch in out["ch"]))
            res["bands"].append(out)
            res["ok"] &= out["ok"]
            self.say(f"  IQ {out['freq_hz']/1e6:8.2f} MHz  收 {out['calls']:5d} 筆 × {a.block_ms:.3f} ms = {out['captured_s']:6.2f} s  "
                     f"quick tune {out['retune_ms_mean']:.2f} ms/次  overrun {out['overruns']} 錯誤 {out['errors']} 時戳重試 {out['time_past']}  "
                     f"rms {out['ch'][0]['rms']:.1f}/{out['ch'][1]['rms']:.1f} peak {out['ch'][0]['peak']:.0f}/{out['ch'][1]['peak']:.0f}  "
                     f"{'ok' if out['ok'] else 'FAIL'}")
        res["seconds"] = elapsed
        res["iq_blocks_total"] = total_calls
        res["iq_captured_s"] = total_calls * a.block_ms / 1000
        res["duty"] = res["iq_captured_s"] / elapsed if elapsed > 0 else 0
        res["overruns"] = sum(b["overruns"] for b in res["bands"])
        if res["duty"] < a.min_duty:
            res["ok"] = False
            res["errors"].append(f"duty {res['duty']*100:.1f}% < {a.min_duty*100:.0f}%")
        self.say(f"  IQ 小計：{total_calls} 筆 IQ（每筆 {n_per_ch} 樣本/通道 = {a.block_ms:.3f} ms），有效 {res['iq_captured_s']:.1f} s / "
                 f"{elapsed:.0f} s（{res['duty']*100:.1f}%），{k} 次 quick tune，overrun {res['overruns']}  {'ok' if res['ok'] else 'FAIL'}")
        return res

    # ------------------------------------------------------------ phase 2: sweep
    def sweep_phase(self, round_no):
        a = self.a
        rx0 = _bladerf.CHANNEL_RX(0)
        res = {"phase": "sweep", "round": round_no, "sweeps": 0, "clean": 0, "seq_gaps": 0,
               "flags": {k: 0 for k in FLAGS}, "ok": True, "errors": [], "latency_ms": {}}
        plan = self.dev.sweep_plan(rx0, a.start, a.stop, rx_both=True)
        r, buf = self.dev.sweep_alloc_result(plan)
        res["steps"] = int(plan.step_count)
        res["bins"] = int(plan.output_bin_count)
        last_seq = None
        lat = []
        t_phase = time.time()
        sweep_seconds = a.sweep_minutes * 60
        t_end = t_phase + sweep_seconds
        next_step = 1                                    # progress is printed every 0.5 %
        try:
            while time.time() < t_end:
                t0 = time.time()
                self.dev.sweep_run(rx0, plan, r, 3000)
                lat.append((time.time() - t0) * 1000)
                res["sweeps"] += 1
                flags = int(r.status_flags)
                for i, k in enumerate(FLAGS):
                    if flags & (1 << i):
                        res["flags"][k] += 1
                if flags & ~(1 << 7) == 0:
                    res["clean"] += 1
                seq = int(r.sequence)
                if last_seq is not None and seq != last_seq + 1:
                    res["seq_gaps"] += 1
                last_seq = seq
                el = time.time() - t_phase
                if el * 200 / sweep_seconds >= next_step:
                    next_step = int(el * 200 / sweep_seconds) + 1
                    expected = int(res["sweeps"] + (res["sweeps"] / el) * max(0.0, sweep_seconds - el))
                    la = np.array(lat[-600:])
                    self.say(f"  sweep 進度 {min(100.0, el*100/sweep_seconds):5.1f}%：已收 {res['sweeps']} 筆 sweep / 預計 {expected} 筆，"
                             f"clean {res['clean']}，每筆 p50 {np.percentile(la,50):.1f} ms（最短 {la.min():.1f} 最長 {la.max():.1f}）")
        finally:
            try:
                st = self.dev.sweep_get_stream_stats()
                res["stream_stats"] = st if isinstance(st, dict) else {
                    k: int(getattr(st, k)) for k in ("frames_received", "frames_corrupt", "resyncs", "steps_missing",
                                                     "steps_duplicate", "fft_overflows", "sync_timeouts") if hasattr(st, k)}
            except Exception:   # noqa: BLE001
                pass
            try:
                self.dev.sweep_stop()
            except Exception:   # noqa: BLE001
                pass
        if lat:
            la = np.array(lat)
            res["latency_ms"] = {"min": float(la.min()), "mean": float(la.mean()), "p50": float(np.percentile(la, 50)),
                                 "p95": float(np.percentile(la, 95)), "max": float(la.max())}
            res["sweep_durations_ms"] = [round(float(x), 1) for x in lat]
            res["sweeps_per_s"] = len(lat) / (sum(lat) / 1000)
        res["clean_ratio"] = res["clean"] / res["sweeps"] if res["sweeps"] else 0
        res["ok"] = res["sweeps"] > 0 and res["clean_ratio"] >= a.min_clean and res["seq_gaps"] == 0
        lm = res["latency_ms"]
        self.say(f"  sweep 小計：收 {res['sweeps']} 筆 sweep（每筆 {res['steps']} 步 / {res['bins']} bins；"
              f"時間 p50 {lm.get('p50', 0):.1f} ms，最短 {lm.get('min', 0):.1f}，最長 {lm.get('max', 0):.1f}），"
              f"clean {res['clean']}/{res['sweeps']}（{res['clean_ratio']*100:.2f}%），{res.get('sweeps_per_s', 0):.1f} sweeps/s，"
              f"序號缺口 {res['seq_gaps']}，flags { {k: v for k, v in res['flags'].items() if v} }  {'ok' if res['ok'] else 'FAIL'}")
        return res

    # ------------------------------------------------------------ driver
    def run_phase(self, name, fn, round_no):
        try:
            if self.dev is None:
                self.open()
            res = fn(round_no)
        except Exception as e:   # noqa: BLE001
            res = {"phase": name, "round": round_no, "ok": False, "errors": [f"exception: {e}"]}
            self.say(f"  {name}: exception {e} -> resetting board")
            self.close()
            if not self.reset_board():
                res["errors"].append("board did not come back after reset")
        res["rss_mb"] = rss_mb()
        try:
            res["rfic_temp_c"] = self.dev.get_rfic_temperature() if self.dev else None
        except Exception:   # noqa: BLE001
            res["rfic_temp_c"] = None
        self.log(**res)
        self.close()          # fresh open for the next phase
        return res

    def intro(self):
        a = self.a
        block_ms = a.block / a.rate * 1000
        bands = " / ".join(f"{f/1e6:g}" for f in a.bands)
        print("=" * 78)
        print(f"Stage 9 穩定性測試  裝置 {a.serial}  共 {a.rounds if a.rounds else '∞'} 輪  紀錄 {a.out}")
        print("測試流程：每輪 = IQ_test + sweep")
        print(f"  IQ_test：雙 RX（RX1+RX2）OVERSAMPLE 超頻 {a.rate/1e6:g} MS/s/通道、格式 SC8_Q7_META、gain {a.gain} dB；")
        print(f"           以 quick tune（AD9361 Fastlock）快速輪切 {len(a.bands)} 個頻段：{bands} MHz → 再回到第一個，連續 {a.iq_minutes:g} 分鐘")
        print(f"           每個頻段每次收 1 筆 IQ = {a.block} 樣本/通道 = {block_ms:.3f} ms；換頻後等待 {a.settle_us:g} µs 再收；")
        print(f"           1 組多頻段 IQ = {len(a.bands)} 個頻段各 1 筆；預估每秒約 {1000/(block_ms + a.settle_us/1000 + 1)/len(a.bands):.1f} 組、共約 {int(a.iq_minutes*60*1000/(block_ms + a.settle_us/1000 + 1)/len(a.bands))} 組")
        print(f"           進度每 0.5% 記錄一行：已收幾組 / 預計幾組（sweep 階段同樣：已收幾筆 / 預計幾筆）")
        print(f"           檢查：每筆 overrun（串流內遺失）、sync_rx 錯誤、有效接收比例 ≥ {a.min_duty*100:g}%、樣本不可卡死/全零/削波")
        print(f"  sweep  ：RX1+RX2 {a.start/1e6:g}–{a.stop/1e6:g} MHz 連續掃頻 {a.sweep_minutes:g} 分鐘（每筆 sweep = 一次完整掃描，約 115–135 ms）")
        print(f"           檢查：status flags（≥ {a.min_clean*100:g}% clean）、sweep 序號連續")
        print("  每個階段之間重新開啟裝置；發生例外時 device_reset 後繼續；全部輪次通過才回傳 0")
        print("=" * 78, flush=True)

    def run(self):
        a = self.a
        self.intro()
        self.log(event="start", args=vars(a), block_ms=a.block / a.rate * 1000)
        rounds = []
        n = 0
        t_start = self.t_start = time.time()
        self.status_thread = threading.Thread(target=self._status_loop, daemon=True)
        self.status_thread.start()
        try:
            while a.rounds == 0 or n < a.rounds:
                n += 1
                t_round = time.time()
                self.state = {"round": n, "phase": "IQ_test"}
                self.say(f"=== round {n}{'' if a.rounds == 0 else f'/{a.rounds}'}  {time.strftime('%H:%M:%S')}")
                iq = self.run_phase("iq", self.iq_phase, n)
                self.state = {"round": n, "phase": "sweep"}
                sw = self.run_phase("sweep", self.sweep_phase, n)
                ok = iq["ok"] and sw["ok"]
                self.round_times.append(time.time() - t_round)
                rounds.append({"round": n, "ok": ok, "iq_ok": iq["ok"], "sweep_ok": sw["ok"]})
                self.log(event="round", round=n, ok=ok, iq_ok=iq["ok"], sweep_ok=sw["ok"],
                         elapsed_s=int(time.time() - t_start), round_s=round(self.round_times[-1], 1), rss_mb=rss_mb())
                self.say(f"=== round {n}: {'PASS' if ok else 'FAIL'}  (IQ {'ok' if iq['ok'] else 'FAIL'}, sweep {'ok' if sw['ok'] else 'FAIL'})"
                         f"  本輪 {self.hms(self.round_times[-1])}  累計 {self.hms(time.time()-t_start)}  rss {rss_mb():.1f} MB")
        except KeyboardInterrupt:
            self.say("interrupted")
        finally:
            self.stop_status.set()
            self.close()
            with self.lock:
                sys.stdout.write("\r" + " " * 110 + "\r")
                sys.stdout.flush()
        passed = sum(1 for r in rounds if r["ok"])
        summary = {"event": "end", "rounds": len(rounds), "passed": passed, "failed": len(rounds) - passed,
                   "hours": (time.time() - t_start) / 3600}
        self.log(**summary)
        print("summary:", json.dumps(summary), flush=True)
        return 0 if rounds and passed == len(rounds) else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", default="d8a5")
    ap.add_argument("--rounds", type=int, default=1, help="number of rounds (0 = until Ctrl-C)")
    ap.add_argument("--iq-minutes", type=float, default=5.0)
    ap.add_argument("--sweep-minutes", type=float, default=5.0)
    ap.add_argument("--rate", type=float, default=76.8e6, help="IQ sample rate per channel (oversample mode)")
    ap.add_argument("--bands", default="915e6,1575.42e6,2437e6,3500e6,5800e6", help="5 centre frequencies, Hz")
    ap.add_argument("--settle-us", type=float, default=1000.0, help="wait after each quick tune before the capture")
    ap.add_argument("--block-ms", type=float, default=15.36, help="length of one IQ capture (per sync_rx call), ms")
    ap.add_argument("--block", type=int, default=0, help="samples per channel per capture (0 = derived from --block-ms)")
    ap.add_argument("--gain", type=int, default=50)
    ap.add_argument("--start", type=float, default=400e6)
    ap.add_argument("--stop", type=float, default=6e9)
    ap.add_argument("--min-duty", type=float, default=0.80, help="IQ pass: captured time / elapsed time")
    ap.add_argument("--min-clean", type=float, default=0.99, help="sweep pass: fraction of clean sweeps")
    ap.add_argument("--out", default="results/stage9/stability.jsonl")
    a = ap.parse_args()
    a.bands = [float(x) for x in a.bands.split(",")]
    if a.block <= 0:
        a.block = int(round(a.rate * a.block_ms / 1000.0 / 2.0)) * 2   # even: X2 timestamps advance per sample pair
    a.block_ms = a.block / a.rate * 1000.0
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    return Stability(a).run()


if __name__ == "__main__":
    sys.exit(main())
