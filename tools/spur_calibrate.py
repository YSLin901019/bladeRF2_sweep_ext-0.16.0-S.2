#!/usr/bin/env python3
"""Spur calibration of a bladeRF 2.0 sweep receiver (Python front end to
libbladeRF's bladerf_sweep_spur_cal_* API; bladeRF-cli `spurcal` is the
other front end).

    spur_calibrate.py --serial d8a5 [--channels 1,2] [--rates 61.44e6,50e6]
                      [--gains 30,40,50,60] [--reps 12] [--yes]
    spur_calibrate.py --serial d8a5 --info
    spur_calibrate.py --serial d8a5 --erase

The operator is asked to connect a 50 ohm load to each channel before it
is measured, so one load can be moved between RX1 and RX2. The expected
duration and the worst-case record size are shown first; the run is
refused when the record would not fit in the flash block.
"""
import argparse
import sys
import time

from bladerf import _bladerf


def fmt_info(i):
    if not i["present"]:
        return f"Spur calibration: none (flash block 0x{i['flash_address']:06x}, {i['bytes_capacity']} bytes free)"
    ch = {1: "RX1", 2: "RX2", 3: "RX1 + RX2"}.get(i["channel_mask"], "?")
    when = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(i["timestamp"]))
    return (f"Spur calibration: {when}{'' if i['serial_matches'] else ' (serial mismatch, ignored)'}\n"
            f"  channels {ch}; rates {', '.join(f'{r/1e6:.2f} MS/s' for r in i['rates_hz'])}; "
            f"gains {', '.join(str(g) for g in i['gains_db'])} dB\n"
            f"  {i['entries']} lines, {i['bytes_used']} of {i['bytes_capacity']} bytes at 0x{i['flash_address']:06x}, "
            f"{i['repetitions']} sweeps/point, gate {i['gate_db']:.1f} dB")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", default=None)
    ap.add_argument("--channels", default="1,2", help="1, 2 or 1,2")
    ap.add_argument("--rates", default="61.44e6", help="comma-separated sample rates, Hz")
    ap.add_argument("--gains", default="30,40,50,60", help="comma-separated RX gains, dB")
    ap.add_argument("--reps", type=int, default=12, help="sweeps averaged per point")
    ap.add_argument("--yes", action="store_true", help="do not ask for load confirmation")
    ap.add_argument("--info", action="store_true", help="show the stored calibration and exit")
    ap.add_argument("--erase", action="store_true", help="erase the stored calibration and exit")
    a = ap.parse_args()

    dev = _bladerf.BladeRF(f"*:serial={a.serial}" if a.serial else None)
    try:
        if a.info:
            print(fmt_info(dev.sweep_spur_cal_info()))
            return 0
        if a.erase:
            dev.sweep_spur_cal_erase()
            print("erased")
            return 0

        channels = [int(c) for c in a.channels.split(",")]
        rates = [int(float(r)) for r in a.rates.split(",")]
        gains = [int(g) for g in a.gains.split(",")]
        secs, worst, cap, fits = dev.sweep_spur_cal_estimate(rates, gains, len(channels), a.reps)
        print(f"plan: channels {channels}, rates {[r/1e6 for r in rates]} MS/s, gains {gains} dB, {a.reps} sweeps/point")
        print(f"estimated time {secs:.0f} s; worst-case record {worst} of {cap} bytes")
        if not fits:
            print("the record would not fit in the flash block; use fewer rates/gains", file=sys.stderr)
            return 2

        dev.set_tuning_mode(_bladerf.TuningMode.Host)
        last = {"stage": None}

        def progress(stage, frac):
            print(f"\r    {stage:6s} {frac*100:5.1f} %", end="", flush=True)

        for c in channels:
            if not a.yes:
                ans = input(f"\nConnect a 50 ohm load to RX{c} (and nothing else). Ready? [y/N] ")
                if ans.strip().lower() != "y":
                    print("aborted; nothing written")
                    return 1
            print(f"calibrating RX{c} ...")
            dev.sweep_spur_cal_run(_bladerf.CHANNEL_RX(c - 1), rates, gains, a.reps, progress)
            print()
            dev.sweep_stop()
        dev.sweep_spur_cal_store()
        print("stored:")
        print(fmt_info(dev.sweep_spur_cal_info()))
        return 0
    finally:
        try:
            dev.sweep_stop()
        except Exception:   # noqa: BLE001
            pass
        dev.close()


if __name__ == "__main__":
    sys.exit(main())
