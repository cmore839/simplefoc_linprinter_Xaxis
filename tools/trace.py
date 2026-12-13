#!/usr/bin/env python3
"""Capture and plot a control-loop trace from the X axis board.

  pip install pyserial matplotlib numpy
  python tools/trace.py --port /dev/ttyACM0            # arm, then run a move in Klipper
  python tools/trace.py --port COM5 --now              # record immediately (standstill buzz)
  python tools/trace.py --port COM5 --decim 4          # 4x longer window, 4x coarser
  python tools/trace.py --file trace.csv               # re-plot a saved capture
"""
import argparse
import sys
import time

import numpy as np
import matplotlib.pyplot as plt


def capture(port, now, decim, out):
    import serial
    s = serial.Serial(port, 115200, timeout=0.5)
    time.sleep(0.2)
    s.reset_input_buffer()
    if decim:
        s.write(f"d{decim}\n".encode())
    s.write(b"T" if now else b"t")
    print("armed - start a move in Klipper" if not now else "recording...")
    lines, started = [], False
    while True:
        line = s.readline().decode(errors="replace").strip()
        if not line:
            continue
        if line.startswith("t_us,"):
            started = True
            print("receiving...")
        if started:
            if line == "trace end":
                break
            lines.append(line)
        else:
            print(line)
    with open(out, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"saved {len(lines) - 1} samples to {out}")


def plot(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    t = (d["t_us"] - d["t_us"][0]) / 1000.0  # ms
    err_um = (d["target_mm"] - d["pos_mm"]) * 1000

    dt = np.median(np.diff(d["t_us"])) * 1e-6
    print(f"sample period {dt * 1e6:.1f} us, window {t[-1]:.1f} ms")
    print(f"following error: max |e| = {np.abs(err_um).max():.1f} um, rms = {np.sqrt(np.mean(err_um**2)):.1f} um")

    # Feed-forward ripple: what's left after removing a ~5 ms moving average.
    n = max(3, int(0.005 / dt))
    ff = d["ff_vel_mms"]
    ff_smooth = np.convolve(ff, np.ones(n) / n, mode="same")
    ripple = (ff - ff_smooth)[n:-n]
    if ripple.size:
        print(f"ff ripple: {np.ptp(ripple):.1f} mm/s p-p, {ripple.std():.1f} mm/s rms")

    fig, ax = plt.subplots(5, 1, sharex=True, figsize=(11, 12))
    ax[0].plot(t, d["target_mm"], label="target")
    ax[0].plot(t, d["pos_mm"], label="actual")
    ax[0].set_ylabel("mm"); ax[0].legend()
    ax[1].plot(t, err_um); ax[1].set_ylabel("error um")
    ax[2].plot(t, ff, label="ff (filtered steps)", lw=0.8)
    ax[2].plot(t, d["vel_sp_mms"], label="vel setpoint", lw=0.8)
    ax[2].plot(t, d["vel_mms"], label="vel measured", lw=0.8)
    ax[2].set_ylabel("mm/s"); ax[2].legend()
    ax[3].plot(t, d["iq_sp_A"], label="iq setpoint", lw=0.8)
    ax[3].plot(t, d["iq_A"], label="iq measured", lw=0.8)
    ax[3].set_ylabel("A"); ax[3].legend()
    # spectrum of the current: buzz and ff ripple show up as peaks here
    iq = d["iq_A"] - d["iq_A"].mean()
    f = np.fft.rfftfreq(iq.size, dt)
    ax[4].remove()
    ax4 = fig.add_subplot(5, 1, 5)
    ax4.semilogy(f, np.abs(np.fft.rfft(iq)) + 1e-9)
    ax4.set_xlabel("Hz"); ax4.set_ylabel("|iq| spectrum")
    ax[3].set_xlabel("ms")
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--port")
    p.add_argument("--file", help="plot an existing CSV instead of capturing")
    p.add_argument("--now", action="store_true", help="record immediately instead of on next move")
    p.add_argument("--decim", type=int, help="record every n-th loop")
    p.add_argument("--out", default="trace.csv")
    a = p.parse_args()
    if a.file:
        plot(a.file)
    elif a.port:
        capture(a.port, a.now, a.decim, a.out)
        plot(a.out)
    else:
        sys.exit("give --port or --file")
