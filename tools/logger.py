"""
EMF test rig logger: starts a sweep and logs measurements sent by the board.

    pip install pyserial            (for plotting: pip install matplotlib)
    python tools/logger.py /dev/ttyACM0          (Windows: COM5)
    python tools/logger.py /dev/ttyACM0 --plot

First home and calibrate the rig in a serial terminal ('move ...', 'home', 'zero',
'calibrate <d>'), close the terminal, then run this script: it sends 'sweep'.
Opening the serial port does not reset the Nucleo, so position state is preserved.

Outputs (measurements/ directory):
    meas_YYYYmmdd_HHMMSS.csv               raw CSV lines from the board
    meas_YYYYmmdd_HHMMSS_comparison.csv    comparison against simulation

When Coil 1 current is unknown (SIG_I1_MA_PEAK = 0), V2 = k * M_sim
(where k = w * I1 * N1 * N2). k is fitted via least squares and M_measured = V2 / k
is compared with the simulation in the same units (nH, single-turn equivalent) to
verify the spatial dependence on d and theta.
"""

import argparse
import csv
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is required:  pip install pyserial")

COLS = ["point", "d_mm", "theta_deg", "M_sim_nH", "f_Hz", "V2_mV", "M_meas_nH", "clip"]


def to_float(s):
    try:
        return float(s)
    except ValueError:
        return None


def compare(rows, out_path):
    """Fits V2 = k * M_sim and writes the comparison CSV."""
    pts = [(to_float(r["M_sim_nH"]), to_float(r["V2_mV"])) for r in rows]
    pts = [(m, v) for m, v in pts if m is not None and v is not None and m > 1e-6]
    if not pts:
        print("No valid points available for comparison.")
        return None
    k = sum(m * v for m, v in pts) / sum(m * m for m, _ in pts)   # mV / nH

    out = []
    for r in rows:
        m_sim, v2 = to_float(r["M_sim_nH"]), to_float(r["V2_mV"])
        m_fit = v2 / k if v2 is not None else None
        err = (100.0 * (m_fit - m_sim) / m_sim) if (m_fit is not None and m_sim and m_sim > 1e-6) else None
        out.append({
            "d_mm": r["d_mm"], "theta_deg": r["theta_deg"], "M_sim_nH": r["M_sim_nH"],
            "V2_mV": r["V2_mV"], "M_measured_nH": "" if m_fit is None else "%.4f" % m_fit,
            "error_pct": "" if err is None else "%.1f" % err, "clip": r["clip"],
        })
    with open(out_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)

    print("\nScale factor k = %.4f mV/nH  (= w * I1 * N1 * N2)" % k)
    print("%7s %7s %10s %12s %8s" % ("d_mm", "theta", "M_sim_nH", "M_measured", "err%"))
    for o in out:
        print("%7s %7s %10s %12s %8s%s" % (o["d_mm"], o["theta_deg"], o["M_sim_nH"],
                                          o["M_measured_nH"], o["error_pct"],
                                          "  CLIP!" if o["clip"] == "1" else ""))
    print("Comparison saved to: %s" % out_path)
    return out


def plot(out, png_path):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("For plotting: pip install matplotlib")
        return
    thetas = sorted({float(o["theta_deg"]) for o in out})
    fig, ax = plt.subplots(figsize=(8, 5))
    for i, t in enumerate(thetas):
        sel = sorted((float(o["d_mm"]), float(o["M_sim_nH"]), o["M_measured_nH"])
                     for o in out if abs(float(o["theta_deg"]) - t) < 0.5)
        color = "C%d" % i
        ax.plot([s[0] for s in sel], [s[1] for s in sel], "-", color=color, label="sim theta=%g deg" % t)
        meas = [(s[0], float(s[2])) for s in sel if s[2]]
        ax.plot([m[0] for m in meas], [m[1] for m in meas], "o", color=color, label="meas theta=%g deg" % t)
    ax.set_xlabel("d [mm]")
    ax.set_ylabel("M [nH] (single-turn equivalent)")
    ax.set_yscale("symlog", linthresh=0.05)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(png_path, dpi=150)
    print("Plot saved to: %s" % png_path)
    plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="serial port, e.g. /dev/ttyACM0 or COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--outdir", default="measurements")
    ap.add_argument("--plot", action="store_true", help="plot results when finished (matplotlib)")
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    raw_path = os.path.join(args.outdir, "meas_%s.csv" % stamp)
    cmp_path = os.path.join(args.outdir, "meas_%s_comparison.csv" % stamp)

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(0.3)
    ser.reset_input_buffer()
    ser.write(b"\r")
    time.sleep(0.2)
    ser.write(b"sweep\r")
    print("Sweep started, raw data: %s   (Ctrl+C = abort)\n" % raw_path)

    rows = []
    with open(raw_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        try:
            while True:
                line = ser.readline().decode("ascii", errors="replace").strip()
                if not line:
                    continue
                print(line)
                if line.startswith("CSV,"):
                    fields = line[4:].split(",")
                    if fields[0] == "point":
                        if len(fields) < len(COLS):
                            print("WARNING: firmware built with MEAS_ENABLE=0, no ADC fields.")
                        continue
                    w.writerow(fields)
                    f.flush()
                    rows.append(dict(zip(COLS, fields + [""] * (len(COLS) - len(fields)))))
                elif "SWEEP DONE" in line or "Aborted" in line or "Stopped" in line \
                        or line.startswith("First bring") or line.startswith("ERROR"):
                    if "SWEEP DONE" in line:
                        time.sleep(0.5)          # trailing move_to messages
                    break
        except KeyboardInterrupt:
            ser.write(b"stop\r")
            print("\nAborted.")
    ser.close()

    print("\n%d points saved: %s" % (len(rows), raw_path))
    if rows:
        out = compare(rows, cmp_path)
        if out and args.plot:
            plot(out, cmp_path.replace(".csv", ".png"))


if __name__ == "__main__":
    main()
