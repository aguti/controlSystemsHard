#!/usr/bin/env python3
"""Herramienta de PC para el firmware pid_motor.

Ejemplos:
  pidctl.py cmd "kp 2" "get"                       # envía comandos y muestra respuestas
  pidctl.py rec -d 3 -o logs/open.csv "open 0.3 300"   # envía comandos y registra 3 s
  pidctl.py rec -d 10 -o logs/run.csv "kp 3" "kd 0.05" "run"   (con --stop lo para al terminar)
  pidctl.py metrics logs/run.csv                   # métricas de cada escalón
"""
import argparse
import csv
import math
import sys
import time

COUNTS_PER_REV = 48 * 9.7


def open_port(port, baud):
    import serial
    s = serial.Serial(port, baud, timeout=0.05)
    time.sleep(0.2)
    s.reset_input_buffer()
    return s


def send(s, line):
    s.write((line.strip() + "\n").encode())
    s.flush()
    time.sleep(0.02)


def read_lines(s, duration):
    buf = b""
    t_end = time.time() + duration
    while time.time() < t_end:
        buf += s.read(65536)
        *lines, buf = buf.split(b"\n")
        for l in lines:
            yield l.decode(errors="replace").strip()


def cmd_cmd(a):
    s = open_port(a.port, a.baud)
    for c in a.commands:
        send(s, c)
    for l in read_lines(s, a.wait):
        if l and not l.startswith("D,"):
            print(l)


def cmd_rec(a):
    s = open_port(a.port, a.baud)
    rows, other = [], []
    try:
        for c in a.commands:
            send(s, c)
        for l in read_lines(s, a.duration):
            if l.startswith("D,"):
                p = l.split(",")
                if len(p) >= 5:
                    try:
                        rows.append((int(p[1]), float(p[2]), int(p[3]), int(p[4]), int(p[5]) if len(p) > 5 else 0))
                    except ValueError:
                        pass
            elif l:
                other.append(l)
    finally:
        if a.stop:
            send(s, "stop")
    for l in other:
        print(l)
    # descarta muestras de una ejecución anterior que quedasen en cola (t_ms se reinicia al cambiar de modo)
    cut = max([i for i in range(1, len(rows)) if rows[i][0] < rows[i - 1][0]], default=0)
    rows = rows[cut:]
    if a.out:
        with open(a.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ms", "ref", "pos", "u_x1000", "flags"])
            w.writerows(rows)
    print(f"{len(rows)} muestras" + (f" -> {a.out}" if a.out else ""))
    gaps = sum(1 for i in range(1, len(rows)) if rows[i][0] - rows[i - 1][0] > 1)
    if gaps:
        print(f"AVISO: {gaps} huecos en t_ms")


def cmd_mon(a):
    """Muestra la posición del encoder cada 0.2 s (girar el eje a mano para comprobarlo)."""
    s = open_port(a.port, a.baud)
    t_end = time.time() + a.duration
    while time.time() < t_end:
        send(s, "get")
        for l in read_lines(s, 0.18):
            if l.startswith("P,"):
                pos = int(l.rsplit("pos=", 1)[1])
                print(f"pos = {pos:7d} cuentas  ({pos * 360 / COUNTS_PER_REV:8.1f} grados salida)", flush=True)


def load(path):
    with open(path) as f:
        r = csv.DictReader(f)
        return [(int(x["t_ms"]), float(x["ref"]), int(x["pos"]), int(x["u_x1000"])) for x in r]


def step_metrics(rows, tol_frac=0.05):
    """Divide en escalones por cambios de ref y calcula sobreoscilación y tiempo de establecimiento (5 %)."""
    out = []
    idx = [i for i in range(1, len(rows)) if rows[i][1] != rows[i - 1][1]]
    if rows and rows[0][1] != rows[0][2]:
        idx = [0] + idx
    for k, i0 in enumerate(idx):
        i1 = idx[k + 1] if k + 1 < len(idx) else len(rows)
        seg = rows[i0:i1]
        if len(seg) < 50:
            continue
        r = seg[0][1]
        y0 = rows[i0 - 1][2] if i0 > 0 else seg[0][2]
        step = r - y0
        if abs(step) < 1:
            continue
        sgn = 1 if step > 0 else -1
        ys = [p[2] for p in seg]
        ymax = max(y * sgn for y in ys) * sgn
        os_pct = max(0.0, (ymax - r) * sgn / abs(step) * 100)
        band = tol_frac * abs(step)
        ts = None
        for j in range(len(seg)):
            if all(abs(y - r) <= band for y in ys[j:]):
                ts = (seg[j][0] - seg[0][0]) / 1000.0
                break
        tr = None
        for j, y in enumerate(ys):
            if (y - y0) * sgn >= 0.9 * abs(step):
                tr = (seg[j][0] - seg[0][0]) / 1000.0
                break
        ess = ys[-1] - r
        umax = max(abs(p[3]) for p in seg) / 1000
        out.append(dict(k=len(out), step=step, os=os_pct, ts=ts, tr=tr, ess=ess, umax=umax))
    return out


def cmd_metrics(a):
    rows = load(a.file)
    ms = step_metrics(rows)
    print(f"{'#':>3} {'paso[c]':>8} {'OS[%]':>6} {'tr90[s]':>7} {'ts5%[s]':>7} {'ess[c]':>7} {'ess[deg]':>8} {'|u|max':>6}")
    for m in ms:
        ts = f"{m['ts']:.3f}" if m["ts"] is not None else "  n/a"
        tr = f"{m['tr']:.3f}" if m["tr"] is not None else "  n/a"
        print(f"{m['k']:>3} {m['step']:>8.1f} {m['os']:>6.2f} {tr:>7} {ts:>7} {m['ess']:>7.1f} "
              f"{m['ess'] * 360 / COUNTS_PER_REV:>8.2f} {m['umax']:>6.2f}")
    if ms:
        good = [m for m in ms if m["ts"] is not None]
        print(f"OS max {max(m['os'] for m in ms):.2f} %  |  ts max "
              f"{max(m['ts'] for m in good) if good else float('nan'):.3f} s  |  |ess| max "
              f"{max(abs(m['ess']) for m in ms):.1f} cuentas")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=460800)
    sp = p.add_subparsers(dest="sub", required=True)
    c = sp.add_parser("cmd"); c.add_argument("commands", nargs="+"); c.add_argument("-w", "--wait", type=float, default=0.3)
    r = sp.add_parser("rec"); r.add_argument("commands", nargs="*"); r.add_argument("-d", "--duration", type=float, default=5)
    r.add_argument("-o", "--out"); r.add_argument("--stop", action="store_true", help="manda 'stop' al terminar")
    m = sp.add_parser("metrics"); m.add_argument("file")
    mo = sp.add_parser("mon"); mo.add_argument("-d", "--duration", type=float, default=15)
    a = p.parse_args()
    {"cmd": cmd_cmd, "rec": cmd_rec, "metrics": cmd_metrics, "mon": cmd_mon}[a.sub](a)


if __name__ == "__main__":
    main()
