#!/usr/bin/env python3
"""PC tool for the linear pendulum firmware.

Examples:
  lpctl.py cmd get                                   # send commands and show the replies
  lpctl.py rec -d 3 -o logs/open.csv "open 0.2 300"  # send commands and record 3 s
  lpctl.py rec -u H,FAIL -u "C,center" -d 120 -o logs/home.csv home   # record until it finishes
  lpctl.py rec -d 60 --stop -o logs/test.csv run     # full run: homing, swing-up and balance
  lpctl.py mon -d 20                                 # show encoders and limit switches every 0.2 s
"""
import argparse
import csv
import time

COLS = ["t_ms", "pos", "pend", "vref", "vel", "u_x1000", "flags"]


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
    rows = []
    t0 = time.time()
    try:
        for c in a.commands:
            send(s, c)
        for l in read_lines(s, a.duration):
            if l.startswith("D,"):
                p = l.split(",")
                if len(p) == 8:
                    try:
                        rows.append([int(x) for x in p[1:]])
                    except ValueError:
                        pass
            elif l:
                print(f"[{time.time() - t0:6.2f}s] {l}", flush=True)
                if any(l.startswith(u) for u in a.until):
                    for l2 in read_lines(s, 0.3):
                        if l2.startswith("D,"):
                            p = l2.split(",")
                            if len(p) == 8:
                                rows.append([int(x) for x in p[1:]])
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if a.stop:
            send(s, "stop")
    if a.out:
        with open(a.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(COLS)
            w.writerows(rows)
    print(f"{len(rows)} samples" + (f" -> {a.out}" if a.out else ""))


def cmd_mon(a):
    s = open_port(a.port, a.baud)
    t_end = time.time() + a.duration
    while time.time() < t_end:
        send(s, "get")
        for l in read_lines(s, 0.18):
            if l.startswith("P,"):
                d = dict(kv.split("=", 1) for kv in l[2:].split(",") if "=" in kv)
                tg = d.get('tg', '').split('/')
                lv = int(d.get('lv', '0'), 16)
                pins = '  '.join(f"{n}:{tg[i] if i < len(tg) else '?':>5}({(lv >> i) & 1})" for i, n in enumerate(['PA0', 'PA1', 'PA8', 'PA9']))
                print(f"pos={d['pos']:>8}  pend={d['pend']:>7}  lim={d['lim']}   edges(level): {pins}", flush=True)
            elif l and not l.startswith("D,"):
                print(l, flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=460800)
    sp = p.add_subparsers(dest="sub", required=True)
    c = sp.add_parser("cmd"); c.add_argument("commands", nargs="+"); c.add_argument("-w", "--wait", type=float, default=0.3)
    r = sp.add_parser("rec"); r.add_argument("commands", nargs="*"); r.add_argument("-d", "--duration", type=float, default=5)
    r.add_argument("-o", "--out"); r.add_argument("--stop", action="store_true")
    r.add_argument("-u", "--until", action="append", default=[], help="stop when a line starting with this text is received")
    mo = sp.add_parser("mon"); mo.add_argument("-d", "--duration", type=float, default=15)
    a = p.parse_args()
    {"cmd": cmd_cmd, "rec": cmd_rec, "mon": cmd_mon}[a.sub](a)


if __name__ == "__main__":
    main()
