#!/usr/bin/env python3
"""Measures the travel between limit switches with N back-and-forth runs and leaves the cart at the center (x = 0).

On each leg the cart moves at constant speed (firmware velocity loop) until the switch trips;
the firmware captures the trip position (event L, after the 3 ms debounce).
The firmware itself blocks the direction that pushes into a pressed switch.

  travel_test.py -n 10 -v 800 -o logs/travel.csv
"""
import argparse
import csv
import re
import statistics as st
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from lpctl import open_port, send, read_lines  # noqa: E402

RE_L = re.compile(r"^L,lim(\d) pressed,pos=(-?\d+)")
RE_R = re.compile(r"^R,lim(\d) released,pos=(-?\d+)")
RE_G = re.compile(r"^G,goto done pos=(-?\d+) err=(-?\d+)( TIMEOUT)?")


def wait_for(s, pred, timeout):
    for l in read_lines(s, timeout):
        if l.startswith(("X,", "S,", "H,FAIL")):
            raise RuntimeError(l)
        r = pred(l)
        if r is not None:
            return r
    raise TimeoutError("no reply")


def leg(s, lim, v, timeout):
    """Moves towards switch 'lim' (1 or 2) at speed v until it trips. Returns (trip_pos, release_pos)."""
    sgn = -1 if lim == 1 else 1
    send(s, f"vel {sgn * v} {int(timeout * 1000)}")
    pos = wait_for(s, lambda l: int(m.group(2)) if (m := RE_L.match(l)) and int(m.group(1)) == lim else None, timeout)
    send(s, "stop")
    time.sleep(0.3)
    # back off the switch until it releases and record where
    send(s, f"vel {-sgn * v / 2} 400")
    rel = wait_for(s, lambda l: int(m.group(2)) if (m := RE_R.match(l)) and int(m.group(1)) == lim else None, 2.0)
    time.sleep(0.6)
    send(s, "stop")
    time.sleep(0.2)
    return pos, rel


def main():
    p = argparse.ArgumentParser()
    p.add_argument("-n", type=int, default=10)
    p.add_argument("-v", type=float, default=800)
    p.add_argument("-o", "--out")
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=460800)
    a = p.parse_args()

    s = open_port(a.port, a.baud)
    send(s, "log 0")          # no telemetry: events only
    send(s, "stop")
    time.sleep(0.2)
    s.reset_input_buffer()
    rows = []
    try:
        for i in range(a.n):
            p1, r1 = leg(s, 1, a.v, 15)
            p2, r2 = leg(s, 2, a.v, 15)
            rows.append((i + 1, p1, r1, p2, r2, p2 - p1))
            print(f"{i + 1:2d}: LIM1 trips at {p1:6d} (releases {r1:6d})   LIM2 trips at {p2:6d} (releases {r2:6d})"
                  f"   travel {p2 - p1:5d}", flush=True)
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        send(s, "stop")

    if not rows:
        return
    L1 = [r[1] for r in rows]; L2 = [r[3] for r in rows]; T = [r[5] for r in rows]
    sd = lambda x: st.stdev(x) if len(x) > 1 else 0.0
    c = round((st.mean(L1) + st.mean(L2)) / 2)
    print(f"\nLIM1: mean {st.mean(L1):8.1f}  std {sd(L1):5.1f}  range [{min(L1)}, {max(L1)}]")
    print(f"LIM2: mean {st.mean(L2):8.1f}  std {sd(L2):5.1f}  range [{min(L2)}, {max(L2)}]")
    print(f"Travel between switches: mean {st.mean(T):8.1f}  std {sd(T):5.1f}  range [{min(T)}, {max(T)}]")
    print(f"Center (current coordinates): {c}")

    if a.out:
        with open(a.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["cycle", "lim1_trip", "lim1_release", "lim2_trip", "lim2_release", "travel"])
            w.writerows(rows)

    # go to the center and set x = 0 there
    send(s, f"goto {c}")
    pos, err, to = wait_for(s, lambda l: (int(m.group(1)), int(m.group(2)), bool(m.group(3))) if (m := RE_G.match(l)) else None, 20)
    send(s, f"zero")
    send(s, "log 10")
    print(f"Cart at the center: pos {pos} (error {err} counts{', TIMEOUT' if to else ''}) -> now x = 0")
    print(f"Switches relative to the center: LIM1 = {st.mean(L1) - c:+.1f}, LIM2 = {st.mean(L2) - c:+.1f} counts")


if __name__ == "__main__":
    main()
