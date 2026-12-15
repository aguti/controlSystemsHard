#!/usr/bin/env python3
"""Mide el recorrido entre finales de carrera con N idas y venidas y deja el carro en el centro (x = 0).

En cada tramo el carro va a velocidad constante (lazo de velocidad del firmware) hasta que salta
el final; la posición de disparo la captura el firmware (evento L, tras el antirrebote de 3 ms).
El firmware bloquea por sí mismo el sentido que empuja contra un final pulsado.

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

RE_L = re.compile(r"^L,lim(\d) pulsado,pos=(-?\d+)")
RE_R = re.compile(r"^R,lim(\d) liberado,pos=(-?\d+)")
RE_G = re.compile(r"^G,goto fin pos=(-?\d+) err=(-?\d+)( TIMEOUT)?")


def wait_for(s, pred, timeout):
    for l in read_lines(s, timeout):
        if l.startswith(("X,", "S,", "H,FALLO")):
            raise RuntimeError(l)
        r = pred(l)
        if r is not None:
            return r
    raise TimeoutError("sin respuesta")


def leg(s, lim, v, timeout):
    """Mueve hacia el final 'lim' (1 o 2) a velocidad v hasta que salta. Devuelve (pos_disparo, pos_suelta)."""
    sgn = -1 if lim == 1 else 1
    send(s, f"vel {sgn * v} {int(timeout * 1000)}")
    pos = wait_for(s, lambda l: int(m.group(2)) if (m := RE_L.match(l)) and int(m.group(1)) == lim else None, timeout)
    send(s, "stop")
    time.sleep(0.3)
    # se separa del final para que se suelte y registra dónde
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
    send(s, "log 0")          # sin telemetría: sólo eventos
    send(s, "stop")
    time.sleep(0.2)
    s.reset_input_buffer()
    rows = []
    try:
        for i in range(a.n):
            p1, r1 = leg(s, 1, a.v, 15)
            p2, r2 = leg(s, 2, a.v, 15)
            rows.append((i + 1, p1, r1, p2, r2, p2 - p1))
            print(f"{i + 1:2d}: LIM1 salta en {p1:6d} (suelta {r1:6d})   LIM2 salta en {p2:6d} (suelta {r2:6d})"
                  f"   recorrido {p2 - p1:5d}", flush=True)
    except KeyboardInterrupt:
        print("interrumpido")
    finally:
        send(s, "stop")

    if not rows:
        return
    L1 = [r[1] for r in rows]; L2 = [r[3] for r in rows]; T = [r[5] for r in rows]
    sd = lambda x: st.stdev(x) if len(x) > 1 else 0.0
    c = round((st.mean(L1) + st.mean(L2)) / 2)
    print(f"\nLIM1: media {st.mean(L1):8.1f}  desv {sd(L1):5.1f}  rango [{min(L1)}, {max(L1)}]")
    print(f"LIM2: media {st.mean(L2):8.1f}  desv {sd(L2):5.1f}  rango [{min(L2)}, {max(L2)}]")
    print(f"Recorrido entre finales: media {st.mean(T):8.1f}  desv {sd(T):5.1f}  rango [{min(T)}, {max(T)}]")
    print(f"Centro (coordenadas actuales): {c}")

    if a.out:
        with open(a.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["ciclo", "lim1_disparo", "lim1_suelta", "lim2_disparo", "lim2_suelta", "recorrido"])
            w.writerows(rows)

    # al centro y x = 0 allí
    send(s, f"goto {c}")
    pos, err, to = wait_for(s, lambda l: (int(m.group(1)), int(m.group(2)), bool(m.group(3))) if (m := RE_G.match(l)) else None, 20)
    send(s, f"zero")
    send(s, "log 10")
    print(f"Carro en el centro: pos {pos} (error {err} cuentas{', TIMEOUT' if to else ''}) -> ahora x = 0")
    print(f"Finales respecto al centro: LIM1 = {st.mean(L1) - c:+.1f}, LIM2 = {st.mean(L2) - c:+.1f} cuentas")


if __name__ == "__main__":
    main()
