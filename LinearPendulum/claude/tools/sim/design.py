#!/usr/bin/env python3
"""Diseño: LQR de equilibrio (entrada = aceleración del carro) y ganancias de los observadores.

Modelo linealizado arriba, estado s = [x, v, theta, omega] (m, m/s, rad, rad/s), entrada a (m/s^2):
    x' = v,  v' = a,  theta' = omega,  omega' = w0^2 theta - c omega + b a
"""
import numpy as np
from scipy.linalg import solve_discrete_are, expm

from params import W0, C_VISC, B, TS

# Pesos del LQR (se ajustan con la simulación)
Q = np.diag([60.0, 4.0, 30.0, 0.5])
R = np.array([[1.0]])
QI = 20.0          # peso de la integral de x (corrige el error del cero del ángulo)

# Notch sobre la aceleración pedida en equilibrio, contra la resonancia motor-pivote de 14,5 Hz
NOTCH_F = 12.0
NOTCH_Q = 0.7

# Ancho de banda de los observadores (rad/s)
WO_CART = 2 * np.pi * 25
WO_PEND = 2 * np.pi * 20


def c2d(A, Bm, ts):
    n, m = A.shape[0], Bm.shape[1]
    M = np.zeros((n + m, n + m))
    M[:n, :n] = A
    M[:n, n:] = Bm
    E = expm(M * ts)
    return E[:n, :n], E[:n, n:]


def lqr(integral=None):
    """Devuelve K para s = [x, v, theta, omega] o, con integral, s = [x, v, theta, omega, xi] (xi = int x dt)."""
    qi = QI if integral is None else integral
    A = np.array([[0, 1, 0, 0],
                  [0, 0, 0, 0],
                  [0, 0, 0, 1],
                  [0, 0, W0**2, -C_VISC]])
    Bm = np.array([[0], [1], [0], [B]])
    Qa = Q
    if qi:
        A = np.block([[A, np.zeros((4, 1))], [np.array([[1, 0, 0, 0, 0]])]])
        Bm = np.vstack([Bm, [[0]]])
        Qa = np.diag(list(Q.diagonal()) + [qi])
    Ad, Bd = c2d(A, Bm, TS)
    P = solve_discrete_are(Ad, Bd, Qa, R)
    Kd = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    cl = np.linalg.eigvals(Ad - Bd @ Kd)
    return Kd.ravel(), np.log(cl) / TS


# Ganancias más rígidas en posición del carro justo tras la captura (pasan a las nominales en K2_MS)
Q_K2 = (600, 20, 30, 0.5)
K2_MS = 1000


def lqr_k2():
    global Q
    q0 = Q
    Q = np.diag(Q_K2)
    try:
        return lqr()[0]
    finally:
        Q = q0


def observer_gains(wo):
    """Observador predictor-corrector de un doble integrador con entrada de aceleración conocida.
    Polos del error en z = exp(-wo Ts) (dobles). Corrección: xh += l1 e, vh += l2 e."""
    p = np.exp(-wo * TS)
    # error: [ex, ev]_{k+1} = (I - L C) Phi [ex, ev]_k, Phi = [[1, Ts], [0, 1]]
    # polinomio característico: z^2 - (2 - l1 - Ts l2) z + (1 - l1) = (z - p)^2
    l1 = 1 - p**2
    l2 = (2 - l1 - 2 * p) / TS
    return l1, l2


if __name__ == "__main__":
    K, poles = lqr()
    print("K_lqr (a = -K s) =", np.array2string(K, precision=4))
    print("polos en lazo cerrado (rad/s):", np.array2string(poles, precision=2))
    print("observador carro:", observer_gains(WO_CART), " péndulo:", observer_gains(WO_PEND))
