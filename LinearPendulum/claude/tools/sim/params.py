"""Parámetros identificados de la maqueta (ver tools/ident/)."""
import numpy as np

# --- escalas
CNT_PER_M = 4160 / 0.435          # encoder del carro: cuentas por metro (4160 cuentas = 43,5 cm)
PEND_CPR = 2400                   # encoder del péndulo: 600 CPR x4
RAD_PER_CNT = 2 * np.pi / PEND_CPR
TS = 1e-3                         # periodo de control

# --- carro: v' = (K (u - u0 sgn v) - v) / tau   (v en cuentas/s, u = duty)
K_CART = 8212.0
TAU_CART = 0.0727
U0_CART = 0.056

# --- péndulo (phi desde la posición colgando, sentido del encoder, a en m/s^2):
#     phi'' = -w0^2 sin(phi) - c phi' - fc sgn(phi') - b a cos(phi)
# En theta = phi - pi (theta = 0 arriba):
#     theta'' = w0^2 sin(theta) - c theta' - fc sgn(theta') + b a cos(theta)
W0 = 10.698
C_VISC = 0.1676
FC = 1.1914
B = -10.304

# --- recorrido: finales en +-2080 cuentas
X_LIM_SWITCH = 2080 / CNT_PER_M   # 0,2175 m

# --- resonancia entre motor (donde se mide x) y pivote del péndulo (barrido de frecuencia, tools/ident/sweep.py)
#     x_pivote = R(s) x_motor,  R(s) = wr^2 / (s^2 + 2 zr wr s + wr^2)
FR_RES = 14.49
ZR_RES = 0.186

# --- rozamiento del carro a baja velocidad (ensayo de arranque, 2026-12-15):
#     estático US; dinámico U0 - (U0 - UK0) exp(-|v|/VS) (Stribeck: 0,04 a baja velocidad -> 0,056 rápido)
US_CART = 0.065
UK0_CART = 0.040
VS_CART = 1000.0
