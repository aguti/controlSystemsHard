"""Identified parameters of the rig (see tools/ident/)."""
import numpy as np

# --- scales
CNT_PER_M = 4160 / 0.435          # cart encoder: counts per metre (4160 counts = 43.5 cm)
PEND_CPR = 2400                   # pendulum encoder: 600 CPR x4
RAD_PER_CNT = 2 * np.pi / PEND_CPR
TS = 1e-3                         # control period

# --- cart: v' = (K (u - u0 sgn v) - v) / tau   (v in counts/s, u = duty)
K_CART = 8212.0
TAU_CART = 0.0727
U0_CART = 0.056

# --- pendulum (phi from the hanging position, encoder direction, a in m/s^2):
#     phi'' = -w0^2 sin(phi) - c phi' - fc sgn(phi') - b a cos(phi)
# In theta = phi - pi (theta = 0 upright):
#     theta'' = w0^2 sin(theta) - c theta' - fc sgn(theta') + b a cos(theta)
W0 = 10.698
C_VISC = 0.1676
FC = 1.1914
B = -10.304

# --- travel: limit switches at +-2080 counts
X_LIM_SWITCH = 2080 / CNT_PER_M   # 0.2175 m

# --- resonance between the motor (where x is measured) and the pendulum pivot (frequency sweep, tools/ident/sweep.py)
#     x_pivot = R(s) x_motor,  R(s) = wr^2 / (s^2 + 2 zr wr s + wr^2)
FR_RES = 14.49
ZR_RES = 0.186

# --- cart friction at low speed (breakaway test, 2026-12-15):
#     static US; kinetic U0 - (U0 - UK0) exp(-|v|/VS) (Stribeck: 0.04 at low speed -> 0.056 when fast)
US_CART = 0.065
UK0_CART = 0.040
VS_CART = 1000.0
