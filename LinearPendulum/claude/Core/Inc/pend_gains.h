/* GENERADO por tools/sim/gen_header.py — no editar a mano. */
#ifndef PEND_GAINS_H
#define PEND_GAINS_H

/* Escalas */
#define PG_CNT_PER_M     9563.2184f
#define PG_RAD_PER_CNT   0.002617994f
#define PG_TS            0.001000f

/* Modelo del carro: v' = (K (u - u0 sgn v) - v) / tau  (cuentas/s, duty) */
#define PG_K_CART        8212.000f
#define PG_TAU_CART      0.07270f
#define PG_U0_CART       0.0560f

/* Modelo del péndulo (phi desde colgando): phi'' = -w0^2 sin phi - c phi' - fc sgn phi' - b a cos phi */
#define PG_W0            10.6980f
#define PG_C_VISC        0.1676f
#define PG_B             -10.3040f

/* LQR: a = -(K0 x + K1 v + K2 theta + K3 omega + K4 xi), xi = integral de x
 * Q = diag(60.0, 4.0, 30.0, 0.5) + QI = 20.0, R = 0.2
 * polos lazo cerrado (rad/s): -20.95+0.00j, -8.16+0.00j, -2.81+1.89j, -2.81-1.89j, -0.58+0.00j */
#define PG_K0            -23.33943f
#define PG_K1            -12.98054f
#define PG_K2            -48.58364f
#define PG_K3            -4.63391f
#define PG_K4            -9.82582f
#define PG_XI_MAX        0.2000f

/* Observadores (predictor-corrector, polos dobles a 25 Hz carro y 20 Hz péndulo) */
#define PG_LX1           0.269597f
#define PG_LX2           21.1307f
#define PG_LP1           0.222232f
#define PG_LP2           13.9449f

/* Lazo interno, swing-up, conmutación y seguridad (valores por defecto de ctrl.Gains) */
#define PG_KV            0.00036532f
#define PG_UMAX          0.950f
#define PG_KE            0.0300f
#define PG_E_REF         0.0000f
#define PG_E_STEP        0.0100f
#define PG_E_MAX         0.1000f
#define PG_A_SWING       4.000f
#define PG_KPX_SW        15.000f
#define PG_KDX_SW        6.000f
#define PG_X_SOFT        0.1300f
#define PG_KICK_A        2.000f
#define PG_KICK_MS       120u
#define PG_TH_CATCH      0.34907f
#define PG_W_CATCH       4.000f
#define PG_TH_LOST       0.69813f
#define PG_A_BAL         10.000f
#define PG_X_FAULT       0.1900f

#endif
