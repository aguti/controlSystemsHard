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
#define PG_US_CART       0.0650f     /* rozamiento estático */
#define PG_UK0_CART      0.0400f     /* dinámico a baja velocidad (Stribeck) */
#define PG_VS_CART       1000.0f

/* Modelo del péndulo (phi desde colgando): phi'' = -w0^2 sin phi - c phi' - fc sgn phi' - b a cos phi */
#define PG_W0            10.6980f
#define PG_C_VISC        0.1676f
#define PG_B             -10.3040f

/* LQR: a = -(K0 x + K1 v + K2 theta + K3 omega + K4 xi), xi = integral de x
 * Q = diag(60.0, 4.0, 30.0, 0.5) + QI = 20.0, R = 1.0
 * polos lazo cerrado (rad/s): -14.22+0.00j, -8.98+0.00j, -2.04+1.65j, -2.04-1.65j, -0.58+0.00j */
#define PG_K0            -10.98841f
#define PG_K1            -7.07195f
#define PG_K2            -35.78199f
#define PG_K3            -3.35387f
#define PG_K4            -4.41064f
#define PG_XI_MAX        0.2000f

/* Ganancias tras la captura (Q = (600, 20, 30, 0.5)), pasan linealmente a PG_K* en PG_K2_MS */
#define PG_K2_0          -26.46901f
#define PG_K2_1          -13.50566f
#define PG_K2_2          -46.03457f
#define PG_K2_3          -4.29696f
#define PG_K2_4          -4.40329f
#define PG_K2_MS         1000u

/* Notch sobre la aceleración pedida en equilibrio (12.0 Hz, Q = 0.7): resonancia motor-pivote a 14,5 Hz.
 * Biquad DF2T: b0 b1 b2 a1 a2 (a0 = 1) */
#define PG_NOTCH_ON      1
#define PG_NB0           0.948849422f
#define PG_NB1           -1.892307293f
#define PG_NB2           0.948849422f
#define PG_NA1           -1.892307293f
#define PG_NA2           0.897698844f

/* Observadores (predictor-corrector, polos dobles a 25 Hz carro y 20 Hz péndulo) */
#define PG_LX1           0.269597f
#define PG_LX2           21.1307f
#define PG_LP1           0.222232f
#define PG_LP2           13.9449f

/* Lazo interno, swing-up, conmutación y seguridad (valores por defecto de ctrl.Gains) */
#define PG_KV            0.00036532f
#define PG_FC_MODE       0
#define PG_FC_K          1.0000f
#define PG_FC_V          100.00f
#define PG_FC_VST        30.00f
#define PG_DITH_A        0.0000f
#define PG_DITH_MS       4u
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
#define PG_BRK_ON        1
#define PG_X_STOP        0.1800f
#define PG_A_STOP        6.000f
#define PG_A_BRK         10.000f
#define PG_K_BRK         30.000f
#define PG_V_BRK_END     0.0500f
#define PG_X_CATCH       0.1400f

#endif
