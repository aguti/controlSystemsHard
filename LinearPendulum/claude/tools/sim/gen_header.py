#!/usr/bin/env python3
"""Genera Core/Inc/pend_gains.h con los parámetros del modelo y las ganancias de ctrl.Gains/design.py,
para que el firmware use exactamente lo validado en simulación."""
import math
import os

import design
import params as P
from ctrl import Gains

K, poles = design.lqr()
g = Gains(k=tuple(K))
lx1, lx2 = design.observer_gains(design.WO_CART)
lp1, lp2 = design.observer_gains(design.WO_PEND)

out = f"""/* GENERADO por tools/sim/gen_header.py — no editar a mano. */
#ifndef PEND_GAINS_H
#define PEND_GAINS_H

/* Escalas */
#define PG_CNT_PER_M     {P.CNT_PER_M:.4f}f
#define PG_RAD_PER_CNT   {P.RAD_PER_CNT:.9f}f
#define PG_TS            {P.TS:.6f}f

/* Modelo del carro: v' = (K (u - u0 sgn v) - v) / tau  (cuentas/s, duty) */
#define PG_K_CART        {P.K_CART:.3f}f
#define PG_TAU_CART      {P.TAU_CART:.5f}f
#define PG_U0_CART       {P.U0_CART:.4f}f
#define PG_US_CART       {P.US_CART:.4f}f     /* rozamiento estático */
#define PG_UK0_CART      {P.UK0_CART:.4f}f     /* dinámico a baja velocidad (Stribeck) */
#define PG_VS_CART       {P.VS_CART:.1f}f

/* Modelo del péndulo (phi desde colgando): phi'' = -w0^2 sin phi - c phi' - fc sgn phi' - b a cos phi */
#define PG_W0            {P.W0:.4f}f
#define PG_C_VISC        {P.C_VISC:.4f}f
#define PG_B             {P.B:.4f}f

/* LQR: a = -(K0 x + K1 v + K2 theta + K3 omega + K4 xi), xi = integral de x
 * Q = diag{tuple(float(q) for q in design.Q.diagonal())} + QI = {design.QI}, R = {float(design.R[0, 0])}
 * polos lazo cerrado (rad/s): {', '.join(f'{p.real:.2f}{p.imag:+.2f}j' for p in poles)} */
#define PG_K0            {K[0]:.5f}f
#define PG_K1            {K[1]:.5f}f
#define PG_K2            {K[2]:.5f}f
#define PG_K3            {K[3]:.5f}f
#define PG_K4            {K[4]:.5f}f
#define PG_XI_MAX        {g.xi_max:.4f}f

/* Ganancias tras la captura (Q = {design.Q_K2}), pasan linealmente a PG_K* en PG_K2_MS */
#define PG_K2_0          {g.k2[0]:.5f}f
#define PG_K2_1          {g.k2[1]:.5f}f
#define PG_K2_2          {g.k2[2]:.5f}f
#define PG_K2_3          {g.k2[3]:.5f}f
#define PG_K2_4          {g.k2[4]:.5f}f
#define PG_K2_MS         {g.k2_ms}u

/* Notch sobre la aceleración pedida en equilibrio ({design.NOTCH_F} Hz, Q = {design.NOTCH_Q}): resonancia motor-pivote a 14,5 Hz.
 * Biquad DF2T: b0 b1 b2 a1 a2 (a0 = 1) */
#define PG_NOTCH_ON      {1 if len(g.afilt) else 0}
#define PG_NB0           {g.afilt[0][0]:.9f}f
#define PG_NB1           {g.afilt[0][1]:.9f}f
#define PG_NB2           {g.afilt[0][2]:.9f}f
#define PG_NA1           {g.afilt[0][4]:.9f}f
#define PG_NA2           {g.afilt[0][5]:.9f}f

/* Observadores (predictor-corrector, polos dobles a {design.WO_CART/2/math.pi:.0f} Hz carro y {design.WO_PEND/2/math.pi:.0f} Hz péndulo) */
#define PG_LX1           {lx1:.6f}f
#define PG_LX2           {lx2:.4f}f
#define PG_LP1           {lp1:.6f}f
#define PG_LP2           {lp2:.4f}f

/* Lazo interno, swing-up, conmutación y seguridad (valores por defecto de ctrl.Gains) */
#define PG_KV            {g.kv:.8f}f
#define PG_FC_MODE       {g.fc_mode}
#define PG_FC_K          {g.fc_k:.4f}f
#define PG_FC_V          {g.fc_v:.2f}f
#define PG_FC_VST        {g.fc_vst:.2f}f
#define PG_DITH_A        {g.dith_a:.4f}f
#define PG_DITH_MS       {g.dith_ms}u
#define PG_UMAX          {g.umax:.3f}f
#define PG_KE            {g.ke:.4f}f
#define PG_E_REF         {g.e_ref:.4f}f
#define PG_E_STEP        {g.e_step:.4f}f
#define PG_E_MAX         {g.e_max:.4f}f
#define PG_A_SWING       {g.a_swing:.3f}f
#define PG_KPX_SW        {g.kpx_sw:.3f}f
#define PG_KDX_SW        {g.kdx_sw:.3f}f
#define PG_X_SOFT        {g.x_soft:.4f}f
#define PG_KICK_A        {g.kick_a:.3f}f
#define PG_KICK_MS       {g.kick_ms}u
#define PG_TH_CATCH      {g.th_catch:.5f}f
#define PG_W_CATCH       {g.w_catch:.3f}f
#define PG_TH_LOST       {g.th_lost:.5f}f
#define PG_A_BAL         {g.a_bal:.3f}f
#define PG_X_FAULT       {g.x_fault:.4f}f
#define PG_BRK_ON        {int(g.brk_on)}
#define PG_X_STOP        {g.x_stop:.4f}f
#define PG_A_STOP        {g.a_stop:.3f}f
#define PG_A_BRK         {g.a_brk:.3f}f
#define PG_K_BRK         {g.k_brk:.3f}f
#define PG_V_BRK_END     {g.v_brk_end:.4f}f
#define PG_X_CATCH       {g.x_catch:.4f}f

#endif
"""
dst = os.path.join(os.path.dirname(__file__), "../../Core/Inc/pend_gains.h")
open(dst, "w").write(out)
print("escrito", os.path.normpath(dst))
