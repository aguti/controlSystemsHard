#!/usr/bin/env python3
"""Ejecuta la simulación con el controlador en C (Core/Src/pendulum.c compilado para el PC)
y lo compara con el controlador de referencia en Python (ctrl.py).

  gcc -O2 -shared -fPIC -ICore/Inc -o libpend.so Core/Src/pendulum.c -lm
  sim_c.py libpend.so
"""
import ctypes, sys
import numpy as np
import sim, ctrl

lib = ctypes.CDLL(sys.argv[1])
lib.pend_step.restype = ctypes.c_float
lib.pend_step.argtypes = [ctypes.c_int32, ctypes.c_int32]
lib.pend_reset.argtypes = [ctypes.c_int32, ctypes.c_int32]
for f in ("pend_acmd", "pend_energy"):
    getattr(lib, f).restype = ctypes.c_float
lib.pend_state.restype = ctypes.c_int


class CController:
    """Misma interfaz que ctrl.Controller pero delegando en el C."""
    def __init__(self, g=None):
        lib.pend_gains_default()
        self.a_cmd = self.u = self.energy = 0.0
        self.state = 1
    def reset(self, xc, pc):
        lib.pend_reset(xc, pc)
    def step(self, xc, pc):
        self.u = lib.pend_step(xc, pc)
        self.a_cmd, self.energy, self.state = lib.pend_acmd(), lib.pend_energy(), lib.pend_state()
        return self.u


ref, _ = sim.run(15, stribeck=False)
sim.Controller = CController
c_log, _ = sim.run(15, stribeck=False)
d = np.abs(ref - c_log)
print("Python:", sim.summary(ref))
print("C     :", sim.summary(c_log))
print("máx. diferencia: theta %.2e rad, x %.2e m, duty %.2e, estado %d" % (d[:, 3].max(), d[:, 1].max(), d[:, 6].max(), d[:, 7].max()))

# empujón grande: equilibrio -> frenado -> swing-up -> equilibrio
PUSH = dict(push=(8.0, 6.0, 0.03), stribeck=False)
sim.Controller = ctrl.Controller
ref, _ = sim.run(17, **PUSH)
sim.Controller = CController
c_log, _ = sim.run(17, **PUSH)
def seq(lg):
    st = lg[:, 7]; i = np.r_[0, np.where(np.diff(st) != 0)[0] + 1]
    return [(int(st[j]), round(lg[j, 0], 3)) for j in i]
print("empujón Python:", seq(ref))
print("empujón C     :", seq(c_log))
