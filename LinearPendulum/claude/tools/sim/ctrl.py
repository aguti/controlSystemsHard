"""Controlador del péndulo — réplica 1:1 de lo que va al firmware (Core/Src/pendulum.c).

Entradas cada 1 ms: cuentas del carro y del péndulo (enteros). Salida: duty en [-1, 1].
Todo en SI dentro del controlador: x (m), v (m/s), theta (rad, 0 = arriba), omega (rad/s), a (m/s^2).
"""
import math
from dataclasses import dataclass, field

from params import CNT_PER_M, RAD_PER_CNT, TS, K_CART, TAU_CART, U0_CART, W0, C_VISC, B

# estados de la máquina
SWING, BALANCE, FAULT = 1, 2, 3


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def sat(x, m):
    return m if x > m else (-m if x < -m else x)


@dataclass
class Gains:
    # LQR (a = -K s), s = [x, v, theta, omega, xi]  (xi = integral de x)
    k: tuple = None
    xi_max: float = 0.2                 # límite de la integral (m·s), anti-windup: compensa hasta ~2 deg de error del cero
    # observadores (predictor-corrector)
    lx1: float = 0.2696
    lx2: float = 21.13
    lp1: float = 0.2222
    lp2: float = 13.94
    # lazo interno de aceleración
    kv: float = 3.0 / K_CART            # duty por (cuenta/s) de error de velocidad (10/K oscila a 12 Hz en la maqueta)

    def __post_init__(self):
        if self.k is None:
            import design
            self.k = tuple(design.lqr()[0])
    umax: float = 0.95
    # swing-up
    ke: float = 0.03                    # ganancia de energía
    e_ref: float = 0.0                  # energía objetivo inicial (fracción de 2 w0^2 sobre "arriba")
    e_step: float = 0.01                # si da la vuelta arriba sin capturarse, sube e_ref esto
    e_max: float = 0.10
    a_swing: float = 4.0                # aceleración máxima en swing-up (m/s^2)
    kpx_sw: float = 15.0                # centrado del carro en swing-up: a += -kpx x - kdx v
    kdx_sw: float = 6.0
    x_soft: float = 0.13                # a partir de aquí el swing-up no empuja hacia fuera
    kick_a: float = 2.0                 # empujón inicial (m/s^2)
    kick_ms: int = 120
    # conmutación
    th_catch: float = math.radians(20)
    w_catch: float = 4.0
    th_lost: float = math.radians(40)
    a_bal: float = 10.0                 # aceleración máxima en equilibrio
    # seguridad
    x_fault: float = 0.19               # |x| máx. (los finales están en 0,2175)


@dataclass
class Controller:
    g: Gains = field(default_factory=Gains)
    state: int = SWING
    t_state: int = 0
    # observadores
    xh: float = 0.0
    vh: float = 0.0
    ph: float = 0.0          # phi (rad desde colgando, sentido encoder)
    wh: float = 0.0
    # lazo interno
    vref: float = 0.0        # cuentas/s
    a_prev: float = 0.0
    # registro
    a_cmd: float = 0.0
    u: float = 0.0
    energy: float = 0.0
    n_catch: int = 0
    xi: float = 0.0
    e_adapt: float = 0.0
    w_last: float = 0.0

    def reset(self, xc, pc):
        self.xh, self.vh = xc / CNT_PER_M, 0.0
        self.ph, self.wh = pc * RAD_PER_CNT, 0.0
        self.vref = 0.0
        self.a_prev = 0.0
        self.state, self.t_state = SWING, 0
        self.e_adapt = self.g.e_ref
        self.w_last = 0.0

    def observe(self, xc, pc):
        g, a = self.g, self.a_prev
        # carro
        xp = self.xh + TS * self.vh + 0.5 * TS * TS * a
        vp = self.vh + TS * a
        e = xc / CNT_PER_M - xp
        self.xh, self.vh = xp + g.lx1 * e, vp + g.lx2 * e
        # péndulo (modelo no lineal como predictor)
        alpha = -W0 * W0 * math.sin(self.ph) - C_VISC * self.wh - B * a * math.cos(self.ph)
        pp = self.ph + TS * self.wh + 0.5 * TS * TS * alpha
        wp = self.wh + TS * alpha
        e = pc * RAD_PER_CNT - pp
        self.ph, self.wh = pp + g.lp1 * e, wp + g.lp2 * e

    def swing(self, th, w):
        g = self.g
        # energía (E = 0 arriba en reposo, -2 w0^2 abajo en reposo)
        E = 0.5 * w * w + W0 * W0 * (math.cos(th) - 1.0)
        self.energy = E
        # energía objetivo adaptativa: si el péndulo se da la vuelta en la mitad superior sin
        # entrar en la ventana de captura, le falta energía (modelo inexacto, rozamiento) -> sube
        if w * self.w_last < 0 and abs(th) < math.pi / 2:
            self.e_adapt = min(self.e_adapt + g.e_step, g.e_max)
        self.w_last = w
        e_ref = self.e_adapt * 2 * W0 * W0
        if self.t_state < g.kick_ms and abs(w) < 0.5:
            a = g.kick_a
        else:
            # dE/dt = w (b a cos th - rozamiento): empuja en el sentido que aumenta la energía
            a = g.ke * (e_ref - E) * B * w * math.cos(th)
            a = sat(a, g.a_swing)
        # centrado del carro y zona blanda junto a los extremos
        a += -g.kpx_sw * self.xh - g.kdx_sw * self.vh
        if (self.xh > g.x_soft and a > 0) or (self.xh < -g.x_soft and a < 0):
            a = -g.kpx_sw * 3 * (self.xh - math.copysign(g.x_soft, self.xh)) - g.kdx_sw * self.vh
        return sat(a, g.a_swing)

    def balance(self, th, w):
        k = self.g.k
        a = -(k[0] * self.xh + k[1] * self.vh + k[2] * th + k[3] * w)
        if len(k) > 4:
            self.xi = sat(self.xi + TS * self.xh, self.g.xi_max)
            a -= k[4] * self.xi
        return sat(a, self.g.a_bal)

    def accel_to_duty(self, a):
        """Lazo interno: sigue la aceleración pedida con el modelo del carro invertido."""
        g = self.g
        ac = a * CNT_PER_M                              # cuentas/s^2
        vmeas = self.vh * CNT_PER_M
        self.vref += TS * ac
        u = (TAU_CART * ac + self.vref) / K_CART + U0_CART * math.tanh(self.vref / 100.0) \
            + g.kv * (self.vref - vmeas)
        if abs(u) > g.umax:                             # anti-windup: la referencia sigue a la medida
            u = sat(u, g.umax)
            self.vref = vmeas
        return u

    def step(self, xc, pc):
        """Un tick de 1 ms. Devuelve el duty."""
        g = self.g
        self.observe(xc, pc)
        th = wrap(self.ph - math.pi)
        w = self.wh
        self.t_state += 1

        if abs(self.xh) > g.x_fault:
            self.state = FAULT
        if self.state == SWING:
            if abs(th) < g.th_catch and abs(w) < g.w_catch:
                self.state, self.t_state = BALANCE, 0
                self.n_catch += 1
                self.xi = 0.0
        elif self.state == BALANCE:
            if abs(th) > g.th_lost:
                self.state, self.t_state = SWING, 0
                self.e_adapt, self.w_last = g.e_ref, 0.0

        if self.state == SWING:
            a = self.swing(th, w)
        elif self.state == BALANCE:
            a = self.balance(th, w)
        else:
            self.a_cmd = self.u = 0.0
            self.a_prev = 0.0
            return 0.0
        self.a_cmd = a
        self.u = self.accel_to_duty(a)
        # para el observador: aceleración que realmente se espera (la pedida)
        self.a_prev = a
        return self.u
