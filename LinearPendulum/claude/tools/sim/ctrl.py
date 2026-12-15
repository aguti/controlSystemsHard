"""Controlador del péndulo — réplica 1:1 de lo que va al firmware (Core/Src/pendulum.c).

Entradas cada 1 ms: cuentas del carro y del péndulo (enteros). Salida: duty en [-1, 1].
Todo en SI dentro del controlador: x (m), v (m/s), theta (rad, 0 = arriba), omega (rad/s), a (m/s^2).
"""
import math
from dataclasses import dataclass, field

from params import CNT_PER_M, RAD_PER_CNT, TS, K_CART, TAU_CART, U0_CART, W0, C_VISC, B, US_CART, UK0_CART, VS_CART

# estados de la máquina
SWING, BALANCE, FAULT, BRAKE = 1, 2, 3, 4


class Biquads:
    """Cascada de biquads (forma directa II transpuesta), coeficientes sos de scipy (b0 b1 b2 1 a1 a2)."""
    def __init__(self, sos):
        self.sos = [tuple(float(v) for v in sec) for sec in sos]
        self.z = [[0.0, 0.0] for _ in self.sos]

    def reset(self, y):
        # estado de régimen permanente con entrada constante y (ganancia DC unidad por sección)
        for i, (b0, b1, b2, _, a1, a2) in enumerate(self.sos):
            self.z[i][1] = b2 * y - a2 * y
            self.z[i][0] = b1 * y - a1 * y + self.z[i][1]

    def step(self, x):
        for i, (b0, b1, b2, _, a1, a2) in enumerate(self.sos):
            z = self.z[i]
            y = b0 * x + z[0]
            z[0] = b1 * x - a1 * y + z[1]
            z[1] = b2 * x - a2 * y
            x = y
        return x


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def sat(x, m):
    return m if x > m else (-m if x < -m else x)


def default_afilt():
    from scipy import signal
    import design
    b, a = signal.iirnotch(design.NOTCH_F, design.NOTCH_Q, fs=1 / TS)
    return tuple(map(tuple, signal.tf2sos(b, a)))


@dataclass
class Gains:
    # LQR (a = -K s), s = [x, v, theta, omega, xi]  (xi = integral de x)
    k: tuple = None
    # compensación de rozamiento del lazo interno: 0 = U0 tanh(vref/100) (original);
    # 1 = consciente del estático: fc_k tanh(vref/fc_v) [uk(v) + (US - UK0) exp(-|v|/fc_vst)]
    k2: tuple = None        # ganancias tras la captura (None = no)
    k2_ms: int = 1000
    fc_mode: int = 0
    fc_k: float = 1.0
    fc_v: float = 100.0
    fc_vst: float = 30.0
    # dither en equilibrio: onda cuadrada de amplitud dith_a (duty), semiperiodo dith_ms
    dith_a: float = 0.0
    dith_ms: int = 4
    afilt: tuple = None                 # sos del filtro sobre la aceleración pedida en equilibrio (None = sin filtro)
    xi_max: float = 0.2                 # límite de la integral (m·s), anti-windup: compensa hasta ~2 deg de error del cero
    # observadores (predictor-corrector)
    lx1: float = 0.2696
    lx2: float = 21.13
    lp1: float = 0.2222
    lp2: float = 13.94
    # lazo interno de aceleración
    kv: float = 3.0 / K_CART            # duty por (cuenta/s) de error de velocidad (10/K oscila a 12 Hz en la maqueta)

    def __post_init__(self):
        if self.afilt is None:
            self.afilt = default_afilt()
        import design
        if self.k is None:
            self.k = tuple(design.lqr()[0])
        if self.k2 is None:
            self.k2, self.k2_ms = tuple(design.lqr_k2()), design.K2_MS
        elif self.k2 == ():
            self.k2 = None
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
    # recuperación: si en equilibrio el carro no podría pararse antes de x_stop, se renuncia al equilibrio,
    # se frena el carro (BRAKE) y se vuelve al swing-up. brk_on = 0 lo desactiva (comportamiento anterior).
    brk_on: int = 1
    x_stop: float = 0.18                # punto de parada previsto máximo (m)
    a_stop: float = 6.0                 # deceleración supuesta para la previsión (m/s^2), conservadora
    a_brk: float = 10.0                 # deceleración pedida al frenar
    k_brk: float = 30.0                 # a = -k_brk v (saturada a a_brk)
    v_brk_end: float = 0.05             # fin del frenado (m/s)
    x_catch: float = 0.14               # con brk_on, sólo se captura si el punto de parada previsto |x_pred| < x_catch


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
    filt: object = None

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
        if self.g.k2 is not None and self.t_state < self.g.k2_ms:
            # tras la captura: ganancias rígidas que pasan linealmente a las nominales en k2_ms
            f = self.t_state / self.g.k2_ms
            k = [f * a + (1 - f) * b for a, b in zip(self.g.k, self.g.k2)]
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
        if g.fc_mode == 0:
            ufc = U0_CART * math.tanh(self.vref / 100.0)
        else:
            av = abs(vmeas)
            uf = U0_CART - (U0_CART - UK0_CART) * math.exp(-av / VS_CART) + (US_CART - UK0_CART) * math.exp(-av / g.fc_vst)
            ufc = g.fc_k * math.tanh(self.vref / g.fc_v) * uf
        u = (TAU_CART * ac + self.vref) / K_CART + ufc + g.kv * (self.vref - vmeas)
        if self.state == BALANCE and g.dith_a > 0:
            u += g.dith_a if (self.t_state // g.dith_ms) % 2 else -g.dith_a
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
        x_pred = self.xh + self.vh * abs(self.vh) / (2 * g.a_stop)
        if self.state == SWING:
            if abs(th) < g.th_catch and abs(w) < g.w_catch and (not g.brk_on or abs(x_pred) < g.x_catch):
                self.state, self.t_state = BALANCE, 0
                self.n_catch += 1
                self.xi = 0.0
                self.filt = Biquads(g.afilt) if len(g.afilt) else None
                if self.filt:
                    self.filt.reset(self.a_prev)
        elif self.state == BALANCE:
            if g.brk_on and (abs(x_pred) > g.x_stop or abs(th) > g.th_lost):
                self.state, self.t_state = BRAKE, 0
            elif abs(th) > g.th_lost:
                self.state, self.t_state = SWING, 0
                self.e_adapt, self.w_last = g.e_ref, 0.0
        elif self.state == BRAKE:
            if abs(self.vh) < g.v_brk_end:
                self.state, self.t_state = SWING, 0
                self.e_adapt, self.w_last = g.e_ref, 0.0

        if self.state == SWING:
            a = self.swing(th, w)
        elif self.state == BALANCE:
            a = self.balance(th, w)
            if self.filt:
                a = sat(self.filt.step(a), g.a_bal)
        elif self.state == BRAKE:
            a = sat(-g.k_brk * self.vh, g.a_brk)
        else:
            self.a_cmd = self.u = 0.0
            self.a_prev = 0.0
            return 0.0
        self.a_cmd = a
        self.u = self.accel_to_duty(a)
        # para el observador: aceleración que realmente se espera (la pedida)
        self.a_prev = a
        return self.u
