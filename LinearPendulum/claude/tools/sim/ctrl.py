"""Pendulum controller — 1:1 reference of what runs in the firmware (Core/Src/pendulum.c).

Inputs every 1 ms: cart and pendulum counts (integers). Output: duty in [-1, 1].
Everything in SI inside the controller: x (m), v (m/s), theta (rad, 0 = upright), omega (rad/s), a (m/s^2).
"""
import math
from dataclasses import dataclass, field

from params import CNT_PER_M, RAD_PER_CNT, TS, K_CART, TAU_CART, U0_CART, W0, C_VISC, B, US_CART, UK0_CART, VS_CART

# state machine states
SWING, BALANCE, FAULT, BRAKE = 1, 2, 3, 4


class Biquads:
    """Cascade of biquads (transposed direct form II), scipy sos coefficients (b0 b1 b2 1 a1 a2)."""
    def __init__(self, sos):
        self.sos = [tuple(float(v) for v in sec) for sec in sos]
        self.z = [[0.0, 0.0] for _ in self.sos]

    def reset(self, y):
        # steady state for a constant input y (unit DC gain per section)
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
    # LQR (a = -K s), s = [x, v, theta, omega, xi]  (xi = integral of x)
    k: tuple = None
    k2: tuple = None        # gains right after the catch (None = design default, () = disabled)
    k2_ms: int = 1000
    # inner-loop friction compensation: 0 = U0 tanh(vref/100) (original);
    # 1 = stiction-aware: fc_k tanh(vref/fc_v) [uk(v) + (US - UK0) exp(-|v|/fc_vst)]
    fc_mode: int = 0
    fc_k: float = 1.0
    fc_v: float = 100.0
    fc_vst: float = 30.0
    # dither while balancing: square wave of amplitude dith_a (duty), half period dith_ms
    dith_a: float = 0.0
    dith_ms: int = 4
    afilt: tuple = None                 # sos of the filter on the requested balance acceleration (None = default notch, () = none)
    xi_max: float = 0.2                 # integral limit (m*s), anti-windup: covers up to ~2 deg of angle zero error
    # observers (predictor-corrector)
    lx1: float = 0.2696
    lx2: float = 21.13
    lp1: float = 0.2222
    lp2: float = 13.94
    # inner acceleration loop
    kv: float = 3.0 / K_CART            # duty per (count/s) of velocity error (10/K oscillates at 12 Hz on the rig)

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
    ke: float = 0.03                    # energy gain
    e_ref: float = 0.0                  # initial energy target (fraction of 2 w0^2 above "upright")
    e_step: float = 0.01                # raise e_ref by this if the rod turns back near the top without a catch
    e_max: float = 0.10
    a_swing: float = 4.0                # maximum swing-up acceleration (m/s^2)
    kpx_sw: float = 15.0                # cart centering during swing-up: a += -kpx x - kdx v
    kdx_sw: float = 6.0
    x_soft: float = 0.13                # beyond this the swing-up does not push outwards
    kick_a: float = 2.0                 # initial kick (m/s^2)
    kick_ms: int = 120
    # switching
    th_catch: float = math.radians(20)
    w_catch: float = 4.0
    th_lost: float = math.radians(40)
    a_bal: float = 10.0                 # maximum balance acceleration
    # safety
    x_fault: float = 0.19               # max |x| (the limit switches are at 0.2175)
    # recovery: if while balancing the cart could not stop before x_stop, give up balancing,
    # brake the cart (BRAKE) and go back to the swing-up. brk_on = 0 disables it (previous behaviour).
    brk_on: int = 1
    x_stop: float = 0.18                # maximum predicted stop point (m)
    a_stop: float = 6.0                 # deceleration assumed for the prediction (m/s^2), conservative
    a_brk: float = 10.0                 # deceleration requested while braking
    k_brk: float = 30.0                 # a = -k_brk v (saturated at a_brk)
    v_brk_end: float = 0.05             # end of braking (m/s)
    x_catch: float = 0.14               # with brk_on, only catch if the predicted stop point |x_pred| < x_catch


@dataclass
class Controller:
    g: Gains = field(default_factory=Gains)
    state: int = SWING
    t_state: int = 0
    # observers
    xh: float = 0.0
    vh: float = 0.0
    ph: float = 0.0          # phi (rad from hanging, encoder direction)
    wh: float = 0.0
    # inner loop
    vref: float = 0.0        # counts/s
    a_prev: float = 0.0
    # logging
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
        # cart
        xp = self.xh + TS * self.vh + 0.5 * TS * TS * a
        vp = self.vh + TS * a
        e = xc / CNT_PER_M - xp
        self.xh, self.vh = xp + g.lx1 * e, vp + g.lx2 * e
        # pendulum (nonlinear model as predictor)
        alpha = -W0 * W0 * math.sin(self.ph) - C_VISC * self.wh - B * a * math.cos(self.ph)
        pp = self.ph + TS * self.wh + 0.5 * TS * TS * alpha
        wp = self.wh + TS * alpha
        e = pc * RAD_PER_CNT - pp
        self.ph, self.wh = pp + g.lp1 * e, wp + g.lp2 * e

    def swing(self, th, w):
        g = self.g
        # energy (E = 0 upright at rest, -2 w0^2 hanging at rest)
        E = 0.5 * w * w + W0 * W0 * (math.cos(th) - 1.0)
        self.energy = E
        # adaptive energy target: if the pendulum turns back in the upper half without entering
        # the catch window, it lacks energy (model error, friction) -> raise the target
        if w * self.w_last < 0 and abs(th) < math.pi / 2:
            self.e_adapt = min(self.e_adapt + g.e_step, g.e_max)
        self.w_last = w
        e_ref = self.e_adapt * 2 * W0 * W0
        if self.t_state < g.kick_ms and abs(w) < 0.5:
            a = g.kick_a
        else:
            # dE/dt = w (b a cos th - friction): push in the direction that increases the energy
            a = g.ke * (e_ref - E) * B * w * math.cos(th)
            a = sat(a, g.a_swing)
        # cart centering and soft zone near the ends
        a += -g.kpx_sw * self.xh - g.kdx_sw * self.vh
        if (self.xh > g.x_soft and a > 0) or (self.xh < -g.x_soft and a < 0):
            a = -g.kpx_sw * 3 * (self.xh - math.copysign(g.x_soft, self.xh)) - g.kdx_sw * self.vh
        return sat(a, g.a_swing)

    def balance(self, th, w):
        k = self.g.k
        if self.g.k2 is not None and self.t_state < self.g.k2_ms:
            # after the catch: stiff gains blended linearly into the nominal ones over k2_ms
            f = self.t_state / self.g.k2_ms
            k = [f * a + (1 - f) * b for a, b in zip(self.g.k, self.g.k2)]
        a = -(k[0] * self.xh + k[1] * self.vh + k[2] * th + k[3] * w)
        if len(k) > 4:
            self.xi = sat(self.xi + TS * self.xh, self.g.xi_max)
            a -= k[4] * self.xi
        return sat(a, self.g.a_bal)

    def accel_to_duty(self, a):
        """Inner loop: tracks the requested acceleration by inverting the cart model."""
        g = self.g
        ac = a * CNT_PER_M                              # counts/s^2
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
        if abs(u) > g.umax:                             # anti-windup: the reference tracks the measurement
            u = sat(u, g.umax)
            self.vref = vmeas
        return u

    def step(self, xc, pc):
        """One 1 ms tick. Returns the duty."""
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
        # for the observer: the acceleration actually expected (the requested one)
        self.a_prev = a
        return self.u
