/*
 * Linear inverted pendulum — NUCLEO-F446RE + X-NUCLEO-IHM04A1
 * Cart drive, limit switches, homing, identification and pendulum control (swing-up + LQR).
 *
 * Serial protocol (460800 8N1, lines terminated by '\n'):
 *   stop                      motor disabled
 *   open <duty> <ms>          open loop (duty limited to umax)
 *   tail <ms>                 after 'open', keep logging <ms> with the motor braked (default 500)
 *   vel <counts/s> <ms>       velocity loop
 *   goto <counts>             move to a position
 *   sine <a m/s^2> <f Hz>     identification: sinusoidal cart acceleration (lasts 'sinems' ms, default 4000)
 *   run                       homing -> wait until the rod is still (= down) -> swing-up + LQR
 *   pset <name> <v> | pget | pdef   pendulum controller parameters (see pendulum.c)
 *   home                      finds both end stops and leaves the cart at the center (center = 0)
 *   ohome                     same but WITHOUT encoder: open loop, limit switches and timing
 *   ohduty <duty> | ohtime <ms>   duty and per-leg timeout of the open-loop homing
 *   umax|kvp|kvi|kx|vhome|vmax|backoff|tol|hdir|log <v>
 *   limdir <i> <+1|-1|0>      manually set the direction that leads to switch i
 *   zero | pzero | get
 * Output:
 *   D,<t_ms>,<pos>,<pend>,<vref>,<vel>,<u_x1000>,<flags>     (flags: bit0 LIM1, bit1 LIM2, bits4-7 state)
 *   P,...  parameters/status     L/R,... switch pressed/released     H,... homing     E,... end stop found
 *   Q,...  pendulum controller state changes
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "board.h"
#include "control.h"
#include "motor.h"
#include "pendulum.h"

#define TXN 8192u
static char txbuf[TXN];
static volatile uint32_t tx_w, tx_r, tx_len;
static char rxline[96];
static volatile uint32_t rx_n;
static volatile bool line_ready;
static uint8_t rx_byte;

static void tx_kick(void)
{
    if (huart2.gState != HAL_UART_STATE_READY || tx_r == tx_w) return;
    uint32_t start = tx_r % TXN;
    uint32_t n = tx_w - tx_r;
    if (start + n > TXN) n = TXN - start;
    tx_len = n;
    HAL_UART_Transmit_IT(&huart2, (uint8_t *)&txbuf[start], (uint16_t)n);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
    tx_r += tx_len;
    tx_len = 0;
    tx_kick();
}

static void tx_puts(const char *s)
{
    size_t n = strlen(s);
    while (TXN - (tx_w - tx_r) < n) { __disable_irq(); tx_kick(); __enable_irq(); }
    for (size_t i = 0; i < n; i++) txbuf[(tx_w + i) % TXN] = s[i];
    __disable_irq(); tx_w += n; __enable_irq();
    __disable_irq(); tx_kick(); __enable_irq();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    char c = (char)rx_byte;
    if (!line_ready) {
        if (c == '\n' || c == '\r') { if (rx_n) { rxline[rx_n] = 0; line_ready = true; } }
        else if (rx_n < sizeof(rxline) - 1) rxline[rx_n++] = c;
    }
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h)
{
    if (h->Instance == TIM6) control_tick();
}

static void print_params(void)
{
    char b[320];
    snprintf(b, sizeof b,
             "P,umax=%.3f,kvp=%.5f,kvi=%.5f,kx=%.2f,vhome=%.0f,vmax=%.0f,backoff=%ld,tol=%ld,hdir=%d,log=%lu,"
             "mode=%d,hs=%d,homed=%d,pos=%ld,pend=%ld,lim=%d%d,raw=%d%d,limdir=%d,%d,travel=%ld,%ld,ohduty=%.3f,ohs=%d,oT=%lu,%lu,tg=%lu/%lu/%lu/%lu,lv=%lx\n",
             g_par.umax, g_par.kvp, g_par.kvi, g_par.kx, g_par.vhome, g_par.vmax, (long)g_par.backoff,
             (long)g_par.tol, g_par.hdir, (unsigned long)g_par.log_div,
             (int)control_mode(), (int)control_home_state(), (int)control_homed(),
             (long)enc_motor(), (long)enc_pend(),
             limit_pressed(0), limit_pressed(1), limit_raw(0), limit_raw(1),
             limit_dir(0), limit_dir(1), (long)control_travel(0), (long)control_travel(1),
             g_par.oh_duty, (int)control_ohome_state(), (unsigned long)control_otravel(0), (unsigned long)control_otravel(1),
             (unsigned long)control_toggles(0), (unsigned long)control_toggles(1), (unsigned long)control_toggles(2),
             (unsigned long)control_toggles(3), (unsigned long)control_pinlevels());
    tx_puts(b);
}

static void print_pgains(void)
{
    char b[560];
    const volatile pgains_t *g = &g_pg;
    snprintf(b, sizeof b,
             "Q,k=%.3f/%.3f/%.3f/%.4f/%.3f,ximax=%.3f,k2ms=%lu,notch=%d,fcmode=%d,fck=%.2f,fcv=%.0f,fcvst=%.0f,dith=%.3f/%lu,kv=%.6f,umax=%.2f,ke=%.4f,eref=%.3f,estep=%.3f,emax=%.3f,aswing=%.2f,"
             "kpx=%.2f,kdx=%.2f,xsoft=%.3f,kick=%.2f,kickms=%lu,thcatch=%.1f,wcatch=%.2f,thlost=%.1f,abal=%.2f,xfault=%.3f,"
             "brk=%d,xstop=%.3f,astop=%.1f,abrk=%.1f,kbrk=%.1f,vbrk=%.3f,xcatch=%.3f,"
             "settle=%lu/%ld,runlog=%lu\n",
             g->k[0], g->k[1], g->k[2], g->k[3], g->k[4], g->xi_max, (unsigned long)g->k2_ms, g->notch_on, g->fc_mode, g->fc_k, g->fc_v, g->fc_vst, g->dith_a, (unsigned long)g->dith_ms, g->kv, g->umax, g->ke, g->e_ref, g->e_step, g->e_max, g->a_swing,
             g->kpx_sw, g->kdx_sw, g->x_soft, g->kick_a, (unsigned long)g->kick_ms, g->th_catch * 57.2958f, g->w_catch,
             g->th_lost * 57.2958f, g->a_bal, g->x_fault,
             g->brk_on, g->x_stop, g->a_stop, g->a_brk, g->k_brk, g->v_brk_end, g->x_catch,
             (unsigned long)g_par.settle_ms, (long)g_par.settle_cnt, (unsigned long)g_par.run_log_div);
    tx_puts(b);
}

static void handle_line(char *l)
{
    char cmd[16] = {0};
    float a = 0, b = 0;
    int n = sscanf(l, "%15s %f %f", cmd, &a, &b);
    if (n < 1) return;
    if (!strcmp(cmd, "pset")) {             /* pset <name> <value>: pendulum controller parameters */
        char name[16] = {0};
        float v;
        if (sscanf(l, "%*s %15s %f", name, &v) == 2) {
            if (!strcmp(name, "settle")) g_par.settle_ms = (uint32_t)v;
            else if (!strcmp(name, "settlecnt")) g_par.settle_cnt = (int32_t)v;
            else if (!strcmp(name, "runlog")) g_par.run_log_div = (uint32_t)v;
            else if (control_mode() == MODE_RUN || pend_param_set(name, v) != 0) { tx_puts("X,pset\n"); return; }
        } else { tx_puts("X,pset\n"); return; }
        print_pgains();
        return;
    }
    if (!strcmp(cmd, "pget"))  { print_pgains(); return; }
    if (!strcmp(cmd, "pdef"))  { if (control_mode() != MODE_RUN) pend_gains_default(); print_pgains(); return; }
    if (!strcmp(cmd, "stop"))       control_set_mode(MODE_IDLE);
    else if (!strcmp(cmd, "open") && n == 3) { g_par.open_duty = a; g_par.open_ms = (uint32_t)b; control_set_mode(MODE_OPEN); }
    else if (!strcmp(cmd, "tail") && n == 2 && a >= 0 && a <= 60000) g_par.open_tail = (uint32_t)a;
    else if (!strcmp(cmd, "vel") && n == 3)  { g_par.vel_ref = a; g_par.vel_ms = (uint32_t)b; control_set_mode(MODE_VEL); }
    else if (!strcmp(cmd, "goto") && n == 2) { g_par.goto_pos = (int32_t)a; control_set_mode(MODE_GOTO); }
    else if (!strcmp(cmd, "home"))  control_set_mode(MODE_HOME);
    else if (!strcmp(cmd, "run"))   control_set_mode(MODE_RUN);
    else if (!strcmp(cmd, "sine") && n == 3 && fabsf(a) <= 6.0f && b > 0.0f && b <= 50.0f) {
        g_par.sine_a = a; g_par.sine_f = b; control_set_mode(MODE_SINE);
    }
    else if (!strcmp(cmd, "sinems") && n == 2 && a >= 500 && a <= 20000) g_par.sine_ms = (uint32_t)a;
    else if (!strcmp(cmd, "ohome")) control_set_mode(MODE_OHOME);
    else if (!strcmp(cmd, "ohduty") && n == 2 && a > 0 && a <= 1) g_par.oh_duty = a;
    else if (!strcmp(cmd, "ohtime") && n == 2 && a >= 1000) g_par.oh_timeout = (uint32_t)a;
    else if (!strcmp(cmd, "umax") && n == 2 && a >= 0 && a <= 1) g_par.umax = a;
    else if (!strcmp(cmd, "kvp") && n == 2)  g_par.kvp = a;
    else if (!strcmp(cmd, "kvi") && n == 2)  g_par.kvi = a;
    else if (!strcmp(cmd, "kx") && n == 2)   g_par.kx = a;
    else if (!strcmp(cmd, "vhome") && n == 2) g_par.vhome = a;
    else if (!strcmp(cmd, "vmax") && n == 2) g_par.vmax = a;
    else if (!strcmp(cmd, "backoff") && n == 2) g_par.backoff = (int32_t)a;
    else if (!strcmp(cmd, "tol") && n == 2)  g_par.tol = (int32_t)a;
    else if (!strcmp(cmd, "hdir") && n == 2) g_par.hdir = a >= 0 ? 1 : -1;
    else if (!strcmp(cmd, "log") && n == 2)  g_par.log_div = (uint32_t)a;
    else if (!strcmp(cmd, "limdir") && n == 3 && (a == 0 || a == 1)) limit_set_dir((int)a, b > 0 ? 1 : (b < 0 ? -1 : 0));
    else if (!strcmp(cmd, "zero"))  enc_motor_set(0);
    else if (!strcmp(cmd, "pzero")) enc_pend_zero();
    else if (!strcmp(cmd, "get"))   { }
    else if (!strcmp(cmd, "tgz"))   control_toggles_zero();
    else { tx_puts("X,unknown\n"); return; }
    print_params();
}

static const char *fail_txt(int32_t c)
{
    switch (c) {
    case 1: return "same limit switch twice";
    case 2: return "stall while seeking end stop (no limit switch?)";
    case 3: return "timeout seeking end stop";
    case 4: return "stall while backing off the switch";
    case 5: return "timeout backing off the switch";
    case 6: return "timeout going to center";
    default: return "?";
    }
}

int main(void)
{
    bsp_init();
    control_init();
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    tx_puts("I,pendulum ready\n");
    print_params();

    uint32_t last_drop = 0;
    char b[128];
    sample_t s;
    event_t e;
    while (1) {
        if (line_ready) { handle_line(rxline); rx_n = 0; line_ready = false; }
        while (control_pop_sample(&s)) {
            snprintf(b, sizeof b, "D,%lu,%ld,%ld,%d,%d,%d,%u\n", (unsigned long)s.t_ms, (long)s.pos, (long)s.pend,
                     s.vref, s.vel, s.u_m, s.flags);
            tx_puts(b);
        }
        while (control_pop_event(&e)) {
            switch (e.code) {
            case 'L': snprintf(b, sizeof b, "L,lim%ld pressed,pos=%ld,dir=%ld\n", (long)e.a + 1, (long)e.b, (long)e.c); break;
            case 'R': snprintf(b, sizeof b, "R,lim%ld released,pos=%ld\n", (long)e.a + 1, (long)e.b); break;
            case 'E': snprintf(b, sizeof b, "E,end stop lim%ld at pos=%ld (direction %+ld)\n", (long)e.a + 1, (long)e.b, (long)e.c); break;
            case 'H':
                if (e.a == H_FAIL) snprintf(b, sizeof b, "H,FAIL,pos=%ld,%s\n", (long)e.b, fail_txt(e.c));
                else snprintf(b, sizeof b, "H,phase=%ld,pos=%ld\n", (long)e.a, (long)e.b);
                break;
            case 'C': snprintf(b, sizeof b, "C,center: lim1=%ld lim2=%ld (counts from center), err=%ld\n", (long)e.a, (long)e.b, (long)e.c); break;
            case 'G': snprintf(b, sizeof b, "G,goto done pos=%ld err=%ld%s\n", (long)e.a, (long)e.b, e.c ? " TIMEOUT" : ""); break;
            case 'O':
                if (e.a == O_FAIL) snprintf(b, sizeof b, "O,FAIL,t=%ld ms,%s\n", (long)e.b, fail_txt(e.c));
                else if (e.a == O_DONE) snprintf(b, sizeof b, "O,DONE at center,t=%ld ms\n", (long)e.b);
                else snprintf(b, sizeof b, "O,phase=%ld,t=%ld ms,direction=%+ld\n", (long)e.a, (long)e.b, (long)e.c);
                break;
            case 'e': snprintf(b, sizeof b, "e,end stop lim%ld reached,t=%ld ms,direction=%+ld\n", (long)e.a + 1, (long)e.b, (long)e.c); break;
            case 'P':
                if (e.a == R_HOME) snprintf(b, sizeof b, "P,RUN: seeking end stops\n");
                else if (e.a == R_SETTLE) snprintf(b, sizeof b, "P,RUN: cart centered, waiting for the rod to be still\n");
                else if (e.a == R_CTRL) snprintf(b, sizeof b, "P,RUN: rod still -> down = 0, control starts (x=%ld)\n", (long)e.b);
                else snprintf(b, sizeof b, "P,RUN: FAIL the rod does not settle (pend=%ld)\n", (long)e.b);
                break;
            case 'Q':
                if (e.a == PS_FAULT && e.c == 32767)
                    snprintf(b, sizeof b, "Q,state=FAULT,pos=%ld (limit switch)\n", (long)e.b);
                else
                    snprintf(b, sizeof b, "Q,state=%s,pos=%ld,theta=%.1f deg%s\n",
                             e.a == PS_SWING ? "SWING" : (e.a == PS_BALANCE ? "BALANCE" : (e.a == PS_BRAKE ? "BRAKE" : "FAULT")),
                             (long)e.b, (double)e.c / 10.0, e.a == PS_FAULT ? " (|x| > xfault)" : "");
                break;
            case 'T': snprintf(b, sizeof b, "T,travel %s = %ld ms\n", e.a == 0 ? "A->B" : "B->A", (long)e.b); break;
            case 'S': snprintf(b, sizeof b, "S,stall pos=%ld\n", (long)e.a); break;
            default:  snprintf(b, sizeof b, "?,%c\n", e.code); break;
            }
            tx_puts(b);
        }
        if (control_dropped() != last_drop) { last_drop = control_dropped(); tx_puts("W,dropped\n"); }
    }
}
