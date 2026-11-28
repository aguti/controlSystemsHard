/*
 * Control de posición PID de un motor DC Pololu 25D (12 V, 9.7:1, encoder magnético)
 * NUCLEO-F446RE + X-NUCLEO-IHM04A1. Escalón de media vuelta cada 2 s, siempre en el mismo sentido.
 *
 * Protocolo serie (460800 8N1, líneas terminadas en '\n'):
 *   run | stop | open <duty> <ms> | kp|ki|kd|tf|umax|ff|fband|izone|dband|vstall <v> | step <cuentas>
 *   period <ms> | log <div> | zero | get | enb <ms> (diagnóstico puente B, máx 100 ms)
 * Salida de datos:  D,<t_ms>,<ref>,<pos>,<u_x1000>,<flags>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board.h"
#include "control.h"
#include "motor.h"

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
    while (TXN - (tx_w - tx_r) < n) { __disable_irq(); tx_kick(); __enable_irq(); }  /* espera espacio */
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
    char b[256];
    snprintf(b, sizeof b,
             "P,kp=%.4f,ki=%.4f,kd=%.5f,tf=%.4f,umax=%.3f,ff=%.4f,fband=%.4f,izone=%.4f,dband=%.4f,vstall=%.3f,step=%.3f,period=%lu,log=%lu,mode=%d,pos=%ld\n",
             g_par.pid.kp, g_par.pid.ki, g_par.pid.kd, g_par.pid.tf, g_par.pid.umax, g_par.pid.ffric,
             g_par.pid.fband, g_par.pid.izone, g_par.pid.dband, g_par.pid.vstall, g_par.step_counts, (unsigned long)g_par.period_ms, (unsigned long)g_par.log_div,
             (int)control_mode(), (long)encoder_read());
    tx_puts(b);
}

static void handle_line(char *l)
{
    char cmd[16] = {0};
    float a = 0, b = 0;
    int n = sscanf(l, "%15s %f %f", cmd, &a, &b);
    if (n < 1) return;
    if (!strcmp(cmd, "run"))        control_set_mode(MODE_PID);
    else if (!strcmp(cmd, "stop"))  control_set_mode(MODE_IDLE);
    else if (!strcmp(cmd, "open") && n == 3) { g_par.open_duty = a; g_par.open_ms = (uint32_t)b; control_set_mode(MODE_OPEN); }
    else if (!strcmp(cmd, "enb") && n == 2 && a <= 100) { g_par.open_ms = (uint32_t)a; control_set_mode(MODE_ENB); }
    else if (!strcmp(cmd, "kp") && n == 2)    g_par.pid.kp = a;
    else if (!strcmp(cmd, "ki") && n == 2)    g_par.pid.ki = a;
    else if (!strcmp(cmd, "kd") && n == 2)    g_par.pid.kd = a;
    else if (!strcmp(cmd, "tf") && n == 2)    g_par.pid.tf = a;
    else if (!strcmp(cmd, "umax") && n == 2)  g_par.pid.umax = a;
    else if (!strcmp(cmd, "ff") && n == 2)    g_par.pid.ffric = a;
    else if (!strcmp(cmd, "fband") && n == 2) g_par.pid.fband = a;
    else if (!strcmp(cmd, "vstall") && n == 2) g_par.pid.vstall = a;
    else if (!strcmp(cmd, "dband") && n == 2) g_par.pid.dband = a;
    else if (!strcmp(cmd, "izone") && n == 2) g_par.pid.izone = a;
    else if (!strcmp(cmd, "step") && n == 2)  g_par.step_counts = a;
    else if (!strcmp(cmd, "period") && n == 2 && a >= 1) g_par.period_ms = (uint32_t)a;
    else if (!strcmp(cmd, "log") && n == 2)   g_par.log_div = (uint32_t)a;
    else if (!strcmp(cmd, "zero"))  encoder_zero();
    else if (!strcmp(cmd, "get"))   { }
    else { tx_puts("E,unknown\n"); return; }
    print_params();
}

int main(void)
{
    bsp_init();
    control_init();
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    tx_puts("I,pid_motor ready\n");
    control_set_mode(MODE_PID);   /* arranca solo: media vuelta cada 2 s */
    print_params();

    uint32_t last_drop = 0;
    char b[64];
    sample_t s;
    while (1) {
        if (line_ready) { handle_line(rxline); rx_n = 0; line_ready = false; }
        while (control_pop_sample(&s)) {
            snprintf(b, sizeof b, "D,%lu,%.2f,%ld,%d,%u\n", (unsigned long)s.t_ms, s.ref, (long)s.pos, s.u_m, s.flags);
            tx_puts(b);
        }
        if (control_take_fault()) tx_puts("F,ocd\n");
        if (control_dropped() != last_drop) { last_drop = control_dropped(); tx_puts("W,dropped\n"); }
    }
}
