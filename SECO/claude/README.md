# Control PID de posición — NUCLEO-F446RE + X-NUCLEO-IHM04A1 + Pololu 25D

El motor da un escalón de **media vuelta (180°) cada 2 s, siempre en el mismo sentido**.
El firmware arranca solo al alimentar la placa. El LED LD2 parpadea a 1 Hz mientras el lazo de control está activo.

![respuesta](docs/respuesta.png)

## Resultados (validación de 60 s, 31 escalones, `logs/final_60s.csv`)

| Métrica | Requisito | Medido |
|---|---|---|
| Sobreoscilación | < 5 % | **1,3 %** como máximo |
| Tiempo de establecimiento (±5 %) | < 0,5 s | **0,18 s** como máximo |
| Tiempo de establecimiento (±2 %) | — | 0,28 s como máximo, 0,21 s de media |
| Error en régimen permanente | — | ≤ 1,4 cuentas (≈ 1,1°) |

## Hardware y pinout

| Señal | Pin | Periférico |
|---|---|---|
| IN1A / IN2A (puente A, **donde está el motor**) | D5 = PB4 / D4 = PB5 | TIM3 CH1/CH2, PWM a 20 kHz |
| EN/OCD A | D2 = PA10 | GPIO **push-pull** a 1 |
| EN/OCD B | A4 = PC1 | GPIO a 0: el puente B está siempre deshabilitado |
| Encoder A / B | PA0 / PA1 | TIM2, modo encoder x4 |
| UART | PA2 / PA3 | USART2 → ST-LINK VCP `/dev/ttyACM0`, 460800 baudios |
| LED | PA5 (LD2) | 1 Hz |

Notas:
- En la IHM04A1, las entradas IN1B/IN2B del puente B son A0/A1, es decir, las mismas líneas que el encoder. Por eso el motor solo puede ir en el canal A, y el puente B se mantiene deshabilitado.
- El pin EN tiene que estar en **push-pull**. Con open-drain y el pull-up interno el pin se lee a 1, pero el L6206 no se habilita.
- Resolución: 48 cuentas por vuelta del motor × 9,7 = **465,6 cuentas por vuelta de la salida**, así que media vuelta son 232,8 cuentas. La consigna se acumula con decimales, para que no haya deriva a largo plazo, y el lazo sigue la cuenta entera más próxima.

## Modelo identificado (escalones en lazo abierto)

G(s) = K / (s (τ s + 1)), con K ≈ 48 rad/s por unidad de duty (en la salida) y τ ≈ 34 ms. Zona muerta por rozamiento ≈ 0,03 de duty.

## Controlador (`Core/Src/pid.c`), Ts = 1 ms

- **PD por asignación de polos** con ζ = 1 y ωn = 35 rad/s: Kp = τωn²/K = 0,87 duty/rad y Kd = (2ζωnτ − 1)/K = 0,0287 duty·s/rad. La derivada se calcula sobre la medida (sin pico al cambiar la consigna) y se filtra con Tf = 8 ms.
- **Compensación de rozamiento seco:** ±0,03 de duty cuando hay error.
- **Integral antiatasco:** Ki = 20, con |e| < 0,1 rad. Solo integra cuando el eje está parado (|ω| < 0,6 rad/s) fuera de la banda muerta. Así corrige el rozamiento estático sin acumular durante el recorrido. Lleva además antiwindup por integración condicional cuando la salida satura.
- **Banda muerta de ±1 cuenta:** dentro de ella se mantiene solo el par integral congelado. Esto elimina el ciclo límite entre dos cuentas, provocado por la cuantización del encoder y el cogging del motor.
- Saturación |u| ≤ 1. Accionamiento signo-magnitud: un IN con PWM y el otro a 0, con lo que el puente frena cuando u = 0.

## Uso

```bash
make            # compila (arm-none-eabi-gcc, HAL STM32F4 en Drivers/)
make flash      # carga con OpenOCD + ST-LINK

python3 tools/pidctl.py cmd get                           # parámetros actuales
python3 tools/pidctl.py rec -d 10 -o logs/x.csv stop zero run   # registra 10 s
python3 tools/pidctl.py metrics logs/x.csv                # OS, tr, ts y error de cada escalón
python3 tools/plot.py logs/x.csv -o docs/x.png            # gráfica
python3 tools/pidctl.py mon                               # posición en vivo (girar el eje a mano)
python3 tools/pidctl.py rec -d 2 -o logs/ol.csv zero "open 0.4 600"   # escalón en lazo abierto
```

Comandos serie: `run`, `stop`, `zero`, `get`, `open <duty> <ms>`, `kp|ki|kd|tf|umax|ff|fband|izone|dband|vstall <v>`, `step <cuentas>`, `period <ms>`, `log <div>`.
Los cambios hechos por serie se pierden al reiniciar. Los valores por defecto están en `Core/Src/control.c`.
