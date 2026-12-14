# PID de posición para NUCLEO-F446RE

El motor responde al puente A de la X-NUCLEO-IHM04A1. El PWM de 20 kHz usa TIM3 en PB4/PB5. PA10 habilita el puente A y PC1 mantiene deshabilitado el puente B. TIM2 lee el encoder en PA0/PA1 en cuadratura ×4.

El PID se ejecuta cada 1 ms. Toma el cero al armarse y suma 232,32 cuentas a la consigna cada 2 s, equivalentes a 180° con una reductora de 9,68:1 y un encoder de 48 cuentas por vuelta del motor. Redondea la posición acumulada para evitar acumular el error de redondeo. Entre escalones continúa corrigiendo la posición y puede aplicar par en ambos sentidos.

- `make` compila el firmware con GNU Arm Embedded.
- `make flash` lo carga y verifica con OpenOCD y ST-LINK. La placa arranca parada.
- `make start` arma el controlador y empieza la secuencia periódica.
- `make stop` desarma el controlador y deshabilita el puente.
- `make bench` ejecuta un ensayo de unos 16 s, escribe `respuesta.csv` y desarma al terminar. Incluye dos perturbaciones simuladas modificando la cuenta del encoder por SWD. Ejecútalo con el controlador parado.

El CSV contiene tiempo en milisegundos, posición y consigna en cuentas, mando PWM en milésimas, estado y desplazamiento simulado del encoder. El estado 3 indica que el PID está activo. Los estados 5, 6 y 7 registran bloqueo, nivel bajo en la habilitación o desplazamiento significativo en dirección incorrecta, respectivamente.
