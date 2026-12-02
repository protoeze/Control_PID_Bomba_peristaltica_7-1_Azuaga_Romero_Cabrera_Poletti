# Control PID de caudal de una bomba peristáltica

Proyecto de Sistemas de Control (curso 7-1): Azuaga, Romero, Cabrera, Poletti.

Un Arduino Nano controla el caudal de una bomba peristáltica movida por un motor de CC de 12 V.
Un sensor magnético **AS5600** mide el ángulo del eje cada 2 ms. Con eso se calcula la velocidad
y se cierra un lazo **PID** que maneja el motor por **PWM** a través de un MOSFET. El setpoint se
da en ml/min y se pasa a RPM con la constante de la bomba (8,1 ml por vuelta).

El sistema se maneja desde un encoder rotativo con pulsador y un LCD 16x2, o desde la PC por el
puerto serie (comandos de texto o el panel gráfico de `panel/`). También tiene un **modo ensayo**
a lazo abierto, que aplica escalones de PWM para identificar la planta.

## Contenido del repositorio

| Carpeta / archivo | Qué hay |
|---|---|
| `src/main.cpp` | Todo el firmware (PlatformIO + Arduino). |
| `platformio.ini` | Placa, velocidad del monitor serie y opciones de compilación. |
| `panel/` | Panel gráfico para la PC, en versión web (HTML) y Python. Ver [`panel/README.md`](panel/README.md). |
| `hardware/placa_control/` | Proyecto KiCad de la placa de control (esquemático + PCB) y `PCB_Control_PID.pdf` para imprimir. |
| `hardware/conector_AS5600/` | Proyecto KiCad de la placa adaptadora del sensor AS5600 (PCB, DXF y PDF). |
| `logs/` | Capturas del monitor serie (las genera PlatformIO automáticamente). |

Los proyectos de KiCad se abren con **KiCad 9** o más nuevo.

## 1. Hardware

### Materiales

| Ref. | Componente | Notas |
|---|---|---|
| A1 | Arduino **Nano (ATmega328P)** | El símbolo del esquemático dice "Nano Every", pero el firmware es para el **Nano clásico** (usa registros del ATmega328P). Un Nano Every **no** sirve sin cambiar el código. |
| Q2 | MOSFET IRLZ44N (nivel lógico) | Conmuta el motor del lado de masa. |
| D1 | Diodo BYV79-100 | Diodo de rueda libre en paralelo con el motor. |
| R2 | 470 Ω | Del pin D9 al gate. |
| R3 | 10 kΩ | Gate a GND: el motor queda apagado mientras el Arduino arranca. |
| R4, R5 | 4,7 kΩ | Pull-ups del bus I2C (SCL y SDA a +5 V). |
| J5 | Módulo step-down 12 V → 5 V | Alimenta el Arduino, el sensor y el LCD desde la fuente de 12 V. |
| — | Sensor AS5600 (módulo) + imán diametral | El imán va pegado en el extremo del eje de la bomba, centrado sobre el chip. |
| — | LCD 16x2 con adaptador I2C PCF8574 | Dirección 0x27 o 0x3F (se detecta sola). |
| — | Encoder rotativo con pulsador | Tipo KY-040 o encoder mecánico pelado. |
| — | Motor de CC 12 V + bomba peristáltica | |
| — | Fuente de 12 V | Debe dar la corriente del motor. |

### Conexiones de la placa de control

| Conector | Pines | Va a |
|---|---|---|
| J2 "12V" (bornera) | 1 = +12 V, 2 = GND | Fuente. |
| J1 "Motor_DC" (bornera) | 1 = drain del MOSFET, 2 = +12 V | Motor. Si gira al revés, invertir los cables del motor. |
| J5 "Step_down" (bornera) | 1 = +5 V, 2 = GND | Salida del step-down (ajustarla a 5,0 V **antes** de conectar el Arduino). |
| J3 "AS5600 (I2C)" (Molex 4 pines) | 1 = GND, 2 = +5 V, 3 = SCL, 4 = SDA | Placa adaptadora del AS5600 (mismo orden de pines). |
| J6 "LCD (I2C)" (Molex 4 pines) | 1 = **+5 V**, 2 = **GND**, 3 = SCL, 4 = SDA | LCD. **Ojo:** +5 V y GND están en orden distinto que en J3. |
| J7 (tira de 7 pines) | D2, D3, **D4, D5, D6**, D7, D8 | Encoder: **A → D4, B → D5, pulsador → D6**. El común del encoder va a GND. |

El encoder usa los pull-ups internos del Arduino, así que no necesita resistencias. En el
esquemático, la bornera J4 "Encoder" **no está unida** a los pines del Arduino: el encoder se
cablea a la tira J7, en los pines indicados.

La placa adaptadora del AS5600 lleva SCL y SDA al Molex y une el pin **DIR** del sensor con GND
(eso fija hacia qué lado cuenta el ángulo).

Otras notas:
- El bus I2C funciona a 100 kHz, porque el PCF8574 del LCD no acepta más.
- Cuando el Arduino está enchufado a la PC, el USB y el step-down alimentan los 5 V a la vez. Es
  lo habitual en el banco de pruebas. Ajustar bien el step-down a 5 V.

## 2. Software necesario

- **VS Code** con la extensión **PlatformIO IDE** (el proyecto la recomienda al abrirlo), o
  **PlatformIO Core** por línea de comandos.
- Driver USB-serie del Nano. Los clones con chip **CH340** necesitan el driver CH340 en Windows.
- Opcional: Chrome o Edge, o Python 3.10+, para el panel gráfico.

## 3. Compilar y cargar el firmware

Abrir esta carpeta en VS Code con PlatformIO y usar los botones *Build* / *Upload* / *Monitor*. Por
línea de comandos:

```
pio run                  # compilar
pio run -t upload        # compilar y cargar en el Nano
pio device monitor       # monitor serie a 250000 baudios (también guarda un .log en logs/)
```

Si la carga falla con errores `stk500_getsync` / `not in sync`, el Nano probablemente tiene el
bootloader viejo. En ese caso, cambiar en `platformio.ini` la línea `board = nanoatmega328new`
por `board = nanoatmega328`.

No cambiar `monitor_speed = 250000` ni `-D SERIAL_TX_BUFFER_SIZE=256`: el firmware los necesita
para que las líneas de datos salgan a tiempo.

## 4. Primera puesta en marcha

1. Con la bomba desconectada, alimentar con 12 V y verificar 5,0 V a la salida del step-down.
2. Cargar el firmware y abrir el monitor serie (o el panel gráfico). Al arrancar aparece la lista
   de comandos y un bloque `--- Estado ---`. Comprobar estas líneas:
   - `AS5600 (0x36): responde`
   - `Iman: detectado, OK`. Si dice *muy débil*, acercar el imán al sensor; si dice *muy fuerte*,
     alejarlo.
   - `LCD: responde en 0x27` (o `0x3F`).
   Este informe se puede repetir en cualquier momento con el comando `C`.
3. **Sentido de giro.** Entrar al modo ensayo (`E`), elegir 50 % (`5`) e iniciar con `U`. Las RPM
   tienen que salir **positivas**. Si salen negativas, poner `SENTIDO = -1` en `src/main.cpp` y
   volver a cargar.
4. **Encoder.** Salir del modo ensayo (`E`) y girar el encoder: cada clic tiene que mover el
   setpoint 10 ml/min (se ve en el LCD).
   - Si sube al girar a la izquierda, poner `ENC_SENTIDO -1`.
   - Si un clic mueve 20 o 5 ml/min, ajustar `PASOS_POR_CLICK`.
5. Iniciar el PID con el pulsador del encoder o con `B`. El caudal tiene que llegar al setpoint
   en pocos segundos.

## 5. Uso

### Controles locales
- **Encoder:** cambia el setpoint de a 10 ml/min (de 1050 a 1350 ml/min).
- **Pulsador:** inicia o detiene el PID.
- **LCD:** muestra setpoint y caudal medido arriba, y RPM y PWM abajo, con promedios del último
  segundo. Si hay una alarma, muestra `TRABADO` o `ERROR SENSOR`. En el modo ensayo muestra el
  PWM, las RPM y el tiempo.

### Comandos por el monitor serie (mayúscula o minúscula)

| Comando | Acción |
|---|---|
| `?` | Lista de comandos y estado actual. |
| `C` | Estado del AS5600, del imán, del LCD y contadores de errores. |
| `E` | Entra o sale del modo ensayo (al entrar se apaga el PID). |
| `S<valor>` + Enter | Setpoint en ml/min, de 1050 a 1350 (ej.: `S1200`). Solo en modo PID. |
| `B` | Inicia o detiene el PID. |
| `V` | Cambia la vista: rápida (una línea cada 10 ms) o lenta (una por segundo, promedios). |
| `5` `6` `7` `8` | Modo ensayo: PWM de 50 / 65 / 70 / 80 %. |
| `U` | Modo ensayo: inicia el ensayo. Durante la espera de 5 s lo cancela; después, lo termina. |

### Columnas de datos del PID

`t` (ms en vista rápida, s en vista lenta) · `SP` setpoint [ml/min] · `RPMref` referencia ·
`min / avg / max` velocidad dentro de la ventana [RPM] · `Q` caudal [ml/min] · `err` [RPM] ·
`PWM` [%] · `P`, `I`, `D` aporte de cada término [%]. `---` indica una ventana sin lectura válida
del sensor.

### Modo ensayo (lazo abierto)
Con `U`, el motor arranca al PWM elegido. Durante 5 s no se mide, para que pase el transitorio
de arranque. Después se imprime una fila cada 10 ms (`t`, RPM mín/prom/máx y PWM). Con `U` se
apaga el motor y se sigue midiendo 1 s de frenado. Al final se imprime un resumen con la
duración, la velocidad promedio, las vueltas y los errores I2C.

### Panel gráfico
`panel/panel_bomba.html` (Chrome/Edge, sin instalar nada) o `panel/panel_bomba.py`. Tienen botones
para todo lo anterior, gráficos en vivo y exportación a CSV. Instrucciones en
[`panel/README.md`](panel/README.md). **Antes de conectar el panel, cerrar el monitor de
PlatformIO.**

## 6. Parámetros del firmware

Están todos al principio de `src/main.cpp`:

| Parámetro | Valor | Significado |
|---|---|---|
| `KP`, `KI`, `KD` | 0,241 · 1,02 · 0,0018 | Ganancias del PID (sintonía por método lambda), en %/RPM. |
| `TS` | 0,01 s | Período de muestreo (ventana de 5 lecturas de 2 ms). |
| `ML_POR_VUELTA` | 8,1 | ml por vuelta de la bomba (Q = RPM × 8,1). Recalibrar si cambia la manguera. |
| `SP_MIN`, `SP_MAX`, `SP_INICIAL`, `SP_PASO` | 1050, 1350, 1200, 10 | Rango, valor inicial y paso del setpoint [ml/min]. |
| `SENTIDO` | 1 | Signo de la velocidad medida (−1 si las RPM salen negativas). |
| `ENC_SENTIDO`, `PASOS_POR_CLICK` | 1, 4 | Sentido y resolución del encoder. |
| `TRABADO_PWM`, `TRABADO_RPM`, `TRABADO_VENTANAS` | 95 %, 20 RPM, 1 s | Detección de motor trabado. |
| `INVALIDAS_MAX` | 5 | Ventanas seguidas sin lectura del sensor antes de apagar. |

Al iniciar el PID, el término integral se precarga con el PWM estimado para el setpoint, a partir
del ensayo a lazo abierto (50 % → 130,4 RPM, unas 3,33 RPM por cada %). Así el arranque no tiene
salto. La derivada se calcula sobre la medición, el anti-windup es por integración condicional y
la salida se limita a 0–100 %.

## 7. Protecciones y solución de problemas

| Síntoma / mensaje | Causa probable |
|---|---|
| `AVISO: motor trabado ...` / LCD `TRABADO` | PWM ≥ 95 % y menos de 20 RPM durante 1 s: manguera trabada, motor sin 12 V o MOSFET mal conectado. Se apaga el PID. |
| `AVISO: 5 ventanas seguidas sin lectura del AS5600` / LCD `ERROR SENSOR` | Cable del sensor flojo, falta alimentación del sensor o ruido del motor en el I2C. Revisar con `C`. |
| `Iman: NO detectado` | Imán ausente, mal centrado o demasiado lejos. |
| `AS5600 (0x36): NO responde` | SDA/SCL invertidos, falta +5 V o GND, o faltan los pull-ups. |
| `LCD: NO responde` | Revisar el conector J6 (el orden de +5 V y GND es distinto que en J3). El sistema funciona igual sin LCD. |
| `Errores de lectura I2C` crece | Ruido del motor: acortar o trenzar los cables I2C y alejarlos de los del motor. |
| `Lineas descartadas` crece | Normal en vista rápida si la PC no lee a tiempo. No afecta al control. |
| `Ventanas atrasadas` crece | Alguna tarea demoró la lectura del sensor (no debería pasar si no se modifica el firmware). |
| El panel no conecta / "puerto ocupado" | Está abierto el monitor de PlatformIO u otro programa en ese COM. |
| La carga falla (`not in sync`) | Ver la sección 3 (bootloader viejo) o el driver CH340. |

## 8. Notas para modificar el firmware

El firmware no usa ninguna espera bloqueante. La lectura del sensor cada 2 ms es lo único que tiene
horario fijo. Todas las demás tareas (serie, LCD, teclado) se reparten en pasos cortos y solo
arrancan si terminan antes de la próxima lectura (ver `hayTiempo()` y las constantes `T_*_US`).
Si se agrega código en `loop()`, respetar ese esquema. No usar `delay()`, `Serial.print()` de
números con decimales ni librerías de LCD bloqueantes.

Si se cambian los textos de los mensajes o las columnas, hay que actualizar también el panel
(`panel/protocolo.py` y el HTML), porque reconoce el estado del sistema leyendo esos textos.
