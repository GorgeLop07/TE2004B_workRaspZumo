# Cómo funciona el sistema (estado al 2 de diciembre de 2026)

Este documento describe lo que hoy funciona en el robot y cómo se conecta con la parte del campo gris (color) y el
audio. Complementa a `ARQUITECTURA.md`. En la parte del Zumo, este documento es el vigente: el Zumo ya corre sobre
FreeRTOS y la vuelta se guía con una estimación de pose.

## 1. Resumen

- El **Zumo 2040** corre **FreeRTOS SMP** (V11.1.0) en sus **dos núcleos**, con cuatro tareas.
- La **Pico 2 W** recibe la pose de la cámara por Wi-Fi y detecta los tonos con el micrófono. Manda las dos cosas al
  Zumo por **CAN** a 500 kbps.
- La vuelta P14 → P1 → … → P14 se completa en **~18 s** con un error lateral medio de **~14 mm**. La primera vuelta
  medida tardaba 34.4 s con 57 mm de error medio. Los registros están en `experimentos/vueltas/`.
- Después de la vuelta, el mismo firmware lleva al robot al centro del campo gris y entra al **modo sonido**:
  1. Gira 360° para calibrar los sensores.
  2. Espera un tono.
  3. Avanza hacia el lado blanco o negro siguiendo el gradiente de gris.

  Esta parte está implementada y portada a FreeRTOS, pero la secuencia completa después de la vuelta todavía no se
  ha validado en la versión con FreeRTOS (ver §7).

```
Cámara (ArUco) --UDP/Wi-Fi--> Pico 2 W core 0 --CAN 0x101 pose (+ edad de la muestra)--> Zumo: CanTask
Micrófono --ADC+DMA--> Pico 2 W core 1 (FIR/IIR + Goertzel) --cola--> core 0 --CAN 0x102 tono--> Zumo: CanTask
Encoders (PIO) + motores ---------------------------------------------------------> Zumo: ControlTask (núcleo 0)
5 sensores de reflectancia ------------------------------------------------------> Zumo: GrayTask (núcleo 1)
```

## 2. Zumo: tareas de FreeRTOS

| Tarea | Núcleo | Prioridad | Periodo | Qué hace |
|---|---|---|---|---|
| `Can` | 0 | 5 | 5 ms | Es la única que usa el SPI y el MCP2515. Vacía los buffers de recepción y manda lo que piden las demás tareas. |
| `Control` | 0 | 4 | 10 ms | Encoders, estimación de pose, máquina de estados, seguimiento de ruta, motores, teclas y botón A. |
| `Gray` | 1 | 3 | 20 ms | Lee los 5 sensores de reflectancia. La lectura apaga interrupciones hasta 5 ms, por eso vive sola en el núcleo 1. |
| `Monitor` | 1 | 1 | 1 s | Línea de estado por USB, mensajes de log y tabla de CPU por tarea (tecla `T`). |

Las prioridades son *rate-monotonic*: la tarea de periodo más corto tiene la prioridad más alta. Los periodos se
cumplen con `vTaskDelayUntil`.

Comunicación entre tareas:

| De → a | Mecanismo | Por qué |
|---|---|---|
| Can → Control (pose 0x101) | *Mailbox* (cola de 1, `xQueueOverwrite`) | Solo importa la pose más nueva. |
| Can → Control (tono 0x102) | Cola FIFO | Son eventos y no se puede perder ninguno. |
| Control → Can (tramas a enviar) | Cola FIFO | Así solo una tarea toca el SPI y no hace falta mutex en el bus. |
| Gray ↔ Control (muestra de gris) | Mutex alrededor de la última muestra | Se escribe en el núcleo 1 y se lee en el núcleo 0. |
| Control → Monitor | *Mailbox* de estado, cola de log y semáforo binario para la tabla de tareas | Imprimir por USB es lento y queda fuera del lazo de control. |

Si una tarea desborda su pila o falla la memoria, los *hooks* detienen los motores.

Carga medida con la tabla de tareas en la pista:

| Tarea | CPU |
|---|---|
| Control | 1.3 % |
| Can | 1.1 % |
| Monitor | 0.9 % |
| Gray | 0.6 % |
| Ociosa | ~98 % en cada núcleo |

El paso más largo del lazo de control es de ~0.45 ms dentro de un presupuesto de 10 ms. El periodo medido es de
10.00 a 10.007 ms.

## 3. Cómo sabe el Zumo dónde está

La cámara entrega la pose a ~5–11 Hz, y cada muestra llega con **150 a 350 ms** de retraso (procesamiento de la
cámara, Wi-Fi y CAN). Si el robot se guiara solo con la cámara, corregiría con datos viejos y oscilaría.
Por eso usa un **estimador de pose** (`pose_est.c`):

1. **Cada 10 ms** integra los encoders (odometría) y guarda el historial de los últimos ~800 ms.
2. La Pico manda en la trama `0x101` la **edad** de cada muestra (bits 3–7 del byte de estado, en pasos de 20 ms).
   Con esa edad, el Zumo calcula **en qué instante** la cámara vio al robot.
3. Compara la pose de la cámara con la que tenía la odometría **en ese mismo instante** y corrige la estimación
   actual con esa diferencia:
   - Posición: 90 % del error por muestra.
   - Ángulo: 50 %, porque el ángulo de la cámara tiene resolución de 1°.
   - Si el error pasa de 150 mm, reinicia la estimación en la pose de la cámara.
4. Sin muestras de cámara puede seguir hasta **700 ms** solo con los encoders. Después se detiene (pausa por
   pérdida de datos) y reanuda cuando vuelve la cámara.

Los parámetros (`ROUTE_EST_*` y `ROUTE_CAMERA_AGE_BIAS_MS` en `route_config.h`) se ajustaron así: se pasaron los
encoders y las muestras de cámara grabados en vueltas reales por el mismo `pose_est.c` compilado en la PC.

## 4. La ruta y cómo se sigue

- La vuelta recorre los **14 waypoints** P14 → P1 → … → P14 (`route_waypoints` y `route_order` en
  `route_config.h`).
- Entre waypoints, la trayectoria sigue la forma de la línea de la pista: rectas, vueltas en U y esquinas. Esa forma
  se midió con la misma cámara del sistema de posicionamiento y está en `survey_route.h`, como puntos cada 15 mm.
- `path.c` calcula la curvatura de cada punto y un **perfil de velocidad**:
  - En recta va a cruise (5500 PWM).
  - En curvas con radio menor a 400 mm la velocidad baja como √R (configuración de la vuelta J, la más precisa).
  - Frena y acelera con límites por milímetro.
- Al pasar cada waypoint, el Zumo registra el nombre y el tiempo (`Passed P5 at 6.10 s`).

**Seguimiento** (cada 10 ms, `follow_step` en `lap.c`):
1. Busca el punto más cercano de la ruta, solo hacia adelante.
2. **Pure pursuit**: apunta a un punto de la ruta a cierta distancia hacia adelante (*lookahead*) y calcula la
   curvatura para llegar a él. El lookahead es de 80 mm en curvas y crece con la velocidad en rectas (~210 mm a
   5500 PWM).
3. La curvatura se vuelve velocidad de cada rueda: `v·(1 ∓ k·ancho/2)`. `k` es distinto para cada lado (1.10 en
   giros a la izquierda y 1.20 a la derecha), porque el motor izquierdo es más débil y las orugas patinan distinto.
4. `drive.c` aplica eso a los motores:
   - Multiplica el PWM izquierdo por 1.045, para que los dos motores den la misma velocidad.
   - Un PI sobre los encoders, cada 50 ms, corrige lo que falte.
5. Si el robot queda a más de 350 mm de la ruta, se detiene.

**Arranque**: botón **A** del Zumo, tecla `B` por USB o el tono de 1000 Hz mientras espera. Solo arranca si hay pose
fresca, los encoders funcionan y el robot está a menos de 120 mm del inicio de la ruta. El zumbador suena al
arrancar y suena distinto si el arranque se rechaza.

No usar el botón B del Zumo: es el *chip select* de la memoria flash (BOOTSEL) y leerlo bloquea al otro núcleo.

## 5. Máquina de estados completa

```
CAN_MONITOR ──A / B / tono 1000 Hz──► RUNNING: vuelta ──fin de ruta──► RUNNING: al centro gris ──► SOUND
                                         │  ▲                                                        │
                           sin cámara >700 ms  cámara de vuelta                       giro de calibración 360°
                                         ▼  │                                                        │
                                   PAUSED_DATA_LOSS                                        espera tono (0x102)
                                                                                                     │
DONE ◄────── X (paro) / lejos de la ruta / falla ◄────── llegó al blanco o negro ◄───── avanza por el gradiente
```

## 6. Integración con el campo gris (color) y el audio

Así funciona la secuencia completa con todo junto:

1. **Termina la vuelta en P14.** `transfer_step` (`lap.c`) manda al robot al centro del campo gris
   (`GRAY_CENTER_X_MM`, `GRAY_CENTER_Y_MM` = 50, −580 mm) con el controlador **ir a un punto** (`goto.c`): gira en su
   lugar si el punto le queda a más de 60°, luego avanza en arco hacia él y frena al acercarse. Usa el mismo
   estimador de pose que la vuelta. Como ya no sigue una ruta, no existe el paro `too far from path` en este tramo.
2. **Llega al centro** (a menos de 50 mm) y entra a `sound_begin` (`sound_mode.c`).
   Ahí **se pasa solo al modo ciego con mapa** (`GRAY_AUTO_BLIND 2`): el filtro de partículas de la tarea `Locate`
   arranca desde la pose estimada en el centro y, desde ese momento, el robot se ubica con encoders + giroscopio +
   mapa de gris. La cámara queda solo registrada para medir el error (líneas `LOC`). Con `GRAY_AUTO_BLIND 1` usa
   encoders + giroscopio sin el mapa; con `0` se queda con la cámara. La vuelta y el traslado al centro siempre usan
   la cámara: al arrancar la vuelta o el traslado se apaga el modo ciego.

### Modo por puntos (`GRAY_NAV_GOTO 1`, el que está activo)

3. **Espera un tono.** 1000 Hz manda al punto **blanco** (`GRAY_WHITE_X/Y_MM`) y 1300 Hz al punto **negro**
   (`GRAY_BLACK_X/Y_MM`). Las teclas `W` / `K` simulan los tonos.
4. **Va al punto** con `goto.c` y el estimador (encoders + cámara). Si la cámara deja de verlo por más de 1.5 s
   (`GRAY_DEAD_RECKON_MS`), se detiene y sigue cuando vuelve.
5. **Al llegar** (a menos de 25 mm) promedia 10 lecturas de los 5 sensores y reporta:
   `ARRIVED WHITE target (x,y): estimate (...) 12 mm off, camera (...) 18 mm off; gray 52 us, reference 51 us (+2 %)`.
   Así la prueba muestra a la vez la posición (cámara + encoders) y la reflectancia en el punto.
6. Sigue en modo sonido: otro tono lo manda al otro punto. En este modo un tono de 1000 Hz ya no reinicia la vuelta.

**Grabar los puntos** (los valores de `route_config.h` son provisionales, sacados del log `zumo_4`):
poner el robot a mano sobre el lugar, quieto y visto por la cámara, y presionar `1` (blanco), `2` (negro) o `0`
(centro). La consola imprime las líneas `#define` para pegarlas en `route_config.h`, incluyendo la lectura de gris
de referencia (`GRAY_*_REF_US`). Sin pegarlas, los puntos grabados se pierden al reiniciar.

### Modo por gradiente (`GRAY_NAV_GOTO 0`, el anterior)

3. **Giro de calibración** (`spinscan.c`): gira 360° en el lugar y toma una lectura de los 5 sensores cada 3° de giro.
   En el modo por puntos se puede forzar con la tecla `Z`.
   De eso salen dos cosas:
   - El **offset** de cada sensor: los cinco leen distinto sobre la misma superficie.
   - La **dirección del gradiente**: hacia dónde se oscurece el piso.

   Si la cámara ve el robot durante el giro, también corrige cuánto giró de verdad, porque las orugas patinan.
4. **Espera el tono.** La Pico detecta 1000 Hz (campo 1 = blanco) o 1300 Hz (campo 2 = negro) y manda `0x102`.
   `CanTask` lo mete a la cola FIFO de tonos y `Control` lo toma en `poll_can`.
5. **Navega por el gradiente** (`soundnav.c`, `gradient.c`):
   - Cada 100 ms toma la muestra más reciente de `GrayTask`, le quita los offsets y la guarda con la posición de cada
     sensor en el piso. La posición sale de la odometría, corregida por la cámara si se ve.
   - Ajusta un plano de gris contra posición (mínimos cuadrados con ventana de ~2 s) para saber hacia dónde aumenta
     el gris.
   - Avanza hacia el blanco o el negro con un pequeño zigzag, para que la pendiente se note también de lado.
   - No sale del cuadro de 1.5 m × 1.5 m.
   - Se detiene al llegar al valor de referencia del extremo pedido.

**Dónde entra cada parte del sistema:**

| Parte | Dónde vive | Qué entrega |
|---|---|---|
| Lectura de gris | `GrayTask` (núcleo 1), `sampler.c` + `graylevel.c` | Última muestra (5 tiempos de descarga en µs), protegida con mutex |
| Decisión de color/gradiente | `Control` (núcleo 0), `sound_mode.c` | Offsets, gradiente, dirección deseada |
| Tono | Pico 2 W núcleo 1 → CAN `0x102` → cola de tonos | Campo pedido (blanco/negro), SNR y secuencia |
| Posición | Estimador de pose (cámara + encoders) | x, y, ángulo cada 10 ms |

Para integrar código nuevo de color (por ejemplo, un modelo que convierta la lectura de gris en distancia radial a
la esquina blanca, REQ-LOC-07/13), el lugar es `listen_step` en `sound_mode.c`. Ahí ya llegan la muestra corregida
y la posición. No hace falta tocar las tareas ni el bus CAN.

## 7. Pendientes

- **Validar la secuencia después de la vuelta en FreeRTOS.** Antes, el camino al centro gris se detenía con
  `too far from path` cerca del inicio. Ahora ese tramo usa `goto.c`, que no tiene ese paro, y escribe una línea
  `GOTO ...` cada 200 ms. Falta probarlo en la pista con el USB conectado.
- **Medir los puntos blanco y negro** con las teclas `1` / `2` y pegarlos en `route_config.h`.
- **Cámara en el campo gris.** Si la cámara no ve esa zona, el traslado al centro se pausa después de 700 ms sin
  muestras. El modo sonido sí funciona sin cámara, porque usa la odometría.
- **El tono de 1000 Hz tiene dos usos.** En espera arranca la vuelta; en modo sonido significa blanco. Un tono que
  llegue de más al terminar puede volver a arrancar la vuelta.
- **Requisitos del campo gris que faltan:**
  - Estimación del radio desde la esquina blanca y modelo de calibración por distancia (REQ-LOC-07, 08, 13).
  - Marcar como inválidas las lecturas fuera del rango calibrado (REQ-LOC-11, 12).
  - Hoy se estima la **dirección** del gradiente, no la distancia.
- **Constantes por medir** (`MEASURE` en `route_config.h`): `GRAY_SENSOR_FORWARD_MM` y `GRAY_SENSOR_SPACING_MM`.
- **Pico 2 W en FreeRTOS SMP.** Sigue siendo *bare-metal*: núcleo 0 con `cyw43_arch_poll`, núcleo 1 con el audio y
  `queue_t` entre los dos. Para portarla hace falta el port RP2350 del kernel y la variante de lwIP para FreeRTOS.

## 8. Operación rápida

1. Encender el Zumo con el interruptor y revisar por USB que imprima `CANSTAT after reset=0x80`.
   - Si no, el módulo CAN no tiene alimentación o contacto: reacomodarlo y presionar Reset.
   - El firmware reintenta y pita mientras tanto.
2. Poner el robot en P14 viendo hacia P1. La línea de estado debe mostrar `CAN=fresh` y la pose cerca de (−420, 100).
3. Presionar **A**.
4. Al terminar, conectar el USB **sin presionar Reset**, mandar `x` y luego `d` para volcar el registro, y
   analizarlo:

   ```
   python3 Zumo2040_RouteSoundNav/host_test/analyze_log.py vuelta.txt vuelta.png
   ```

Teclas útiles:

| Tecla | Qué hace |
|---|---|
| `+` / `-` | Velocidad de cruise |
| `[` / `]` | Radio de frenado en curva |
| `(` / `)` | Lookahead en recta |
| `<` / `>` | Ganancias de giro |
| `{` / `}` | Rampas de aceleración y frenado |
| `G` | Ir al centro gris |
| `W` / `K` | Simular tono blanco / negro |
| `0` / `1` / `2` | Grabar el centro / punto blanco / punto negro en la pose actual |
| `F` | Descargar el registrador interno: toda la corrida (eventos + trayectoria cada 250 ms), sin cable durante la prueba. Analizar con `host_test/analyze_flight.py captura.txt salida.png` |
| `T` | Tabla de tareas |
| `H` | Ayuda |

Los cambios por teclas se pierden al reiniciar. Los valores por defecto están en `route_config.h`.

Compilar:

```
cmake -G Ninja -S Zumo2040_RouteSoundNav -B build/zumo && ninja -C build/zumo
```

Esto genera `ZumoRouteFollower.uf2`. Pruebas en PC: `make -C tests test`. El kernel de FreeRTOS está en
`common/FreeRTOS-Kernel` y su configuración en `Zumo2040_RouteSoundNav/config/FreeRTOSConfig.h`.
